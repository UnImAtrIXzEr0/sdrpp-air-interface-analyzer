#pragma once
// Lossless packing of recordings with zstd (x.wav -> x.wav.zst) and reading them back.
// The packed file is a plain zstd frame of the unchanged file: "zstd -d" (or 7-Zip ZS,
// PeaZip) unpacks it outside the program.
#include <zstd.h>
#include <atomic>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace zstfile {
    inline bool isZst(const std::string& path) {
        return path.size() > 4 && path.compare(path.size() - 4, 4, ".zst") == 0;
    }

    // sequential decompression of a .zst file; rewind() starts again at the beginning
    class Reader {
    public:
        ~Reader() { close(); }

        bool open(const std::string& path) {
            close();
            f.open(path, std::ios::binary);
            if (!f.is_open()) { error = "cannot open file"; return false; }
            dctx = ZSTD_createDCtx();
            if (!dctx) { error = "out of memory"; f.close(); return false; }
            inBuf.resize(ZSTD_DStreamInSize());
            in = { inBuf.data(), 0, 0 };
            error.clear();
            return true;
        }

        // up to n bytes; fewer only at the end of the data (or on an error, see 'error')
        size_t read(void* dst, size_t n) {
            if (!dctx || n == 0) { return 0; }
            ZSTD_outBuffer out = { dst, n, 0 };
            while (out.pos < n) {
                if (in.pos == in.size && !f.eof()) {
                    f.read(inBuf.data(), (std::streamsize)inBuf.size());
                    in = { inBuf.data(), (size_t)f.gcount(), 0 };
                }
                size_t before = out.pos;
                size_t r = ZSTD_decompressStream(dctx, &out, &in);
                if (ZSTD_isError(r)) { error = ZSTD_getErrorName(r); break; }
                // input used up and nothing more came out: end of the data
                if (in.pos == in.size && f.eof() && out.pos == before) { break; }
            }
            return out.pos;
        }

        void rewind() {
            if (!dctx) { return; }
            ZSTD_DCtx_reset(dctx, ZSTD_reset_session_only);
            f.clear();
            f.seekg(0);
            in = { inBuf.data(), 0, 0 };
        }

        void close() {
            if (dctx) { ZSTD_freeDCtx(dctx); dctx = nullptr; }
            if (f.is_open()) { f.close(); }
        }

        std::string error;

    private:
        std::ifstream f;
        ZSTD_DCtx* dctx = nullptr;
        std::vector<char> inBuf;
        ZSTD_inBuffer in = { nullptr, 0, 0 };
    };

    // Packs src into dst (written as dst + ".part", renamed when complete). Then the packed
    // file is unpacked again and compared byte by byte with src; only a file that passed
    // this check is kept. src itself is not touched (the caller deletes it).
    // progress: 0..1 (packing 0..0.75, check 0.75..1); cancel: stop as soon as possible.
    inline bool pack(const std::string& src, const std::string& dst, int level, int workers,
                     std::atomic<float>* progress, const std::atomic<bool>* cancel, std::string& err) {
        namespace fs = std::filesystem;
        const std::string part = dst + ".part";
        std::error_code ec;
        uint64_t total = fs::file_size(src, ec);
        if (ec) { err = "cannot read " + src; return false; }
        auto fail = [&](const std::string& e) {
            err = e;
            std::error_code ec2;
            fs::remove(part, ec2);
            return false;
        };
        auto setProg = [&](float p) { if (progress) { progress->store(p); } };
        auto cancelled = [&]() { return cancel && cancel->load(); };
        const size_t chunk = 1 << 20;
        std::vector<char> a(chunk), b(chunk);

        // pack
        {
            std::ifstream fi(src, std::ios::binary);
            std::ofstream fo(part, std::ios::binary | std::ios::trunc);
            if (!fi.is_open()) { return fail("cannot open " + src); }
            if (!fo.is_open()) { return fail("cannot write " + part); }
            ZSTD_CCtx* cctx = ZSTD_createCCtx();
            if (!cctx) { return fail("out of memory"); }
            ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, level);
            ZSTD_CCtx_setParameter(cctx, ZSTD_c_checksumFlag, 1);
            // a library built without threads refuses this and packs in this thread
            if (workers > 1) { ZSTD_CCtx_setParameter(cctx, ZSTD_c_nbWorkers, workers); }
            ZSTD_CCtx_setPledgedSrcSize(cctx, total);
            std::vector<char> ob(ZSTD_CStreamOutSize());
            uint64_t done = 0;
            bool ok = true;
            std::string e;
            for (;;) {
                if (cancelled()) { ok = false; e = "cancelled"; break; }
                fi.read(a.data(), (std::streamsize)chunk);
                size_t got = (size_t)fi.gcount();
                done += got;
                bool last = got < chunk || done >= total;
                ZSTD_inBuffer in = { a.data(), got, 0 };
                ZSTD_EndDirective mode = last ? ZSTD_e_end : ZSTD_e_continue;
                for (;;) {
                    ZSTD_outBuffer out = { ob.data(), ob.size(), 0 };
                    size_t r = ZSTD_compressStream2(cctx, &out, &in, mode);
                    if (ZSTD_isError(r)) { ok = false; e = ZSTD_getErrorName(r); break; }
                    fo.write(ob.data(), (std::streamsize)out.pos);
                    if (last ? r == 0 : in.pos == in.size) { break; }
                }
                if (!ok || !fo) { if (ok) { ok = false; e = "write error (disk full?)"; } break; }
                setProg(total ? 0.75f * (float)((double)done / (double)total) : 0.75f);
                if (last) { break; }
            }
            ZSTD_freeCCtx(cctx);
            fo.close();
            if (ok && done != total) { ok = false; e = "read error"; }
            if (ok && !fo) { ok = false; e = "write error (disk full?)"; }
            if (!ok) { return fail(e); }
        }

        // check: unpack and compare with the original
        {
            std::ifstream fi(src, std::ios::binary);
            Reader zr;
            if (!fi.is_open() || !zr.open(part)) { return fail("check: cannot open the files"); }
            uint64_t done = 0;
            for (;;) {
                if (cancelled()) { return fail("cancelled"); }
                fi.read(a.data(), (std::streamsize)chunk);
                size_t got = (size_t)fi.gcount();
                size_t gotz = zr.read(b.data(), chunk);
                if (!zr.error.empty()) { return fail("check: " + zr.error); }
                if (got != gotz || memcmp(a.data(), b.data(), got) != 0) { return fail("check: packed file differs from the original"); }
                done += got;
                setProg(total ? 0.75f + 0.25f * (float)((double)done / (double)total) : 1.0f);
                if (got < chunk) { break; }
            }
            if (done != total) { return fail("check: size differs"); }
        }

        fs::rename(part, dst, ec);
        if (ec) { return fail("cannot rename " + part); }
        setProg(1.0f);
        return true;
    }
}
