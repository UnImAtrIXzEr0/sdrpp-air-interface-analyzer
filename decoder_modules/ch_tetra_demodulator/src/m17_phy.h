#pragma once
// M17 physical and data link layer (M17 Protocol Specification 2.2.0): randomizer,
// interleaver, puncturing, convolutional code (soft Viterbi), Golay(24,12), CRC,
// address decoding and the LSF / LICH / stream frame contents. No SDR++
// dependencies, unit-testable (e2e/gen/test_m17.cpp).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace m17 {
    constexpr int SYMBOL_RATE = 4800;
    constexpr int FRAME_SYMS = 192;          // 16-bit sync burst + 368 payload bits (2.1)
    constexpr int PAYLOAD_SYMS = 184;
    constexpr int PAYLOAD_BITS = 368;

    // frame specific sync bursts (Table 2.3); LSF/Stream and Packet/BERT are each other's inverse
    enum FrameType { FT_NONE = 0, FT_LSF, FT_STREAM, FT_PACKET, FT_BERT, FT_EOT };
    constexpr uint16_t SYNC_LSF = 0x55F7, SYNC_BERT = 0xDF55, SYNC_STREAM = 0xFF5D, SYNC_PACKET = 0x75FF;
    constexpr uint16_t EOT_WORD = 0x555D;    // repeated for 40 ms (1.4.5)

    // dibit -> symbol (Table 1.1): 01 +3, 00 +1, 10 -1, 11 -3
    inline int dibitToSymbol(int d) {
        static const int s[4] = { +1, +3, -1, -3 };
        return s[d & 3];
    }
    // the 8 symbols of a 16-bit word, most significant dibit first
    inline std::array<int, 8> wordSymbols(uint16_t w) {
        std::array<int, 8> r;
        for (int i = 0; i < 8; i++) { r[i] = dibitToSymbol((w >> (14 - 2 * i)) & 3); }
        return r;
    }

    // randomizer sequence (Appendix B), applied to the 368 payload bits of every frame (1.4.4)
    inline const std::array<uint8_t, 368>& randomizer() {
        static const std::array<uint8_t, 368> seq = [] {
            static const uint8_t b[46] = { 0xD6, 0xB5, 0xE2, 0x30, 0x82, 0xFF, 0x84, 0x62, 0xBA, 0x4E, 0x96, 0x90, 0xD8, 0x98, 0xDD, 0x5D,
                                           0x0C, 0xC8, 0x52, 0x43, 0x91, 0x1D, 0xF8, 0x6E, 0x68, 0x2F, 0x35, 0xDA, 0x14, 0xEA, 0xCD, 0x76,
                                           0x19, 0x8D, 0xD5, 0x80, 0xD1, 0x33, 0x87, 0x13, 0x57, 0x18, 0x2D, 0x29, 0x78, 0xC3 };
            std::array<uint8_t, 368> s{};
            for (int i = 0; i < 368; i++) { s[i] = (b[i / 8] >> (7 - (i % 8))) & 1; }
            return s;
        }();
        return seq;
    }

    // QPP interleaver (Appendix F): type-3 bit i is sent as type-4 bit pi(i)
    inline int interleave(int i) { return (int)((45L * i + 92L * i * i) % 368L); }

    // puncturing patterns (Appendix E)
    inline const std::vector<uint8_t>& punctP1() {
        static const std::vector<uint8_t> p = [] {
            std::vector<uint8_t> v{ 1 };
            for (int i = 0; i < 15; i++) { v.insert(v.end(), { 1, 0, 1, 1 }); }
            return v;
        }();
        return p;
    }
    inline const std::vector<uint8_t>& punctP2() {
        static const std::vector<uint8_t> p{ 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0 };
        return p;
    }
    inline const std::vector<uint8_t>& punctP3() {
        static const std::vector<uint8_t> p{ 1, 1, 1, 1, 1, 1, 1, 0 };
        return p;
    }

    // convolutional encoder (Appendix C): K=5, G1 = 1 + D^3 + D^4, G2 = 1 + D + D^2 + D^4,
    // output G1, G2 alternately; 4 zero flush bits appended by the caller
    inline void convEncode(const uint8_t* in, int n, uint8_t* out) {
        unsigned r = 0;   // bit k = input delayed by k+1
        for (int i = 0; i < n; i++) {
            unsigned b = in[i] & 1;
            out[2 * i] = (uint8_t)(b ^ ((r >> 2) & 1) ^ ((r >> 3) & 1));
            out[2 * i + 1] = (uint8_t)(b ^ (r & 1) ^ ((r >> 1) & 1) ^ ((r >> 3) & 1));
            r = ((r << 1) | b) & 15;
        }
    }
    // puncture: keeps type-2 bit j where P[j mod len] is 1
    inline std::vector<uint8_t> puncture(const std::vector<uint8_t>& t2, const std::vector<uint8_t>& p) {
        std::vector<uint8_t> o;
        for (size_t j = 0; j < t2.size(); j++) { if (p[j % p.size()]) { o.push_back(t2[j]); } }
        return o;
    }

    // soft decision Viterbi for the code above. soft: one value per type-2 bit, > 0 for 1,
    // < 0 for 0, 0 for a punctured bit. n = number of decoded bits incl. the 4 flush bits;
    // out receives n - 4 bits. Returns false if no path ends in the zero state.
    inline bool viterbi(const float* soft, int n, uint8_t* out) {
        const int S = 16;
        std::vector<float> m(S, -1e30f), nm(S);
        std::vector<uint8_t> prev((size_t)n * S);
        m[0] = 0.0f;
        for (int i = 0; i < n; i++) {
            std::fill(nm.begin(), nm.end(), -1e30f);
            float s1 = soft[2 * i], s2 = soft[2 * i + 1];
            for (int st = 0; st < S; st++) {
                if (m[st] < -1e29f) { continue; }
                for (int b = 0; b < 2; b++) {
                    int o1 = b ^ ((st >> 2) & 1) ^ ((st >> 3) & 1);
                    int o2 = b ^ (st & 1) ^ ((st >> 1) & 1) ^ ((st >> 3) & 1);
                    float metric = m[st] + (o1 ? s1 : -s1) + (o2 ? s2 : -s2);
                    int ns = ((st << 1) | b) & 15;
                    if (metric > nm[ns]) { nm[ns] = metric; prev[(size_t)i * S + ns] = (uint8_t)st; }
                }
            }
            m.swap(nm);
        }
        if (m[0] < -1e29f) { return false; }
        int st = 0;
        std::vector<uint8_t> bits(n);
        for (int i = n - 1; i >= 0; i--) {
            bits[i] = (uint8_t)(st & 1);
            st = prev[(size_t)i * S + st];
        }
        for (int i = 0; i < n - 4; i++) { out[i] = bits[i]; }
        return true;
    }

    // Golay(24,12) (Appendix D): g(x) = 0xC75, codeword = data(12) | check(11) | even parity
    inline uint32_t golayEncode(uint32_t data) {
        data &= 0xFFF;
        uint32_t r = data << 11;
        for (int b = 22; b >= 11; b--) { if (r & (1u << b)) { r ^= 0xC75u << (b - 11); } }
        uint32_t cw = (data << 12) | ((r & 0x7FF) << 1);
        int ones = 0;
        for (uint32_t t = cw; t; t &= t - 1) { ones++; }
        return cw | (uint32_t)(ones & 1);
    }
    inline int popcount32(uint32_t v) {
        int c = 0;
        for (; v; v &= v - 1) { c++; }
        return c;
    }
    // hard decision decoding: corrects up to 3 errors; a word equally close to two
    // codewords or farther than 3 is reported as not decodable (returns -1)
    inline int golayDecode(uint32_t rx, uint32_t& data) {
        static const std::vector<uint32_t> table = [] {
            std::vector<uint32_t> t(4096);
            for (uint32_t d = 0; d < 4096; d++) { t[d] = golayEncode(d); }
            return t;
        }();
        int best = 25, ties = 0;
        uint32_t bd = 0;
        for (uint32_t d = 0; d < 4096; d++) {
            int e = popcount32((rx ^ table[d]) & 0xFFFFFF);
            if (e < best) { best = e; bd = d; ties = 0; }
            else if (e == best) { ties++; }
        }
        if (best > 3 || ties) { return -1; }
        data = bd;
        return best;
    }

    // CRC (2.6): polynomial 0x5935, initial value 0xFFFF, MSB first, not reflected
    inline uint16_t crc16(const uint8_t* d, size_t n) {
        uint16_t c = 0xFFFF;
        for (size_t i = 0; i < n; i++) {
            c ^= (uint16_t)d[i] << 8;
            for (int k = 0; k < 8; k++) { c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x5935) : (uint16_t)(c << 1); }
        }
        return c;
    }

    // address decoding (Appendix A)
    inline std::string decodeAddress(uint64_t a) {
        a &= 0xFFFFFFFFFFFFull;
        if (a == 0xFFFFFFFFFFFFull) { return "@ALL"; }
        if (a == 0) { return "(reserved)"; }
        const uint64_t STD_MAX = 0xEE6B27FFFFFFull, HASH_MIN = 0xEE6B28000001ull, HASH_MAX = 0xF46108FFFFFFull;
        static const char* al = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
        auto b40 = [&](uint64_t v) {
            std::string s;
            while (v) { s += al[v % 40]; v /= 40; }
            return s;
        };
        if (a <= STD_MAX) { return b40(a); }
        if (a >= HASH_MIN && a <= HASH_MAX) { return "#" + b40(a - (HASH_MIN - 1)); }
        char t[24];
        snprintf(t, sizeof(t), "0x%012llX", (unsigned long long)a);
        return t;
    }
    inline uint64_t addrAt(const uint8_t* p) {
        uint64_t v = 0;
        for (int i = 0; i < 6; i++) { v = (v << 8) | p[i]; }
        return v;
    }

    // LSF contents (2.5, 3.1)
    struct Lsf {
        uint8_t raw[30] = {};
        uint64_t dst = 0, src = 0;
        uint16_t type = 0;
        bool stream = false;      // Packet/Stream indicator
        int dataType = 0;         // stream: 1 data, 2 voice, 3 voice+data (Table 3.4)
        int encType = 0;          // 0 none, 1 scrambler, 2 AES, 3 other/reserved (Table 3.5)
        int encSub = 0;           // key length or META type
        bool signedStream = false;
        int can = 0;              // channel access number
        bool draft3 = false;      // TYPE in the layout of the draft 3.0.0
        void parse(const uint8_t* b) {
            memcpy(raw, b, 30);
            dst = addrAt(b);
            src = addrAt(b + 6);
            type = (uint16_t)((b[12] << 8) | b[13]);
            // draft 3.0.0: contents in the upper 4 bits, which are reserved (0) in 2.x
            draft3 = (type >> 12) != 0;
            if (draft3) { parseDraft3(); return; }
            stream = type & 1;
            dataType = (type >> 1) & 3;
            encType = (type >> 3) & 3;
            encSub = (type >> 5) & 3;
            can = (type >> 7) & 0xF;
            signedStream = (type >> 11) & 1;
        }
        // TYPE of the draft 3.0.0: contents (1 data, 2 voice 3200 bit/s, F packet), encryption
        // (1..3 scrambler, 4..6 AES), signed, META type, CAN; mapped to the values of 2.x.
        // Its text blocks are numbered differently and are not read
        void parseDraft3() {
            const int c = type >> 12, e = (type >> 9) & 7, m = (type >> 4) & 0xF;
            stream = c != 0xF;
            dataType = c == 1 ? 1 : c == 2 ? 2 : 0;
            encType = e == 0 ? 0 : e <= 3 ? 1 : e <= 6 ? 2 : 3;
            encSub = e == 0 ? (m == 1 || m == 2 ? m : 3) : e == 7 ? 3 : (e - 1) % 3;
            signedStream = stream && ((type >> 8) & 1);
            can = type & 0xF;
        }
        const uint8_t* meta() const { return raw + 14; }
        bool crcOk() const { return crc16(raw, 30) == 0; }
    };

    // GNSS position data (META type 01, 3.1.3)
    struct Gnss {
        bool posValid = false, altValid = false, velValid = false, radiusValid = false;
        int source = 0, station = 0;
        double lat = 0.0, lon = 0.0, alt = 0.0, speedKmh = 0.0;
        int bearing = 0, radiusM = 0;
    };
    inline Gnss parseGnss(const uint8_t* m) {
        Gnss g;
        g.source = m[0] >> 4;
        g.station = m[0] & 0xF;
        int v = m[1] >> 4;
        g.posValid = v & 8; g.altValid = v & 4; g.velValid = v & 2; g.radiusValid = v & 1;
        g.radiusM = 1 << ((m[1] >> 1) & 7);
        g.bearing = ((m[1] & 1) << 8) | m[2];
        auto s24 = [](const uint8_t* p) {
            int32_t x = (p[0] << 16) | (p[1] << 8) | p[2];
            if (x & 0x800000) { x -= 0x1000000; }
            return x;
        };
        g.lat = s24(m + 3) * 90.0 / 8388607.0;
        g.lon = s24(m + 6) * 180.0 / 8388607.0;
        g.alt = ((m[9] << 8) | m[10]) * 0.5 - 500.0;
        g.speedKmh = ((m[11] << 4) | (m[12] >> 4)) * 0.5;
        return g;
    }

    // text data (META type 00): up to four 13-byte blocks, control byte = used blocks | this block
    struct TextAssembler {
        uint8_t ctrl = 0;
        char blocks[4][14] = {};
        void reset() { ctrl = 0; memset(blocks, 0, sizeof(blocks)); }
        // returns true when the message changed
        bool add(const uint8_t* m) {
            uint8_t c = m[0];
            if (c == 0) { return false; }
            int blk = -1;
            for (int i = 0; i < 4; i++) { if ((c & 0xF) == (1 << i)) { blk = i; } }
            if (blk < 0) { return false; }
            char t[14] = {};
            memcpy(t, m + 1, 13);
            bool chg = memcmp(t, blocks[blk], 14) != 0 || !(ctrl & (1 << blk)) || (ctrl >> 4) != (c >> 4);
            memcpy(blocks[blk], t, 14);
            if ((ctrl >> 4) != (c >> 4)) { ctrl = (uint8_t)(c & 0xF0); }
            ctrl |= (uint8_t)(c & 0xF0) | (uint8_t)(1 << blk);
            return chg;
        }
        bool complete() const { return ctrl && (ctrl >> 4) == (ctrl & 0xF); }
        std::string text() const {
            std::string s;
            int used = ctrl >> 4;
            for (int i = 0; i < 4; i++) {
                if (!(used & (1 << i))) { continue; }
                if (ctrl & (1 << i)) { s += std::string(blocks[i], strnlen(blocks[i], 13)); }
                else { s += std::string(13, '.'); }
            }
            while (!s.empty() && (s.back() == ' ' || s.back() == 0)) { s.pop_back(); }
            return s;
        }
    };

    // ---- frame payload decoding: soft symbols -> contents ----
    // soft value per payload bit (> 0 for 1) from the received symbol values u in units
    // of the symbol levels (+-1, +-3): MSB = sign, LSB = outer level
    inline void symbolsToSoft(const float* u, int nsym, float* soft) {
        for (int i = 0; i < nsym; i++) {
            float v = u[i];
            soft[2 * i] = std::clamp(-v, -1.5f, 1.5f);
            soft[2 * i + 1] = std::clamp(std::fabs(v) - 2.0f, -1.5f, 1.5f);
        }
    }
    // derandomize and deinterleave the 368 soft payload bits (type-4 -> type-3)
    inline void deinterleave(const float* t4, float* t3) {
        const auto& r = randomizer();
        for (int i = 0; i < 368; i++) {
            int j = interleave(i);
            t3[i] = r[j] ? -t4[j] : t4[j];
        }
    }
    // depuncture type-3 soft bits into n2 type-2 positions with the pattern (0 = punctured)
    inline std::vector<float> depuncture(const float* t3, int n3, int n2, const std::vector<uint8_t>& p) {
        std::vector<float> o(n2, 0.0f);
        int k = 0;
        for (int j = 0; j < n2 && k < n3; j++) { if (p[j % p.size()]) { o[j] = t3[k++]; } }
        return o;
    }
    // bit errors of the received type-3 bits against the re-encoded decision (channel errors before FEC)
    inline int countErrors(const uint8_t* dec, int nInfo, const float* t3, int n3, const std::vector<uint8_t>& p, int n2) {
        std::vector<uint8_t> in(dec, dec + nInfo);
        in.insert(in.end(), 4, 0);
        std::vector<uint8_t> t2(2 * in.size());
        convEncode(in.data(), (int)in.size(), t2.data());
        t2.resize(n2);
        std::vector<uint8_t> pu = puncture(t2, p);
        int e = 0;
        for (int i = 0; i < n3 && i < (int)pu.size(); i++) { if ((t3[i] > 0) != (pu[i] != 0)) { e++; } }
        return e;
    }
    inline void packBits(const uint8_t* bits, int n, uint8_t* bytes) {
        memset(bytes, 0, (size_t)(n + 7) / 8);
        for (int i = 0; i < n; i++) { if (bits[i]) { bytes[i / 8] |= (uint8_t)(0x80 >> (i % 8)); } }
    }

    struct LsfResult {
        bool ok = false;          // CRC correct
        Lsf lsf;
        int bitErrors = 0;        // of 368 received bits
    };
    // LSF frame (2.7): 240 bits + 4 flush, rate 1/2, P1 -> 368
    inline LsfResult decodeLsfFrame(const float* t4) {
        LsfResult r;
        float t3[368];
        deinterleave(t4, t3);
        std::vector<float> t2 = depuncture(t3, 368, 488, punctP1());
        uint8_t bits[240];
        if (!viterbi(t2.data(), 244, bits)) { return r; }
        uint8_t b[30];
        packBits(bits, 240, b);
        r.lsf.parse(b);
        r.ok = r.lsf.crcOk();
        r.bitErrors = countErrors(bits, 240, t3, 368, punctP1(), 488);
        return r;
    }

    struct StreamResult {
        bool lichOk = false;      // all four Golay words decodable
        uint8_t lich[6] = {};     // 40-bit LSF chunk + LICH_CNT
        int lichCnt = -1;
        int lichErrors = 0;       // corrected Golay bits
        bool fec = false;         // Viterbi ended in the zero state
        uint16_t fn = 0;          // frame number incl. end bit
        uint8_t payload[16] = {};
        int bitErrors = 0;        // of the 272 convolutionally coded bits
    };
    // stream frame (2.8.1): 96 bits LICH (4 x Golay) + 272 bits (144 + 4 flush, rate 1/2, P2)
    inline StreamResult decodeStreamFrame(const float* t4) {
        StreamResult r;
        float t3[368];
        deinterleave(t4, t3);
        r.lichOk = true;
        uint64_t lich = 0;
        for (int w = 0; w < 4; w++) {
            uint32_t cw = 0;
            for (int i = 0; i < 24; i++) { cw = (cw << 1) | (t3[w * 24 + i] > 0 ? 1u : 0u); }
            uint32_t d = 0;
            int e = golayDecode(cw, d);
            if (e < 0) { r.lichOk = false; }
            else { r.lichErrors += e; }
            lich = (lich << 12) | d;
        }
        for (int i = 0; i < 6; i++) { r.lich[i] = (uint8_t)(lich >> (40 - 8 * i)); }
        r.lichCnt = r.lich[5] >> 5;
        if (r.lichCnt > 5) { r.lichOk = false; }
        std::vector<float> t2 = depuncture(t3 + 96, 272, 296, punctP2());
        uint8_t bits[144];
        r.fec = viterbi(t2.data(), 148, bits);
        uint8_t b[18];
        packBits(bits, 144, b);
        r.fn = (uint16_t)((b[0] << 8) | b[1]);
        memcpy(r.payload, b + 2, 16);
        r.bitErrors = countErrors(bits, 144, t3 + 96, 272, punctP2(), 296);
        return r;
    }

    // encoder side (for the unit test and for test signals): contents -> 368 type-4 bits
    inline std::vector<uint8_t> encodeLsfFrame(const uint8_t lsf30[30]) {
        std::vector<uint8_t> in(244, 0);
        for (int i = 0; i < 240; i++) { in[i] = (lsf30[i / 8] >> (7 - i % 8)) & 1; }
        std::vector<uint8_t> t2(488);
        convEncode(in.data(), 244, t2.data());
        std::vector<uint8_t> t3 = puncture(t2, punctP1());
        std::vector<uint8_t> t4(368);
        for (int i = 0; i < 368; i++) { t4[interleave(i)] = t3[i]; }
        return t4;
    }
    inline std::vector<uint8_t> encodeStreamFrame(const uint8_t lich6[6], uint16_t fn, const uint8_t payload[16]) {
        std::vector<uint8_t> t3;
        for (int w = 0; w < 4; w++) {
            uint64_t l = 0;
            for (int i = 0; i < 6; i++) { l = (l << 8) | lich6[i]; }
            uint32_t cw = golayEncode((uint32_t)(l >> (36 - 12 * w)) & 0xFFF);
            for (int i = 23; i >= 0; i--) { t3.push_back((cw >> i) & 1); }
        }
        std::vector<uint8_t> in(148, 0);
        uint8_t b[18] = { (uint8_t)(fn >> 8), (uint8_t)fn };
        memcpy(b + 2, payload, 16);
        for (int i = 0; i < 144; i++) { in[i] = (b[i / 8] >> (7 - i % 8)) & 1; }
        std::vector<uint8_t> t2(296);
        convEncode(in.data(), 148, t2.data());
        std::vector<uint8_t> pu = puncture(t2, punctP2());
        t3.insert(t3.end(), pu.begin(), pu.end());
        std::vector<uint8_t> t4(368);
        for (int i = 0; i < 368; i++) { t4[interleave(i)] = t3[i]; }
        return t4;
    }
    // randomized payload bits -> 184 symbols
    inline std::vector<int> payloadSymbols(const std::vector<uint8_t>& t4) {
        const auto& r = randomizer();
        std::vector<int> s(184);
        for (int i = 0; i < 184; i++) { s[i] = dibitToSymbol(((t4[2 * i] ^ r[2 * i]) << 1) | (t4[2 * i + 1] ^ r[2 * i + 1])); }
        return s;
    }

    // ---- BERT mode (2.10, Appendix G) ----
    constexpr int BERT_BITS = 197;
    // BERT frame: 197 PRBS9 bits + 4 flush, rate 1/2 (402 bits), P2 -> 369, the last
    // one dropped -> 368 (2.10.1)
    struct BertResult {
        bool fec = false;
        uint8_t bits[BERT_BITS] = {};
        int bitErrors = 0;        // of the 368 received bits
    };
    inline BertResult decodeBertFrame(const float* t4) {
        BertResult r;
        float t3[368];
        deinterleave(t4, t3);
        std::vector<float> t2 = depuncture(t3, 368, 402, punctP2());
        r.fec = viterbi(t2.data(), BERT_BITS + 4, r.bits);
        if (r.fec) { r.bitErrors = countErrors(r.bits, BERT_BITS, t3, 368, punctP2(), 402); }
        return r;
    }
    inline std::vector<uint8_t> encodeBertFrame(const uint8_t* bits197) {
        std::vector<uint8_t> in(bits197, bits197 + BERT_BITS);
        in.insert(in.end(), 4, 0);
        std::vector<uint8_t> t2(402);
        convEncode(in.data(), BERT_BITS + 4, t2.data());
        std::vector<uint8_t> t3 = puncture(t2, punctP2());
        t3.resize(368);
        std::vector<uint8_t> t4(368);
        for (int i = 0; i < 368; i++) { t4[interleave(i)] = t3[i]; }
        return t4;
    }
    // M17 PRBS9 (Appendix G.1): x^9 + x^5 + 1, the generated bit is the output bit;
    // receiver (G.2): synchronised after 18 consecutive good bits, then compared with
    // the free-running generator; 25 errors among the last 128 bits start the
    // synchronisation anew (G.2.3). Bits during synchronisation are not counted.
    struct Prbs9 {
        uint16_t state = 1;
        bool synced = false;
        int syncCount = 0;
        long bits = 0, errors = 0;    // counted bits and bit errors
        int resyncs = 0;              // synchronisation lost after it was reached
        uint8_t win[128] = {};
        int winPos = 0, winErr = 0;
        bool generate() {
            bool r = ((state >> 8) ^ (state >> 4)) & 1;
            state = (uint16_t)(((state << 1) | (r ? 1 : 0)) & 0x1FF);
            return r;
        }
        void validate(bool bit) {
            if (!synced) {
                bool r = (bit ^ (state >> 8) ^ (state >> 4)) & 1;
                state = (uint16_t)(((state << 1) | (bit ? 1 : 0)) & 0x1FF);
                if (r) { syncCount = 0; }
                else if (++syncCount == 18) {
                    synced = true;
                    memset(win, 0, sizeof(win));
                    winPos = winErr = 0;
                }
                return;
            }
            uint8_t e = (bit ^ generate()) ? 1 : 0;
            bits++;
            errors += e;
            winErr += (int)e - (int)win[winPos];
            win[winPos] = e;
            winPos = (winPos + 1) & 127;
            if (winErr >= 25) { synced = false; syncCount = 0; resyncs++; }
        }
        // a frame whose sync burst was missed: the free-running generator steps over its bits
        void skip(int n) { if (synced) { for (int i = 0; i < n; i++) { generate(); } } }
    };

    // ---- packet mode (2.9) ----
    // packet frame: 25 bytes of the single packet + 6 bits metadata (EOF, frame number
    // 0..31 or number of bytes 1..25) = 206 bits + 4 flush, rate 1/2 (420 bits), P3 -> 368
    struct PacketFrameResult {
        bool fec = false;
        uint8_t data[25] = {};
        bool eof = false;
        int counter = 0;          // frame number (EOF = 0) or bytes in the frame (EOF = 1)
        int bitErrors = 0;
        uint8_t bits[206] = {};   // decoded bits (for re-encoding)
    };
    inline PacketFrameResult decodePacketFrame(const float* t4) {
        PacketFrameResult r;
        float t3[368];
        deinterleave(t4, t3);
        std::vector<float> t2 = depuncture(t3, 368, 420, punctP3());
        r.fec = viterbi(t2.data(), 210, r.bits);
        if (!r.fec) { return r; }
        uint8_t b[26];
        packBits(r.bits, 206, b);
        memcpy(r.data, b, 25);
        r.eof = (b[25] & 0x80) != 0;
        r.counter = (b[25] >> 2) & 0x1F;
        r.bitErrors = countErrors(r.bits, 206, t3, 368, punctP3(), 420);
        return r;
    }
    inline std::vector<uint8_t> encodePacketFrame(const uint8_t data25[25], bool eof, int counter) {
        std::vector<uint8_t> in(210, 0);
        for (int i = 0; i < 200; i++) { in[i] = (data25[i / 8] >> (7 - i % 8)) & 1; }
        uint8_t meta = (uint8_t)((eof ? 0x80 : 0) | ((counter & 0x1F) << 2));
        for (int i = 0; i < 6; i++) { in[200 + i] = (meta >> (7 - i)) & 1; }
        std::vector<uint8_t> t2(420);
        convEncode(in.data(), 210, t2.data());
        std::vector<uint8_t> t3 = puncture(t2, punctP3());
        t3.resize(368);
        std::vector<uint8_t> t4(368);
        for (int i = 0; i < 368; i++) { t4[interleave(i)] = t3[i]; }
        return t4;
    }
    // data type specifier (3.3.2): UTF-8 layout, 0 .. 2^21 - 1, shortest form only;
    // returns the number of bytes, 0 if invalid
    inline int decodeDataType(const uint8_t* p, int n, uint32_t& v) {
        if (n < 1) { return 0; }
        uint8_t c = p[0];
        int len = c < 0x80 ? 1 : (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : (c & 0xF8) == 0xF0 ? 4 : 0;
        if (len == 0 || len > n) { return 0; }
        v = len == 1 ? c : len == 2 ? (c & 0x1Fu) : len == 3 ? (c & 0x0Fu) : (c & 0x07u);
        for (int i = 1; i < len; i++) {
            if ((p[i] & 0xC0) != 0x80) { return 0; }
            v = (v << 6) | (p[i] & 0x3Fu);
        }
        static const uint32_t minV[5] = { 0, 0, 0x80, 0x800, 0x10000 };
        if (v < minV[len]) { return 0; }   // overlong
        return len;
    }

    // ---- APRS position in a packet of protocol 0x02 (Table 3.20) ----
    // APRS uncompressed position (APRS 1.0.1 chapter 8): data type '!' or '=' (no time
    // stamp) or '/' or '@' (7 character time stamp), then "DDMM.mmN" + symbol table +
    // "DDDMM.mmE". Position ambiguity (spaces) and compressed positions are not taken.
    inline bool parseAprsPosition(const std::string& s, double& lat, double& lon) {
        if (s.empty()) { return false; }
        size_t p;
        if (s[0] == '!' || s[0] == '=') { p = 1; }
        else if (s[0] == '/' || s[0] == '@') { p = 8; }
        else { return false; }
        if (s.size() < p + 19) { return false; }
        const char* a = s.c_str() + p;
        auto num = [](const char* q, int n, double& v) {
            char b[16];
            for (int i = 0; i < n; i++) {
                if (!((q[i] >= '0' && q[i] <= '9') || q[i] == '.')) { return false; }
                b[i] = q[i];
            }
            b[n] = 0;
            v = atof(b);
            return true;
        };
        double ld, lm, od, om;
        if (a[4] != '.' || a[14] != '.') { return false; }
        if (!num(a, 2, ld) || !num(a + 2, 5, lm) || !num(a + 9, 3, od) || !num(a + 12, 5, om)) { return false; }
        if ((a[7] != 'N' && a[7] != 'S') || (a[17] != 'E' && a[17] != 'W')) { return false; }
        if (lm >= 60.0 || om >= 60.0) { return false; }
        lat = (ld + lm / 60.0) * (a[7] == 'S' ? -1.0 : 1.0);
        lon = (od + om / 60.0) * (a[17] == 'W' ? -1.0 : 1.0);
        return std::fabs(lat) <= 90.0 && std::fabs(lon) <= 180.0;
    }
}
