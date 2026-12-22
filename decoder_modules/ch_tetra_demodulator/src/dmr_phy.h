#pragma once
// DMR physical layer coding, ETSI TS 102 361-1 V2.7.1: SYNC patterns (table 9.2), burst
// and CACH layout (4.2.2, 6), error correction of annex B (BPTC(196,96), embedded
// signalling, Golay(20,8), QR(16,7,6), Hamming, RS(12,9), CRC) and the link control
// contents of TS 102 361-2 V2.5.1 (chapter 7). No SDR++ dependencies, unit-testable.
//
// Block codes are given by the parity part of their generator matrices (annex B.3); the
// decoders look for the code word with the smallest distance or use the syndrome.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace dmr {
    constexpr int BURST_SYMS = 132, BURST_BITS = 264;   // 27.5 ms
    constexpr int SYNC_SYM0 = 54, SYNC_SYMS = 24;       // the middle 48 bits
    constexpr int CACH_SYMS = 12;                       // 2.5 ms in front of every burst of a base station
    constexpr int SLOT_SYMS = 144;                      // 30 ms

    // source of a burst as the SYNC pattern tells it
    enum Source { SRC_BS = 0, SRC_MS = 1, SRC_DM1 = 2, SRC_DM2 = 3 };   // DM: TDMA direct mode time slot 1 / 2
    // table 9.2, voice; the data pattern is the symbolwise inverse
    constexpr uint64_t SYNC_VOICE[4] = { 0x755FD7DF75F7ull, 0x7F7D5DD57DFDull, 0x5D577F7757FFull, 0x7DFFD5F55D5Full };
    constexpr uint64_t SYNC_DATA[4] = { 0xDFF57D75DF5Dull, 0xD5D7F77FD757ull, 0xF7FDD5DDFD55ull, 0xD7557F5FF7F5ull };
    constexpr uint64_t SYNC_RC = 0x77D55F7DFD77ull;

    // table 9.22 (data type)
    enum DataType {
        DT_PI = 0, DT_VLC = 1, DT_TLC = 2, DT_CSBK = 3, DT_MBCH = 4, DT_MBCC = 5, DT_DATAH = 6,
        DT_R12 = 7, DT_R34 = 8, DT_IDLE = 9, DT_R1 = 10, DT_USBD = 11
    };

    // dibit <-> symbol (table 10.3): 01 +3, 00 +1, 10 -1, 11 -3
    inline int dibitSymbol(int b1, int b0) { return b1 ? (b0 ? -3 : -1) : (b0 ? 3 : 1); }
    inline void symbolDibit(int s, uint8_t* b) { b[0] = s < 0; b[1] = s == 3 || s == -3; }
    inline void syncSymbols(uint64_t w, int* s) {
        for (int i = 0; i < SYNC_SYMS; i++) {
            int d = (int)(w >> (46 - 2 * i)) & 3;
            s[i] = dibitSymbol(d >> 1, d & 1);
        }
    }

    // ---- systematic block codes: K information bits, R parity bits ----
    // word: first bit is the most significant of K + R bits
    template <int K, int R>
    struct Code {
        std::array<uint16_t, K> par;
        uint32_t encode(uint32_t info) const {
            uint32_t p = 0;
            for (int i = 0; i < K; i++) { if (info >> (K - 1 - i) & 1) { p ^= par[i]; } }
            return info << R | p;
        }
        uint32_t syndrome(uint32_t w) const { return (encode(w >> R) ^ w) & ((1u << R) - 1); }
        // corrects one error; returns the number of errors corrected or -1
        int correct1(uint32_t& w) const {
            uint32_t s = syndrome(w);
            if (s == 0) { return 0; }
            for (int i = 0; i < K; i++) { if (par[i] == s) { w ^= 1u << (K + R - 1 - i); return 1; } }
            if ((s & (s - 1)) == 0) { w ^= s; return 1; }
            return -1;
        }
        // nearest code word; returns its distance (small K only)
        int nearest(uint32_t& w) const {
            int best = 99;
            uint32_t bw = w;
            for (uint32_t i = 0; i < (1u << K); i++) {
                uint32_t c = encode(i);
                int d = popcount(c ^ w);
                if (d < best) { best = d; bw = c; }
            }
            w = bw;
            return best;
        }
        static int popcount(uint32_t v) { int c = 0; for (; v; v &= v - 1) { c++; } return c; }
    };
    constexpr Code<8, 12> GOLAY20 = { { 0x3DA, 0xD99, 0x6CD, 0x367, 0xDC6, 0xA97, 0x93E, 0x8EB } };          // B.11
    constexpr Code<7, 9> QR16 = { { 0x04F, 0x11E, 0x1B7, 0x1E2, 0x1C9, 0x0E5, 0x073 } };                     // B.12
    constexpr Code<9, 4> HAM13 = { { 15, 14, 7, 10, 5, 11, 12, 6, 3 } };                                     // B.14
    constexpr Code<11, 4> HAM15 = { { 9, 13, 15, 14, 7, 10, 5, 11, 12, 6, 3 } };                             // B.15
    constexpr Code<11, 5> HAM16 = { { 19, 26, 31, 28, 14, 21, 11, 22, 25, 13, 7 } };                         // B.16
    constexpr Code<4, 3> HAM7 = { { 5, 7, 6, 3 } };                                                          // B.17

    // ---- CRC (B.3.7 ff.) and RS(12,9) (B.3.6) ----
    // CRC-CCITT, remainder of the data with initial value 0, inverted; masks table B.21
    inline uint16_t crcCcitt(const uint8_t* bits, int n) {
        uint16_t c = 0;
        for (int i = 0; i < n; i++) {
            bool x = ((c >> 15) & 1) ^ bits[i];
            c = (uint16_t)(c << 1);
            if (x) { c ^= 0x1021; }
        }
        return (uint16_t)~c;
    }
    constexpr uint16_t MASK_PI = 0x6969, MASK_CSBK = 0xA5A5, MASK_MBCH = 0xAAAA, MASK_DATAH = 0xCCCC, MASK_USBD = 0x3333;
    constexpr uint32_t MASK_VLC = 0x969696, MASK_TLC = 0x999999;
    inline uint8_t gfMul(uint8_t a, uint8_t b) {   // x^8 + x^4 + x^3 + x^2 + 1
        uint8_t r = 0;
        while (b) {
            if (b & 1) { r ^= a; }
            a = (uint8_t)((a << 1) ^ ((a & 0x80) ? 0x1D : 0));
            b >>= 1;
        }
        return r;
    }
    // the three parity octets of 9 information octets (division by x^3 + 0E x^2 + 38 x + 40)
    inline uint32_t rs129(const uint8_t* d) {
        uint8_t p2 = 0, p1 = 0, p0 = 0;
        for (int i = 0; i < 9; i++) {
            const uint8_t f = d[i] ^ p2;
            p2 = p1 ^ gfMul(f, 0x0E);
            p1 = p0 ^ gfMul(f, 0x38);
            p0 = gfMul(f, 0x40);
        }
        return (uint32_t)p2 << 16 | (uint32_t)p1 << 8 | p0;
    }

    // ---- BPTC(196,96) (B.1.1) ----
    // info: 96 bits, I(95) first; tx: 196 bits in transmit order
    inline void bptcEncode(const uint8_t* info, uint8_t* tx) {
        uint8_t m[13][15] = {};
        int k = 0;
        for (int r = 0; r < 9; r++) {
            uint32_t w = 0;
            for (int c = 0; c < 11; c++) { w = w << 1 | (uint32_t)((r == 0 && c < 3) ? 0 : info[k++]); }
            w = HAM15.encode(w);
            for (int c = 0; c < 15; c++) { m[r][c] = w >> (14 - c) & 1; }
        }
        for (int c = 0; c < 15; c++) {
            uint32_t w = 0;
            for (int r = 0; r < 9; r++) { w = w << 1 | m[r][c]; }
            w = HAM13.encode(w);
            for (int r = 0; r < 13; r++) { m[r][c] = w >> (12 - r) & 1; }
        }
        uint8_t raw[196] = {};   // raw[0] = R(3)
        for (int r = 0; r < 13; r++) { for (int c = 0; c < 15; c++) { raw[1 + 15 * r + c] = m[r][c]; } }
        for (int a = 0; a < 196; a++) { tx[(a * 181) % 196] = raw[a]; }
    }
    // rows and columns corrected in turn until all are code words. Three errors at the corners
    // of a square can lead one order astray: columns first and rows first are tried, the
    // result closer to the received word is taken. Returns false if errors are left;
    // errors: bits corrected (R(3) is not protected)
    inline bool bptcDecode(const uint8_t* tx, uint8_t* info, int& errors) {
        bool found = false;
        errors = 196;
        for (int order = 0; order < 2; order++) {
            uint8_t m[13][15];
            for (int r = 0; r < 13; r++) { for (int c = 0; c < 15; c++) { m[r][c] = tx[((1 + 15 * r + c) * 181) % 196]; } }
            bool ok = false;
            for (int it = 0; it < 12 && !ok; it++) {
                ok = true;
                if ((it + order) & 1) {
                    for (int r = 0; r < 9; r++) {
                        uint32_t w = 0;
                        for (int c = 0; c < 15; c++) { w = w << 1 | m[r][c]; }
                        HAM15.correct1(w);
                        for (int c = 0; c < 15; c++) { m[r][c] = w >> (14 - c) & 1; }
                    }
                }
                else {
                    for (int c = 0; c < 15; c++) {
                        uint32_t w = 0;
                        for (int r = 0; r < 13; r++) { w = w << 1 | m[r][c]; }
                        HAM13.correct1(w);
                        for (int r = 0; r < 13; r++) { m[r][c] = w >> (12 - r) & 1; }
                    }
                }
                for (int r = 0; r < 9 && ok; r++) { uint32_t w = 0; for (int c = 0; c < 15; c++) { w = w << 1 | m[r][c]; } ok = HAM15.syndrome(w) == 0; }
                for (int c = 0; c < 15 && ok; c++) { uint32_t w = 0; for (int r = 0; r < 13; r++) { w = w << 1 | m[r][c]; } ok = HAM13.syndrome(w) == 0; }
            }
            if (!ok) { continue; }
            uint8_t in[96], re[196];
            int k = 0, e = 0;
            for (int r = 0; r < 9; r++) { for (int c = 0; c < 11; c++) { if (r > 0 || c > 2) { in[k++] = m[r][c]; } } }
            bptcEncode(in, re);
            for (int i = 1; i < 196; i++) { e += re[i] != tx[i]; }
            if (e < errors) { errors = e; found = true; memcpy(info, in, 96); }
        }
        return found;
    }

    // ---- embedded signalling: link control over the bursts B to E (B.2.1) ----
    // lc: 72 bits, tx: 4 x 32 bits
    inline int lcChecksum5(const uint8_t* lc) {   // B.3.11: sum of the 9 octets modulo 31
        int sum = 0;
        for (int o = 0; o < 9; o++) { int v = 0; for (int b = 0; b < 8; b++) { v = v << 1 | lc[8 * o + b]; } sum += v; }
        return sum % 31;
    }
    inline void embLcEncode(const uint8_t* lc, uint8_t* tx) {
        uint8_t m[8][16] = {};
        const int cs = lcChecksum5(lc);
        int k = 0;
        for (int r = 0; r < 7; r++) {
            uint32_t w = 0;
            for (int c = 0; c < 11; c++) {
                int b = (r >= 2 && c == 10) ? (cs >> (6 - r)) & 1 : lc[k++];
                w = w << 1 | (uint32_t)b;
            }
            w = HAM16.encode(w);
            for (int c = 0; c < 16; c++) { m[r][c] = w >> (15 - c) & 1; m[7][c] ^= m[r][c]; }
        }
        for (int c = 0; c < 16; c++) { for (int r = 0; r < 8; r++) { tx[8 * c + r] = m[r][c]; } }
    }
    inline bool embLcDecode(const uint8_t* tx, uint8_t* lc, int& errors) {
        uint8_t m[8][16];
        for (int c = 0; c < 16; c++) { for (int r = 0; r < 8; r++) { m[r][c] = tx[8 * c + r]; } }
        bool ok = true;
        int cs = 0, k = 0;
        for (int r = 0; r < 7; r++) {
            uint32_t w = 0;
            for (int c = 0; c < 16; c++) { w = w << 1 | m[r][c]; }
            if (HAM16.correct1(w) < 0) { ok = false; }
            for (int c = 0; c < 11; c++) {
                int b = w >> (15 - c) & 1;
                if (r >= 2 && c == 10) { cs = cs << 1 | b; } else { lc[k++] = (uint8_t)b; }
            }
        }
        errors = 0;
        if (!ok || cs != lcChecksum5(lc)) { return false; }
        uint8_t re[128];
        embLcEncode(lc, re);
        for (int i = 0; i < 128; i++) { errors += re[i] != tx[i]; }
        return true;
    }

    // ---- fields around the SYNC / embedded signalling ----
    inline uint32_t takeBits(const uint8_t* b, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) { v = v << 1 | b[i]; } return v; }
    inline void putBits(uint8_t* b, int n, uint32_t v) { for (int i = 0; i < n; i++) { b[i] = v >> (n - 1 - i) & 1; } }

    struct SlotType { int cc = 0, dt = 0, errors = 99; };          // 9.1.3: bits 98..107 and 156..165
    inline SlotType slotType(const uint8_t* b) {
        uint32_t w = takeBits(b + 98, 10) << 10 | takeBits(b + 156, 10);
        SlotType s;
        s.errors = GOLAY20.nearest(w);
        s.cc = w >> 16 & 15;
        s.dt = w >> 12 & 15;
        return s;
    }
    struct Emb { int cc = 0, pi = 0, lcss = 0, errors = 99; };     // 9.1.2: bits 108..115 and 148..155
    inline Emb emb(const uint8_t* b) {
        uint32_t w = takeBits(b + 108, 8) << 8 | takeBits(b + 148, 8);
        Emb e;
        e.errors = QR16.nearest(w);
        e.cc = w >> 12 & 15;
        e.pi = w >> 11 & 1;
        e.lcss = w >> 9 & 3;
        return e;
    }
    struct Tact { bool ok = false; int at = 0, tc = 0, lcss = 0, errors = 0; };   // 9.1.4, CACH bits (B.4.1)
    constexpr int TACT_POS[7] = { 0, 4, 8, 12, 14, 18, 22 };
    inline Tact tact(const uint8_t* cach) {
        uint32_t w = 0;
        for (int p : TACT_POS) { w = w << 1 | cach[p]; }
        Tact t;
        t.errors = HAM7.correct1(w);
        t.ok = t.errors >= 0;
        t.at = w >> 6 & 1;
        t.tc = w >> 5 & 1;
        t.lcss = w >> 3 & 3;
        return t;
    }

    // ---- link control (TS 102 361-2 7.1) ----
    struct Lc {
        uint8_t o[9] = {};
        bool protect() const { return o[0] & 0x80; }
        int flco() const { return o[0] & 0x3F; }
        int fid() const { return o[1]; }
        // service options (7.2.1); only for group voice (0) and unit to unit voice (3)
        bool voice() const { return flco() == 0 || flco() == 3; }
        bool group() const { return flco() == 0; }
        bool emergency() const { return o[2] & 0x80; }
        bool privacy() const { return o[2] & 0x40; }
        bool broadcast() const { return o[2] & 0x08; }
        bool ovcm() const { return o[2] & 0x04; }
        int priority() const { return o[2] & 3; }
        uint32_t dst() const { return (uint32_t)o[3] << 16 | (uint32_t)o[4] << 8 | o[5]; }
        uint32_t src() const { return (uint32_t)o[6] << 16 | (uint32_t)o[7] << 8 | o[8]; }
        void fromBits(const uint8_t* b) { for (int i = 0; i < 9; i++) { o[i] = (uint8_t)takeBits(b + 8 * i, 8); } }
        void toBits(uint8_t* b) const { for (int i = 0; i < 9; i++) { putBits(b + 8 * i, 8, o[i]); } }
    };
    // full link control (voice LC header, terminator): 9 octets + RS(12,9) with mask
    inline bool fullLc(const uint8_t* info, uint32_t mask, Lc& lc) {
        lc.fromBits(info);
        return (takeBits(info + 72, 24) ^ mask) == rs129(lc.o);
    }
    inline void fullLcBits(const Lc& lc, uint32_t mask, uint8_t* info) {
        lc.toBits(info);
        putBits(info + 72, 24, rs129(lc.o) ^ mask);
    }

    // talker alias (TS 102 361-2 7.1.1.4, 7.2.18, 7.2.19): header (FLCO 4) and blocks 1 to 3 (5 to 7)
    class Alias {
    public:
        void reset() { have = 0; memset(d, 0, sizeof(d)); }
        // true when the text grew or changed
        bool add(const Lc& lc) {
            const int f = lc.flco();
            if (f < 4 || f > 7 || lc.fid() != 0) { return false; }
            uint8_t old[28];
            memcpy(old, d, 28);
            const int was = have;
            memcpy(d + 7 * (f - 4), lc.o + 2, 7);
            have |= 1 << (f - 4);
            return was != have || memcmp(old, d, 28) != 0;
        }
        // text as UTF-8 as far as received from the header on
        std::string text() const {
            if (!(have & 1)) { return ""; }
            int blocks = 1;
            while (blocks < 4 && (have >> blocks & 1)) { blocks++; }
            const int fmt = d[0] >> 6, len = d[0] >> 1 & 31;
            std::string s;
            auto put = [&](uint32_t c) {
                if (c < 0x20) { return; }
                if (c < 0x80) { s += (char)c; }
                else if (c < 0x800) { s += (char)(0xC0 | c >> 6); s += (char)(0x80 | (c & 63)); }
                else { s += (char)(0xE0 | c >> 12); s += (char)(0x80 | (c >> 6 & 63)); s += (char)(0x80 | (c & 63)); }
            };
            if (fmt == 0) {   // 7 bit characters, from the last bit of the first octet on
                for (int i = 0; i < len; i++) {
                    const int at = 7 + 7 * i;
                    if (at + 7 > 56 * blocks) { break; }
                    uint32_t c = 0;
                    for (int b = at; b < at + 7; b++) { c = c << 1 | (uint32_t)(d[b / 8] >> (7 - b % 8) & 1); }
                    put(c);
                }
                return s;
            }
            for (int i = 0; i < len; i++) {
                const int at = 1 + (fmt == 3 ? 2 * i : i);
                if (at + (fmt == 3 ? 2 : 1) > 7 * blocks) { break; }
                if (fmt == 3) { put((uint32_t)d[at] << 8 | d[at + 1]); }
                else if (fmt == 1) { put(d[at]); }
                else { if (d[at] >= 0x20) { s += (char)d[at]; } }   // UTF-8: octets
            }
            if (fmt == 2) { while (!s.empty() && (uint8_t)s.back() >= 0xC0) { s.pop_back(); } }
            return s;
        }

    private:
        uint8_t d[28] = {};
        int have = 0;
    };

    // ---- bursts from their contents (test signals, re-encoding) ----
    inline void bitsToSymbols(const uint8_t* bits, int nSym, int* sym) {
        for (int i = 0; i < nSym; i++) { sym[i] = dibitSymbol(bits[2 * i], bits[2 * i + 1]); }
    }
    // general data burst: 196 coded bits around SYNC and slot type
    inline void dataBurst(const uint8_t* tx196, int cc, int dt, uint64_t sync, uint8_t* bits) {
        const uint32_t st = GOLAY20.encode((uint32_t)(cc << 4 | dt));
        memcpy(bits, tx196, 98);
        memcpy(bits + 166, tx196 + 98, 98);
        putBits(bits + 98, 10, st >> 10);
        putBits(bits + 156, 10, st & 0x3FF);
        for (int i = 0; i < 48; i++) { bits[108 + i] = sync >> (47 - i) & 1; }
    }
    // voice burst: 3 x 72 vocoder bits; burst A with SYNC, the others with embedded signalling
    inline void voiceBurst(const uint8_t* v216, uint64_t sync, uint8_t* bits) {
        memcpy(bits, v216, 108);
        memcpy(bits + 156, v216 + 108, 108);
        for (int i = 0; i < 48; i++) { bits[108 + i] = sync >> (47 - i) & 1; }
    }
    inline void voiceBurstEmb(const uint8_t* v216, int cc, int pi, int lcss, const uint8_t* emb32, uint8_t* bits) {
        const uint32_t e = QR16.encode((uint32_t)(cc << 3 | pi << 2 | lcss));
        memcpy(bits, v216, 108);
        memcpy(bits + 156, v216 + 108, 108);
        putBits(bits + 108, 8, e >> 8);
        memcpy(bits + 116, emb32, 32);
        putBits(bits + 148, 8, e & 0xFF);
    }
}
