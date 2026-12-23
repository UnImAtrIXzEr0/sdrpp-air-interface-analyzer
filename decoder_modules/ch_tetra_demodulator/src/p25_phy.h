#pragma once
// P25 phase 1 (FDMA) physical layer and channel coding, TIA-102.BAAA-A "Project 25 FDMA
// Common Air Interface": symbols (table 9-1), filters (9.3, 9.4, 9.6), frame sync (table
// 8-1), network identifier with its BCH code (8.5), layout of the data units (8.2, annex),
// Golay, Hamming and Reed-Solomon codes (5.7 to 5.9), low speed data code (table 5-2),
// header, link control and encryption sync words (5.2, 5.4, 5.5). No SDR++ dependencies,
// unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "dmr_phy.h"

namespace p25 {
    constexpr int SYNC_SYMS = 24, NID_SYMS = 32;
    constexpr uint64_t SYNC_WORD = 0x5575F5FF77FFull;     // table 8-1
    constexpr int STATUS_EVERY = 36;                      // the last dibit of every 36 is a status symbol
    constexpr double DEV_OUTER = 1800.0, DEV_INNER = 600.0;   // table 9-1

    enum Duid { DU_HDR = 0x0, DU_TERM = 0x3, DU_LDU1 = 0x5, DU_TSBK = 0x7, DU_LDU2 = 0xA, DU_PDU = 0xC, DU_TERMLC = 0xF };
    // length on the air in dibits, with the status symbols. Packets have a variable length: the
    // part with their first block. TSBK (trunking, not in this document) likewise. 0: reserved
    constexpr int LDU_SYMS = 864, HDR_SYMS = 396;
    inline int unitSyms(int duid) {
        switch (duid) {
        case DU_HDR: return HDR_SYMS;
        case DU_TERM: return 72;
        case DU_LDU1: case DU_LDU2: return LDU_SYMS;
        case DU_TERMLC: return 216;
        case DU_PDU: case DU_TSBK: return 180;
        default: return 0;
        }
    }

    // dibits (first bit sent first): 01 +3, 00 +1, 10 -1, 11 -3 (table 9-1)
    inline int symbolOf(int b1, int b0) { return (b1 ? -1 : 1) * (b0 ? 3 : 1); }
    inline void bitsOf(int sym, uint8_t* b) { b[0] = sym < 0; b[1] = sym > 1 || sym < -1; }
    inline int slice(float v) { return v >= 2.0f ? 3 : v >= 0.0f ? 1 : v >= -2.0f ? -1 : -3; }
    inline const std::array<int, SYNC_SYMS>& syncSymbols() {
        static const std::array<int, SYNC_SYMS> s = [] {
            std::array<int, SYNC_SYMS> o{};
            for (int i = 0; i < SYNC_SYMS; i++) { o[i] = symbolOf((int)(SYNC_WORD >> (47 - 2 * i) & 1), (int)(SYNC_WORD >> (46 - 2 * i) & 1)); }
            return o;
        }();
        return s;
    }

    // ---- filters ----
    // 9.3: raised cosine, flat to 1920 Hz, 0 from 2880 Hz on
    inline double raisedCosine(double f) {
        f = std::fabs(f);
        return f < 1920.0 ? 1.0 : f < 2880.0 ? 0.5 + 0.5 * std::cos(2.0 * M_PI * f / 1920.0) : 0.0;
    }
    inline double sinc4800(double f) { const double x = M_PI * f / 4800.0; return std::fabs(x) < 1e-9 ? 1.0 : std::sin(x) / x; }
    // 9.4: transmit filter, raised cosine and shaping filter x / sin(x)
    inline double txFilter(double f) { return std::fabs(f) >= 2880.0 ? 0.0 : raisedCosine(f) / sinc4800(f); }
    // 9.6: integrate and dump, sin(x) / x, specified below 2880 Hz; faded out above it, where the
    // signal has no part
    constexpr double RX_FILTER_MAX = 4000.0;
    inline double rxFilter(double f) {
        f = std::fabs(f);
        const double t = f <= 2880.0 ? 1.0 : f >= RX_FILTER_MAX ? 0.0 : 0.5 + 0.5 * std::cos(M_PI * (f - 2880.0) / (RX_FILTER_MAX - 2880.0));
        return t * sinc4800(f);
    }

    // ---- network identifier: BCH (63,16,23) and a parity bit (8.5.2) ----
    inline uint64_t encodeNid(int nac, int duid) {
        static constexpr uint64_t G[16] = {
            06331141367235452ull, 05265521614723276ull, 04603711461164164ull, 02301744630472072ull,
            07271623073000466ull, 05605650752635660ull, 02702724365316730ull, 01341352172547354ull,
            00560565075263566ull, 06141333751704220ull, 03060555764742110ull, 01430266772361044ull,
            00614133375170422ull, 06037114611641642ull, 05326507063515373ull, 04662302756473127ull };
        const uint32_t v = (uint32_t)(nac & 0xFFF) << 4 | (duid & 15);
        uint64_t p = 0;
        for (int i = 0; i < 16; i++) { if (v >> (15 - i) & 1) { p ^= G[i]; } }
        return (uint64_t)v << 48 | p;
    }
    inline int popcount64(uint64_t v) { int c = 0; for (; v; v &= v - 1) { c++; } return c; }
    // nearest identifier of the data units known here; returns the wrong bits (of 63), or -1 with
    // more than maxErr
    inline int decodeNid(uint64_t r, int maxErr, int& nac, int& duid) {
        static constexpr int known[7] = { DU_HDR, DU_TERM, DU_LDU1, DU_TSBK, DU_LDU2, DU_PDU, DU_TERMLC };
        int best = 99;
        for (int d : known) {
            for (int a = 0; a < 4096; a++) {
                const int e = popcount64((encodeNid(a, d) ^ r) >> 1);
                if (e < best) { best = e; nac = a; duid = d; if (e == 0) { return 0; } }
            }
        }
        return best <= maxErr ? best : -1;
    }

    // ---- block codes (parity parts of the generator matrices, tables 5-2, 5-3, 5-4) ----
    constexpr dmr::Code<12, 12> GOLAY24 = { { 06165, 03073, 07550, 03664, 01732, 06631, 03315, 01547, 06706, 05227, 04476, 04353 } };
    constexpr dmr::Code<6, 12> GOLAY18 = { { 03315, 01547, 06706, 05227, 04476, 04353 } };
    constexpr dmr::Code<6, 4> HAM10 = { { 14, 13, 11, 7, 3, 12 } };
    constexpr dmr::Code<8, 8> CYC16 = { { 0x4E, 0x27, 0x8F, 0xDB, 0xF1, 0xE4, 0x72, 0x39 } };

    // ---- Reed-Solomon over GF(64), x^6 + x + 1 (5.9): roots of g(x) alpha^1 .. alpha^R ----
    struct Gf64 {
        uint8_t ex[126], lg[64];
        Gf64() {
            int v = 1;
            for (int i = 0; i < 63; i++) { ex[i] = ex[i + 63] = (uint8_t)v; lg[v] = (uint8_t)i; v <<= 1; if (v & 64) { v ^= 0x43; } }
            lg[0] = 0;
        }
        int mul(int a, int b) const { return a && b ? ex[lg[a] + lg[b]] : 0; }
        int inv(int a) const { return ex[(63 - lg[a]) % 63]; }
        static const Gf64& get() { static const Gf64 g; return g; }
    };
    // c: n symbols, the first k are the information; fills the n - k parity symbols
    inline void rsEncode(uint8_t* c, int n, int k) {
        const Gf64& F = Gf64::get();
        const int R = n - k;
        uint8_t g[17] = { 1 };                             // g[i]: coefficient of x^i
        for (int j = 1; j <= R; j++) {
            for (int i = j; i > 0; i--) { g[i] = (uint8_t)(g[i - 1] ^ F.mul(g[i], F.ex[j])); }
            g[0] = (uint8_t)F.mul(g[0], F.ex[j]);
        }
        uint8_t r[16] = {};                                // r[0]: highest power
        for (int i = 0; i < k; i++) {
            const int f = c[i] ^ r[0];
            for (int j = 0; j < R; j++) { r[j] = (uint8_t)((j + 1 < R ? r[j + 1] : 0) ^ F.mul(f, g[R - 1 - j])); }
        }
        memcpy(c + k, r, R);
    }
    // corrects up to (n - k) / 2 symbols; returns their number or -1
    inline int rsDecode(uint8_t* c, int n, int k) {
        const Gf64& F = Gf64::get();
        const int R = n - k;
        int S[16];
        bool any = false;
        for (int j = 0; j < R; j++) {
            int s = 0;
            for (int i = 0; i < n; i++) { s = F.mul(s, F.ex[j + 1]) ^ c[i]; }
            S[j] = s;
            any = any || s;
        }
        if (!any) { return 0; }
        // Berlekamp-Massey
        int L = 0, m = 1, b = 1, C[34] = { 1 }, B[34] = { 1 };
        for (int j = 0; j < R; j++) {
            int d = S[j];
            for (int i = 1; i <= L; i++) { d ^= F.mul(C[i], S[j - i]); }
            if (d == 0) { m++; continue; }
            const int q = F.mul(d, F.inv(b));
            int T[34];
            memcpy(T, C, sizeof(C));
            for (int i = 0; i + m < 34; i++) { C[i + m] ^= F.mul(q, B[i]); }
            if (2 * L <= j) { L = j + 1 - L; memcpy(B, T, sizeof(B)); b = d; m = 1; }
            else { m++; }
        }
        if (2 * L > R) { return -1; }
        // error evaluator, then the positions (Chien) and values (Forney, first root alpha^1)
        int O[16] = {};
        for (int i = 0; i < R; i++) { for (int j = 0; j <= i && j <= L; j++) { O[i] ^= F.mul(C[j], S[i - j]); } }
        int found = 0;
        uint8_t out[63];
        memcpy(out, c, n);
        for (int i = 0; i < n; i++) {
            const int xi = (63 - (n - 1 - i)) % 63;         // log of the inverse of the locator
            int v = 0, dv = 0, o = 0;
            for (int j = 0; j <= L; j++) { v ^= F.mul(C[j], F.ex[xi * j % 63]); }
            if (v != 0) { continue; }
            for (int j = 1; j <= L; j += 2) { dv ^= F.mul(C[j], F.ex[xi * (j - 1) % 63]); }
            for (int j = 0; j < R; j++) { o ^= F.mul(O[j], F.ex[xi * j % 63]); }
            if (dv == 0) { return -1; }
            out[i] ^= (uint8_t)F.mul(o, F.inv(dv));
            found++;
        }
        if (found != L) { return -1; }
        memcpy(c, out, n);
        return found;
    }

    // ---- words of the data units: bits without the status symbols, bit 0 the first of the frame sync ----
    constexpr int NID_AT = 48, BODY_AT = 112;
    // voice frame v (0 .. 8) of a logical link data unit
    inline int voiceAt(int v) { static const int at[9] = { 112, 256, 440, 624, 808, 992, 1176, 1360, 1536 }; return at[v]; }
    // bit i (0 .. 239) of the link control / encryption sync word: 6 pieces of 40 bits
    inline int lcAt(int i) { static const int at[6] = { 400, 584, 768, 952, 1136, 1320 }; return at[i / 40] + i % 40; }
    constexpr int LSD_AT = 1504;
    // dibit on the air of information dibit i
    inline int airDibit(int i) { return i + i / (STATUS_EVERY - 1); }

    inline uint32_t getBits(const uint8_t* b, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) { v = v << 1 | (b[i] & 1); } return v; }
    inline void putBits(uint8_t* b, int n, uint32_t v) { for (int i = 0; i < n; i++) { b[i] = v >> (n - 1 - i) & 1; } }

    // Reed-Solomon word of N symbols (K of them information) in the inner code words of a data
    // unit. bits: as received, corrected in place when the word is decoded (then they are the
    // sent ones); info: 6 K bits. Returns the wrong bits found, or -1
    enum WordKind { W_HEADER, W_LC, W_ES, W_TERMLC };
    inline int wordN(WordKind k) { return k == W_HEADER ? 36 : 24; }
    inline int wordK(WordKind k) { return k == W_HEADER ? 20 : k == W_ES ? 16 : 12; }
    inline int wordBits(WordKind k) { return k == W_HEADER ? 648 : k == W_TERMLC ? 288 : 240; }
    inline int wordAt(WordKind k, int i) { return k == W_LC || k == W_ES ? lcAt(i) : BODY_AT + i; }
    inline void innerEncode(WordKind k, const uint8_t* hx, uint8_t* w) {
        if (k == W_HEADER) { for (int i = 0; i < 36; i++) { putBits(w + 18 * i, 18, GOLAY18.encode(hx[i])); } }
        else if (k == W_TERMLC) { for (int i = 0; i < 12; i++) { putBits(w + 24 * i, 24, GOLAY24.encode((uint32_t)hx[2 * i] << 6 | hx[2 * i + 1])); } }
        else { for (int i = 0; i < 24; i++) { putBits(w + 10 * i, 10, HAM10.encode(hx[i])); } }
    }
    inline void encodeWord(WordKind k, const uint8_t* info, uint8_t* bits) {
        uint8_t hx[36], w[648];
        for (int i = 0; i < wordK(k); i++) { hx[i] = (uint8_t)getBits(info + 6 * i, 6); }
        rsEncode(hx, wordN(k), wordK(k));
        innerEncode(k, hx, w);
        for (int i = 0; i < wordBits(k); i++) { bits[wordAt(k, i)] = w[i]; }
    }
    inline int decodeWord(WordKind k, uint8_t* bits, uint8_t* info) {
        uint8_t w[648], hx[36];
        const int n = wordBits(k);
        for (int i = 0; i < n; i++) { w[i] = bits[wordAt(k, i)]; }
        if (k == W_HEADER) { for (int i = 0; i < 36; i++) { uint32_t v = getBits(w + 18 * i, 18); GOLAY18.nearest(v); hx[i] = (uint8_t)(v >> 12); } }
        else if (k == W_TERMLC) {
            for (int i = 0; i < 12; i++) { uint32_t v = getBits(w + 24 * i, 24); GOLAY24.nearest(v); hx[2 * i] = (uint8_t)(v >> 18); hx[2 * i + 1] = (uint8_t)(v >> 12 & 63); }
        }
        else { for (int i = 0; i < 24; i++) { uint32_t v = getBits(w + 10 * i, 10); HAM10.correct1(v); hx[i] = (uint8_t)(v >> 4); } }
        if (rsDecode(hx, wordN(k), wordK(k)) < 0) { return -1; }
        uint8_t s[648];
        innerEncode(k, hx, s);
        int e = 0;
        for (int i = 0; i < n; i++) { e += s[i] != w[i]; bits[wordAt(k, i)] = s[i]; }
        for (int i = 0; i < wordK(k); i++) { putBits(info + 6 * i, 6, hx[i]); }
        return e;
    }

    // ---- contents ----
    constexpr int ALG_CLEAR = 0x80;                       // speech not encrypted
    struct Header {                                       // 5.2
        int mfid = 0, algid = 0, kid = 0, tgid = 0;
        void parse(const uint8_t* b) { mfid = (int)getBits(b + 72, 8); algid = (int)getBits(b + 80, 8); kid = (int)getBits(b + 88, 16); tgid = (int)getBits(b + 104, 16); }
        void write(uint8_t* b) const { memset(b, 0, 72); putBits(b + 72, 8, mfid); putBits(b + 80, 8, algid); putBits(b + 88, 16, kid); putBits(b + 104, 16, tgid); }
    };
    struct LinkControl {                                  // figure 5-6
        int lcf = -1, mfid = 0;
        bool emergency = false;
        uint32_t dest = 0, src = 0;                       // talk group (LCF 0) or unit (LCF 3)
        bool group() const { return lcf == 0; }
        // voice call of a group or between units in the standard format
        bool known() const { return (lcf == 0 || lcf == 3) && mfid == 0; }
        void parse(const uint8_t* b) {
            lcf = (int)getBits(b, 8); mfid = (int)getBits(b + 8, 8);
            emergency = lcf == 0 && b[16];
            dest = lcf == 0 ? getBits(b + 32, 16) : getBits(b + 24, 24);
            src = getBits(b + 48, 24);
        }
        void write(uint8_t* b) const {
            memset(b, 0, 72);
            putBits(b, 8, (uint32_t)lcf); putBits(b + 8, 8, (uint32_t)mfid);
            if (lcf == 0) { b[16] = emergency; putBits(b + 32, 16, dest); } else { putBits(b + 24, 24, dest); }
            putBits(b + 48, 24, src);
        }
    };
}
