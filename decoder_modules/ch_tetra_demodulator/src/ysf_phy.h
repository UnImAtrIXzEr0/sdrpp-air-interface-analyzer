#pragma once
// C4FM (Yaesu System Fusion) physical layer and channel coding, Yaesu "Amateur Radio
// Digital Standards" revision 1.02 (2015-07-29): symbol mapping (table 3-1), frame of 480
// symbols (100 ms) with frame sync, FICH (4.5 (1)) and data channels (4.5 (2)): CRC,
// Golay (24,12), convolutional code, interleaver, whitening; repeated voice bits of the
// V/D mode type 2 (4.5 (3)); call sign data (table 4-2). The convolutional and the Golay
// code are the same as those of M17 (m17_phy.h). No SDR++ dependencies, unit-testable.
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include "m17_phy.h"

namespace ysf {
    constexpr int FRAME_SYMS = 480, SYNC_SYMS = 20, FICH_SYMS = 100, PAYLOAD_SYMS = 360;
    constexpr int FRAME_BITS = 960, PAYLOAD_AT = 240;    // payload: bits 240 .. 959
    constexpr uint64_t SYNC_WORD = 0xD471C9634Dull;      // 4.2.1 (3), 40 bits
    // table 3-1 (Hz)
    constexpr double DEV_OUTER_WIDE = 2700.0, DEV_OUTER_NARROW = 1350.0;
    inline double devOuter(bool narrow) { return narrow ? DEV_OUTER_NARROW : DEV_OUTER_WIDE; }

    enum FrameInfo { FI_HEADER = 0, FI_COMM = 1, FI_TERM = 2, FI_TEST = 3 };
    enum DataType { DT_VD1 = 0, DT_DATA = 1, DT_VD2 = 2, DT_VOICE = 3 };

    // dibits (first bit sent first): 00 +1, 01 +3, 10 -1, 11 -3
    inline int symbolOf(int b1, int b0) { return (b1 ? -1 : 1) * (b0 ? 3 : 1); }
    inline void bitsOf(int sym, uint8_t* b) { b[0] = sym < 0; b[1] = sym > 1 || sym < -1; }
    inline int slice(float v) { return v >= 2.0f ? 3 : v >= 0.0f ? 1 : v >= -2.0f ? -1 : -3; }
    // soft values (> 0 for 1) of a symbol in units
    inline void softOf(float v, float* s) {
        s[0] = (std::max)(-3.0f, (std::min)(3.0f, -v));
        s[1] = (std::max)(-1.0f, (std::min)(1.0f, std::fabs(v) - 2.0f));
    }
    inline const std::array<int, SYNC_SYMS>& syncSymbols() {
        static const std::array<int, SYNC_SYMS> s = [] {
            std::array<int, SYNC_SYMS> o{};
            for (int i = 0; i < SYNC_SYMS; i++) { o[i] = symbolOf((int)(SYNC_WORD >> (39 - 2 * i) & 1), (int)(SYNC_WORD >> (38 - 2 * i) & 1)); }
            return o;
        }();
        return s;
    }

    // CRC of 4.5: x^16 + x^12 + x^5 + 1, registers zero at the start, inverted at the end
    inline uint16_t crcBits(const uint8_t* b, int n) {
        uint16_t c = 0;
        for (int i = 0; i < n; i++) {
            const bool f = ((c >> 15) & 1) != (b[i] & 1);
            c = (uint16_t)(c << 1);
            if (f) { c ^= 0x1021; }
        }
        return (uint16_t)~c;
    }
    inline uint32_t getBits(const uint8_t* b, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) { v = v << 1 | (b[i] & 1); } return v; }
    inline void putBits(uint8_t* b, int n, uint32_t v) { for (int i = 0; i < n; i++) { b[i] = v >> (n - 1 - i) & 1; } }

    // interleaver of 4.5: dibit k is written in rows of M dibits, 20 rows, and sent by
    // columns: position of dibit k in the air
    inline int airPos(int k, int M) { return (k % M) * 20 + k / M; }

    // ---- FICH: 32 bits + CRC, 4 Golay words, 4 zero bits, rate 1/2, 100 dibits ----
    struct Fich {
        uint32_t v = 0;
        int fi() const { return v >> 30 & 3; }
        int cs() const { return v >> 28 & 3; }
        int cm() const { return v >> 26 & 3; }         // 0 group / CQ, 1 radio ID, 3 individual
        int bn() const { return v >> 24 & 3; }
        int bt() const { return v >> 22 & 3; }
        int fn() const { return v >> 19 & 7; }
        int ft() const { return v >> 16 & 7; }
        bool narrow() const { return v >> 14 & 1; }
        int mr() const { return v >> 11 & 7; }         // 0 direct, 1 / 2 downlink (uplink free / busy)
        bool voip() const { return v >> 10 & 1; }
        int dt() const { return v >> 8 & 3; }
        bool sqlOff() const { return v >> 7 & 1; }     // table 4-1: 0 enabled, 1 disabled
        int sc() const { return v & 0x7F; }            // squelch code, 0: no value
        bool downlink() const { return mr() == 1 || mr() == 2; }
        static Fich make(int fi, int cm, int fn, int ft, bool narrow, int mr, bool voip, int dt, int sc) {
            Fich f;
            f.v = (uint32_t)fi << 30 | 2u << 28 | (uint32_t)cm << 26 | (uint32_t)fn << 19 | (uint32_t)ft << 16 | (uint32_t)narrow << 14
                  | (uint32_t)mr << 11 | (uint32_t)voip << 10 | (uint32_t)dt << 8 | (uint32_t)(sc ? 0 : 1) << 7 | (uint32_t)(sc & 0x7F);
            return f;
        }
    };
    inline void encodeFich(const Fich& f, uint8_t* air200) {
        uint8_t in[48], c[100] = {}, t[200];
        putBits(in, 32, f.v);
        putBits(in + 32, 16, crcBits(in, 32));
        for (int w = 0; w < 4; w++) { putBits(c + 24 * w, 24, m17::golayEncode(getBits(in + 12 * w, 12))); }
        m17::convEncode(c, 100, t);
        for (int k = 0; k < 100; k++) { const int p = airPos(k, 5); air200[2 * p] = t[2 * k]; air200[2 * p + 1] = t[2 * k + 1]; }
    }
    // soft: 200 values in the order of the air
    inline bool decodeFich(const float* soft, Fich& f) {
        float t[200];
        uint8_t c[96], in[48];
        for (int k = 0; k < 100; k++) { const int p = airPos(k, 5); t[2 * k] = soft[2 * p]; t[2 * k + 1] = soft[2 * p + 1]; }
        if (!m17::viterbi(t, 100, c)) { return false; }
        for (int w = 0; w < 4; w++) {
            uint32_t d = 0;
            if (m17::golayDecode(getBits(c + 24 * w, 24), d) < 0) { return false; }
            putBits(in + 12 * w, 12, d);
        }
        if (crcBits(in, 32) != getBits(in + 32, 16)) { return false; }
        f.v = getBits(in, 32);
        return true;
    }

    // whitening of 4.5 (2) (b): register S08..S00 = 111001001, S00 first
    inline uint8_t whiteBit(int i) {
        static const std::array<uint8_t, 511> w = [] {
            std::array<uint8_t, 511> a{};
            static const uint8_t init[9] = { 1, 0, 0, 1, 0, 0, 1, 1, 1 };
            for (int k = 0; k < 511; k++) { a[k] = k < 9 ? init[k] : (uint8_t)(a[k - 9] ^ a[k - 5]); }
            return a;
        }();
        return w[i % 511];
    }

    // ---- data channel unit: 20 bytes in 180 dibits (M = 9) or 10 bytes in 100 (M = 5) ----
    inline void encodeDch(const uint8_t* data, int bytes, uint8_t* air) {
        const int n = bytes * 8, total = n + 20, M = total / 20;
        uint8_t b[180] = {}, t[360];
        for (int i = 0; i < n; i++) { b[i] = (uint8_t)((data[i / 8] >> (7 - i % 8) & 1) ^ whiteBit(i)); }
        putBits(b + n, 16, crcBits(b, n));
        m17::convEncode(b, total, t);
        for (int k = 0; k < total; k++) { const int p = airPos(k, M); air[2 * p] = t[2 * k]; air[2 * p + 1] = t[2 * k + 1]; }
    }
    inline bool decodeDch(const float* soft, int bytes, uint8_t* data) {
        const int n = bytes * 8, total = n + 20, M = total / 20;
        float t[360] = {};
        uint8_t b[176] = {};
        for (int k = 0; k < total; k++) { const int p = airPos(k, M); t[2 * k] = soft[2 * p]; t[2 * k + 1] = soft[2 * p + 1]; }
        if (!m17::viterbi(t, total, b)) { return false; }
        if (crcBits(b, n) != getBits(b + n, 16)) { return false; }
        memset(data, 0, (size_t)bytes);
        for (int i = 0; i < n; i++) { data[i / 8] |= (uint8_t)((b[i] ^ whiteBit(i)) << (7 - i % 8)); }
        return true;
    }

    // ---- voice of the V/D mode type 2, 4.5 (3): 49 vocoder bits in 104 bits, the first 27
    // sent three times ----
    inline void encodeVch2(const uint8_t* v49, uint8_t* air104) {
        uint8_t s[104] = {};
        for (int i = 0; i < 27; i++) { s[3 * i] = s[3 * i + 1] = s[3 * i + 2] = v49[i]; }
        for (int i = 0; i < 22; i++) { s[81 + i] = v49[27 + i]; }
        for (int i = 0; i < 104; i++) { s[i] ^= whiteBit(i); }
        for (int c = 0; c < 26; c++) { for (int r = 0; r < 4; r++) { air104[4 * c + r] = s[26 * r + c]; } }
    }
    // returns the wrong bits among the 81 repeated ones and the fixed one
    inline int decodeVch2(const uint8_t* air104, uint8_t* v49) {
        uint8_t s[104];
        for (int c = 0; c < 26; c++) { for (int r = 0; r < 4; r++) { s[26 * r + c] = air104[4 * c + r]; } }
        for (int i = 0; i < 104; i++) { s[i] ^= whiteBit(i); }
        int e = s[103];
        for (int i = 0; i < 27; i++) {
            const int n = s[3 * i] + s[3 * i + 1] + s[3 * i + 2];
            v49[i] = n >= 2;
            e += n == 1 || n == 2;
        }
        for (int i = 0; i < 22; i++) { v49[27 + i] = s[81 + i]; }
        return e;
    }
    constexpr int VCH2_PROT_BITS = 82;

    // text field: printable characters, spaces at the end removed
    inline std::string text(const uint8_t* p, int n) {
        std::string s;
        for (int i = 0; i < n; i++) { s += p[i] >= 0x20 && p[i] < 0x7F ? (char)p[i] : ' '; }
        while (!s.empty() && s.back() == ' ') { s.pop_back(); }
        while (!s.empty() && s.front() == ' ') { s.erase(0, 1); }
        return s;
    }
    // table 4-2; CSD1 = Dest + Src, CSD2 = Down + Up, CSD3 = Rem1 .. Rem4
    struct Csd {
        std::string dest, src, down, up, rem[4];
        bool have[8] = {};            // Dest, Src, Down, Up, Rem1 .. Rem4 received
        // unit k (0 .. 5) of 10 bytes as sent in the V/D mode type 2 (table 4-4)
        void unit(int k, const uint8_t* d) {
            switch (k) {
            case 0: dest = text(d, 10); break;
            case 1: src = text(d, 10); break;
            case 2: down = text(d, 10); break;
            case 3: up = text(d, 10); break;
            case 4: case 5:
                rem[2 * k - 8] = text(d, 5); rem[2 * k - 7] = text(d + 5, 5);
                have[2 * k - 4] = have[2 * k - 3] = true;
                return;
            default: return;
            }
            have[k] = true;
        }
    };
}
