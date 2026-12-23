#pragma once
// NXDN physical layer and channel coding, NXDN TS 1-A version 1.3 (2012) "Common Air
// Interface": symbols and filters (3.3 to 3.5), preamble, frame sync word and post field
// (4.4), channel coding of SACCH, FACCH1, UDCH / FACCH2 and CAC (4.5), LICH (4.5.3, 5.2),
// scrambler (4.6), the parts of the layer 3 messages shown (6.4, 6.5). Trunking type C and
// conventional; type D (part 1-E) is not evaluated. No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "fsk4_dsp.h"
#include "m17_phy.h"

namespace nxdn {
    // a frame: 80 ms at 4800 bit/s, 40 ms at 9600 bit/s
    constexpr int FRAME_SYMS = 192, SYNC_SYMS = 10, LICH_SYMS = 8;
    constexpr int LICH_AT = 10, BODY_AT = 18;             // symbols
    constexpr int SCRAMBLED = 182;                        // from the LICH on (figure 4.6-2)
    // transmission rates: index 0: 4800 bit/s (6.25 kHz), 1: 9600 bit/s (12.5 kHz)
    constexpr double SYM_RATE[2] = { 2400.0, 4800.0 };
    constexpr double DEV_OUTER[2] = { 1050.0, 2400.0 };   // table 3.3-1
    constexpr double SPACING[2] = { 6250.0, 12500.0 };

    // dibits (first bit sent first): 01 +3, 00 +1, 10 -1, 11 -3 (table 3.3-1)
    inline int symbolOf(int b1, int b0) { return (b1 ? -1 : 1) * (b0 ? 3 : 1); }
    inline void bitsOf(int sym, uint8_t* b) { b[0] = sym < 0; b[1] = sym > 1 || sym < -1; }
    inline int slice(float v) { return v >= 2.0f ? 3 : v >= 0.0f ? 1 : v >= -2.0f ? -1 : -3; }
    constexpr int SYNC[SYNC_SYMS] = { -3, 1, -3, 3, -3, -3, 3, 3, -1, 3 };                    // table 4.4-2
    constexpr int PREAMBLE[12] = { 3, 3, 3, -3, 3, -3, 3, 3, -3, -3, -3, 3 };                 // tables 4.4-1, 4.4-3
    constexpr int POST_AT = 180;                          // outbound RCCH: its post field

    // ---- filters (3.4, 3.5) at 4800 symbols/s; at 2400 symbols/s all frequencies are halved ----
    constexpr double ALPHA = 0.2, FILTER_MAX = 2880.0;
    inline double sincT(double f) { const double x = M_PI * f / 4800.0; return std::fabs(x) < 1e-9 ? 1.0 : std::sin(x) / x; }
    inline double txFilter(double f) { return fsk4::rrcIdeal(f, ALPHA) * sincT(f); }
    inline double txFilterHalf(double f) { return txFilter(2.0 * f); }
    inline double rxFilter(double f) { return std::fabs(f) >= FILTER_MAX ? 0.0 : fsk4::rrcIdeal(f, ALPHA) / sincT(f); }

    // ---- scrambler (4.6): 1 inverts the symbol ----
    inline const std::array<uint8_t, SCRAMBLED>& scramble() {
        static const std::array<uint8_t, SCRAMBLED> s = [] {
            std::array<uint8_t, SCRAMBLED> a{};
            unsigned r = 0x0E4;                           // S8 .. S0 = 011100100
            for (auto& v : a) { v = r & 1; r = r >> 1 | ((r >> 4 ^ r) & 1) << 8; }
            return a;
        }();
        return s;
    }

    inline uint32_t getBits(const uint8_t* b, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) { v = v << 1 | (b[i] & 1); } return v; }
    inline void putBits(uint8_t* b, int n, uint32_t v) { for (int i = 0; i < n; i++) { b[i] = v >> (n - 1 - i) & 1; } }

    // ---- channel coding (4.5): CRC, 4 tail bits, convolutional code, puncturing, interleaving ----
    struct Coding {
        int info, null, crc;          // bits; null bits before the CRC
        uint32_t poly;                // generator polynomial without its highest term
        const char* p1;               // puncturing matrix: G1, G2
        const char* p2;
        int rows, cols;               // interleaver: written in rows, read in columns
        int air() const { return rows * cols; }
        int coded() const { return info + null + crc + 4; }
    };
    constexpr Coding C_SACCH = { 26, 0, 6, 0x27, "111111", "110110", 5, 12 };                 // 4.5.2.1
    constexpr Coding C_FACCH1 = { 80, 0, 12, 0x80F, "11", "01", 9, 16 };                      // 4.5.2.2
    constexpr Coding C_UDCH = { 184, 0, 15, 0x4CC5, "1111111", "1011101", 29, 12 };           // 4.5.2.3, also FACCH2
    constexpr Coding C_CAC = { 152, 3, 16, 0x1021, "1111111", "1011101", 25, 12 };            // 4.5.1.1
    constexpr Coding C_LONGCAC = { 136, 0, 16, 0x1021, "1111111111111", "0110001110111", 21, 12 };   // 4.5.1.2
    constexpr Coding C_SHORTCAC = { 104, 2, 16, 0x1021, "1", "1", 21, 12 };                   // 4.5.1.3
    constexpr int MAX_CODED = 203, MAX_AIR = 348;

    // 4.5.5: register starts with ones, highest order first
    inline uint32_t crcOf(const uint8_t* b, int n, int len, uint32_t poly) {
        const uint32_t mask = (1u << len) - 1;
        uint32_t r = mask;
        for (int i = 0; i < n; i++) { const uint32_t f = (r >> (len - 1) & 1) ^ (b[i] & 1u); r = (r << 1 & mask) ^ (f ? poly : 0); }
        return r;
    }
    inline void encode(const Coding& c, const uint8_t* info, uint8_t* air) {
        uint8_t b[MAX_CODED] = {}, t[2 * MAX_CODED];
        const int n = c.info + c.null, N = c.coded(), P = (int)strlen(c.p1);
        memcpy(b, info, (size_t)c.info);
        putBits(b + n, c.crc, crcOf(b, n, c.crc, c.poly));
        m17::convEncode(b, N, t);                         // the same code: K = 5, 1 + D3 + D4, 1 + D + D2 + D4
        int y = 0;
        for (int i = 0; i < 2 * N; i++) {
            if ((i % 2 ? c.p2 : c.p1)[i / 2 % P] == '0') { continue; }
            air[y % c.cols * c.rows + y / c.cols] = t[i];
            y++;
        }
    }
    // soft: > 0 for a 1, in the order of the air. sent: the bits as sent. Returns the wrong
    // bits found, or -1 when the CRC does not fit
    inline int decode(const Coding& c, const float* soft, uint8_t* info, uint8_t* sent) {
        float t[2 * MAX_CODED];
        uint8_t b[MAX_CODED];
        const int n = c.info + c.null, N = c.coded(), P = (int)strlen(c.p1);
        int y = 0;
        for (int i = 0; i < 2 * N; i++) {
            if ((i % 2 ? c.p2 : c.p1)[i / 2 % P] == '0') { t[i] = 0.0f; continue; }
            t[i] = soft[y % c.cols * c.rows + y / c.cols];
            y++;
        }
        if (!m17::viterbi(t, N, b) || crcOf(b, n, c.crc, c.poly) != getBits(b + n, c.crc)) { return -1; }
        memcpy(info, b, (size_t)c.info);
        encode(c, info, sent);
        int e = 0;
        for (int i = 0; i < c.air(); i++) { e += (soft[i] > 0.0f) != (sent[i] != 0); }
        return e;
    }

    // ---- link information channel (4.5.3, 5.2) ----
    enum Rf { RF_RCCH = 0, RF_RTCH = 1, RF_RDCH = 2, RF_RTCH_C = 3 };
    enum Fc { FC_SACCH_NS = 0, FC_UDCH = 1, FC_SACCH_SF = 2, FC_IDLE = 3 };
    struct Lich {
        int v = -1;                                       // 7 bits
        int rf() const { return v >> 5 & 3; }
        int fc() const { return v >> 3 & 3; }
        int option() const { return v >> 1 & 3; }
        bool outbound() const { return v & 1; }           // from a repeater
        bool control() const { return rf() == RF_RCCH; }
        bool voice() const { return !control() && fc() != FC_UDCH; }        // with SACCH
        // the first / second half holds speech, otherwise FACCH1
        bool speech(int half) const { return fc() == FC_SACCH_SF && (option() >> (1 - half) & 1); }
        const Coding* cac() const { return outbound() ? &C_CAC : fc() == 1 ? &C_LONGCAC : &C_SHORTCAC; }
        // settings of table 5.2-2
        bool known() const {
            if (v < 0) { return false; }
            if (control()) { return outbound() ? fc() == 0 && option() != 3 : (fc() & 1) && option() == 0; }
            switch (fc()) {
            case FC_SACCH_NS: case FC_IDLE: return option() == 0;
            case FC_UDCH: return option() == 0 || option() == 3;
            default: return true;
            }
        }
    };
    inline void encodeLich(int v, int* sym) {
        const int par = (v >> 6 ^ v >> 5 ^ v >> 4 ^ v >> 3) & 1;                               // of the 4 highest bits
        for (int i = 0; i < 8; i++) { sym[i] = (i < 7 ? v >> (6 - i) & 1 : par) ? -3 : 3; }
    }
    // s: 8 symbol values without the scrambling
    inline Lich decodeLich(const float* s) {
        Lich l;
        int v = 0;
        for (int i = 0; i < 7; i++) { v = v << 1 | (s[i] < 0.0f); }
        int q[8];
        encodeLich(v, q);
        if ((s[7] < 0.0f) == (q[7] < 0)) { l.v = v; }
        return l;
    }

    // ---- layer 3 ----
    enum Msg { M_VCALL = 0x01, M_VCALL_IV = 0x03, M_TX_REL_EX = 0x07, M_TX_REL = 0x08, M_DCALL = 0x09, M_HEAD_DLY = 0x0F, M_IDLE = 0x10, M_DISC = 0x11 };
    enum CallType { CT_BROADCAST = 0, CT_CONFERENCE = 1, CT_UNSPEC = 2, CT_INDIVIDUAL = 4, CT_PSTN = 6, CT_SPEED = 7 };
    // VCALL (6.4.1.1), TX_REL (6.4.1.6), header of DCALL (6.4.1.3)
    struct CallInfo {
        bool valid = false;
        int type = 0;                                     // table 6.5-8
        bool emergency = false;
        int mode = -1;                                    // transmission mode: 0 4800/EHR, 2 9600/EHR, 3 9600/EFR
        int src = 0, dst = 0;
        int cipher = -1, key = 0;                         // table 6.5-24: 0 none, 1 scramble, 2 DES, 3 AES; -1 not told
        bool group() const { return type == CT_BROADCAST || type == CT_CONFERENCE; }
        void parse(const uint8_t* b) {                    // 64 bits
            const int m = (int)getBits(b + 2, 6);
            valid = true;
            emergency = b[8];
            type = (int)getBits(b + 16, 3);
            src = (int)getBits(b + 24, 16);
            dst = (int)getBits(b + 40, 16);
            if (m == M_VCALL) { mode = (int)getBits(b + 21, 3); }
            if (m == M_VCALL || m == M_DCALL) { cipher = (int)getBits(b + 56, 2); key = (int)getBits(b + 58, 6); }
        }
        void write(uint8_t* b, int msg) const {
            putBits(b, 8, (uint32_t)msg);
            putBits(b + 8, 8, emergency ? 0x80 : 0);
            putBits(b + 16, 3, (uint32_t)type); putBits(b + 19, 5, msg == M_VCALL ? (uint32_t)mode : 0);
            putBits(b + 24, 16, (uint32_t)src); putBits(b + 40, 16, (uint32_t)dst);
            putBits(b + 56, 2, msg == M_TX_REL ? 0 : (uint32_t)cipher); putBits(b + 58, 6, msg == M_TX_REL ? 0 : (uint32_t)key);
        }
    };
}
