#pragma once
// P25 phase 1 receiver (TIA-102.BAAA-A): common 4FSK front end (fsk4_dsp.h) with the
// integrate and dump filter of 9.6, frame synchronisation, network identifier, all symbols
// of a data unit. Input 144 kS/s complex (analysis tap), processed at 48 kS/s. No SDR++
// dependencies, unit-testable.
//
// Unlocked, a peak of the correlation with the 24 symbols of the frame sync >= 0.90 opens a
// candidate, taken when its network identifier decodes with at most 7 wrong bits. The data
// unit ID tells the length. Within speech the next frame sync is searched +-4 samples around
// the end of the data unit; 3 data units (540 ms) without one end the transmission. The
// length of packets is not evaluated: behind their first block the search starts anew.
//
// Deviation test patterns (9.4.1): +3 +3 -3 -3 is a tone of 1.2 kHz with a peak deviation of
// 2827 Hz, +1 +1 -1 -1 of 942 Hz, measured in front of the receive filter.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "fsk4_dsp.h"
#include "fsk4_meas.h"
#include "p25_phy.h"
#include "p25_rf.h"

namespace p25 {
    constexpr int SPS = 10;                               // samples per symbol at 48 kS/s
    constexpr int LOST_UNITS = 3;
    using LduMeter = fsk4::Meter<LDU_SYMS>;

    struct RxUnit {
        int duid = 0, nac = 0;
        bool nidOk = false;           // false: taken from the sequence of the data units
        int nidErrors = 0;            // wrong bits of the network identifier (of 63)
        int syms = 0;                 // length in symbols
        uint64_t sample = 0;          // 48 kS/s index (filter output) of the first sync symbol
        float unitHz = 0.0f;          // Hz per symbol unit, over the data unit
        float freqHz = 0.0f;          // carrier
        float levelDbfs = -200.0f;
        // variance of the power halfway between the symbols minus that at the symbol centres,
        // over the squared mean: about 0 with a constant envelope (C4FM), also in noise; about -0.47
        // with CQPSK, whose constellation points lie half a symbol away from the frequency symbols
        float midVar = 0.0f;
        float sym[LDU_SYMS];          // symbol values in units (+-1, +-3)
        float wave[LduMeter::WAVE_LEN];
        float raw[LduMeter::RAW_LEN];
    };
    struct ToneResult {
        bool valid = false;
        int blocks = 0;
        double pos = 0.0, neg = 0.0;  // peak deviations against the carrier (Hz)
        double carrierHz = 0.0, seconds = 0.0;
    };

    // channel filter flat to 8.3 kHz and wideband filter as for M17
    inline fsk4::RxParams rxParams() {
        fsk4::RxParams p;
        p.sps = SPS;
        p.rrcSyms = 24;
        p.rxFilter = rxFilter;
        p.rxFilterMax = RX_FILTER_MAX;
        p.chHz = 10500.0;
        p.wideHz = 15000.0;
        return p;
    }

    class Receiver : public fsk4::FrontEnd {
    public:
        enum { END_TERM = 1, END_LOST = 2 };
        Receiver() : fsk4::FrontEnd(rxParams()) {
            for (int h = 0; h < 3; h++) {
                for (int i = 0; i < 40; i++) { tc[h][i] = (float)std::cos(2.0 * M_PI * (h + 1) * i / 40.0); ts[h][i] = (float)std::sin(2.0 * M_PI * (h + 1) * i / 40.0); }
            }
            reset();
        }
        void setUnit(std::function<void(const RxUnit&)> f) { onUnit = std::move(f); }
        void setLost(std::function<void()> f) { onLost = std::move(f); }       // a data unit of the speech is missing
        void setEnd(std::function<void()> f) { onEnd = std::move(f); }         // signal lost
        void setRf(std::function<void(uint64_t, const RfResult&)> f) { onRf = std::move(f); }
        void setTone(std::function<void(bool high, const ToneResult&)> f) { onTone = std::move(f); }
        RfMeter& rf() { return rfm; }
        void reset() {
            resetFrontEnd();
            rfm.reset();
            pend.clear();
            st = SEARCH;
            missed = 0;
            open = false;
            candR = 0.0f;
            idleNext = lastTx = openUntil = 0;
            tone[0] = tone[1] = ToneResult();
            toneLast[0] = toneLast[1] = 0;
        }
        void process(const std::complex<float>* in, int count) {
            rfm.push(in, count);
            for (int i = 0; i < count; i++) { if (feed(in[i])) { sample48(); } }
            uint64_t tag;
            RfResult rr;
            if (rfm.poll(tag, rr) && onRf) { onRf(tag, rr); }
        }

    private:
        enum State { SEARCH, NEXT, NID, BODY };
        static constexpr int TAIL = SPS + 2;              // samples needed behind the last symbol
        static constexpr int NID_END = (SYNC_SYMS + NID_SYMS + 1) * SPS;
        static constexpr int TONE_BLOCK = 480;
        struct Fit { float r = 0.0f, a = 0.0f, d = 0.0f; };

        Fit fit(uint64_t s0) const {
            const auto& s = syncSymbols();
            float sy = 0, syy = 0, ssy = 0, ss = 0, sss = 0;
            for (int i = 0; i < SYNC_SYMS; i++) {
                const float v = y[(s0 + (uint64_t)(i * SPS)) & (BUF - 1)];
                sy += v; syy += v * v; ssy += s[i] * v;
                ss += (float)s[i]; sss += (float)(s[i] * s[i]);
            }
            const float N = SYNC_SYMS, cov = ssy - ss * sy / N, vs = sss - ss * ss / N, vy = syy - sy * sy / N;
            Fit f;
            if (vy <= 1e-9f) { return f; }
            f.r = cov / std::sqrt(vs * vy);
            f.a = cov / vs;
            f.d = (sy - f.a * ss) / N;
            return f;
        }
        static bool plausible(const Fit& f) { return f.a > 350.0f && f.a < 1000.0f && std::fabs(f.d) < 4000.0f; }

        // network identifier of the unit at s0; the status symbol behind 35 dibits is left out
        bool nid(uint64_t s0, int maxErr, int& nac, int& duid, int& err) const {
            const Fit f = fit(s0);
            if (!(f.a > 0.0f)) { return false; }
            uint64_t v = 0;
            for (int i = SYNC_SYMS; i < SYNC_SYMS + NID_SYMS; i++) {
                uint8_t b[2];
                bitsOf(slice((y[(s0 + (uint64_t)(airDibit(i) * SPS)) & (BUF - 1)] - f.d) / f.a), b);
                v = v << 2 | (uint64_t)(b[0] << 1 | b[1]);
            }
            err = decodeNid(v, maxErr, nac, duid);
            return err >= 0;
        }

        void begin(uint64_t s0, int nac, int duid, bool ok, int err) {
            st = BODY;
            cur0 = s0;
            u.nac = nac; u.duid = duid; u.nidOk = ok; u.nidErrors = err;
            u.syms = unitSyms(duid);
            pend.clear();
            candR = 0.0f;
        }
        void sample48() {
            const uint64_t syncLen = (uint64_t)(SYNC_SYMS - 1) * SPS;
            if (n < (uint64_t)rrcTaps.size() + syncLen + 2 * SPS + 200) { return; }
            const uint64_t cur = n - 1;
            if (st == SEARCH) {
                if (n % (TONE_BLOCK / 2) == 0) { toneCheck(); }
                if (open && cur > openUntil) { open = false; if (onEnd) { onEnd(); } }
                if (!open && pend.empty() && n >= idleNext) {
                    idleNext = n + (uint64_t)(FS / 4);
                    if (cur > lastTx + (uint64_t)FS) { rfm.idle(); }
                }
            }
            // new frame syncs; also while the expected ones of a transmission are missing
            if (st == SEARCH || (st == NEXT && missed > 0)) {
                const uint64_t s0 = cur - syncLen;
                const Fit f = fit(s0);
                if (f.r >= 0.90f && f.r > candR && plausible(f)) { candR = f.r; candAt = s0; }
                else if (candR > 0.0f && s0 > candAt) {
                    if (pend.size() < 16) { pend.push_back(candAt); }
                    candR = 0.0f;
                }
                while (!pend.empty() && cur >= pend.front() + NID_END) {
                    const uint64_t s = pend.front();
                    pend.pop_front();
                    int nac = 0, duid = 0, err = 0;
                    if (nid(s, 7, nac, duid, err)) { begin(s, nac, duid, true, err); break; }
                }
            }
            if (st == NEXT) {
                if (cur < expect + syncLen + 4 || !pend.empty()) { return; }
                Fit best;
                uint64_t at = expect;
                for (uint64_t k = expect - 4; k <= expect + 4; k++) {
                    const Fit f = fit(k);
                    if (f.r > best.r) { best = f; at = k; }
                }
                if (best.r >= 0.6f && plausible(best)) { cur0 = at; st = NID; return; }
                missed++;
                expect += (uint64_t)LDU_SYMS * SPS;
                last = last == DU_LDU1 ? DU_LDU2 : DU_LDU1;
                if (missed >= LOST_UNITS) { st = SEARCH; open = false; lastTx = cur; if (onEnd) { onEnd(); } }
                else if (onLost) { onLost(); }
            }
            else if (st == NID) {
                if (cur < cur0 + NID_END) { return; }
                int nac = 0, duid = 0, err = 0;
                if (nid(cur0, 11, nac, duid, err)) { begin(cur0, nac, duid, true, err); }
                else { begin(cur0, u.nac, last == DU_LDU1 ? DU_LDU2 : DU_LDU1, false, 0); }
            }
            else if (st == BODY) {
                if (cur < cur0 + (uint64_t)(u.syms - 1) * SPS + TAIL) { return; }
                emit();
            }
        }
        void emit() {
            const uint64_t s0 = cur0, end = s0 + (uint64_t)u.syms * SPS;
            // scale and carrier from the sync, then refined with the decisions of the data unit
            const Fit f = fit(s0);
            const int N = u.syms;
            float a = f.a, d = f.d;
            for (int i = 0; i < N; i++) { val[i] = y[(s0 + (uint64_t)(i * SPS)) & (BUF - 1)]; }
            for (int it = 0; it < 2; it++) {
                double sy = 0, ss = 0, sss = 0, ssy = 0;
                for (int i = 0; i < N; i++) {
                    const double s = i < SYNC_SYMS ? syncSymbols()[i] : slice((val[i] - d) / a);
                    sy += val[i]; ss += s; sss += s * s; ssy += s * val[i];
                }
                const double vs = sss - ss * ss / N, a2 = vs > 0.0 ? (ssy - ss * sy / N) / vs : 0.0;
                if (!(a2 > 0.7 * f.a && a2 < 1.4 * f.a)) { break; }
                a = (float)a2;
                d = (float)((sy - a2 * ss) / N);
            }
            u.sample = s0;
            u.unitHz = a;
            u.freqHz = d;
            for (int i = 0; i < N; i++) { u.sym[i] = (val[i] - d) / a; }
            const uint64_t c0 = s0 - (uint64_t)rrcDelay();     // the same symbol in yw, pw
            if (N == LDU_SYMS) {
                for (int m = 0; m < LduMeter::WAVE_LEN; m++) { u.wave[m] = y[(s0 - SPS + (uint64_t)m) & (BUF - 1)]; }
                for (int m = 0; m < LduMeter::RAW_LEN; m++) { u.raw[m] = yw[(c0 - LduMeter::RAW_PAD * SPS + (uint64_t)m) & (BUF - 1)]; }
            }
            double sp = 0.0, s1[2] = { 0, 0 }, s2[2] = { 0, 0 };
            const int M = (N - 1) * SPS;
            for (int m = 0; m < M; m++) {
                const double p = pw[(c0 + (uint64_t)m) & (BUF - 1)];
                sp += p;
                if (m % (SPS / 2) == 0) { const int k = m / (SPS / 2) % 2; s1[k] += p; s2[k] += p * p; }
            }
            sp /= M;
            u.levelDbfs = sp > 0.0 ? (float)(10.0 * std::log10(sp)) : -200.0f;
            auto var = [&](int k) { const double m = s1[k] / (N - 1); return s2[k] / (N - 1) - m * m; };
            u.midVar = sp > 0.0 ? (float)((var(1) - var(0)) / (sp * sp)) : 0.0f;
            lastTx = end;
            last = u.duid;
            missed = 0;
            switch (u.duid) {
            case DU_HDR: last = DU_LDU2; st = NEXT; break;    // LDU1 follows
            case DU_LDU1: case DU_LDU2: st = NEXT; break;
            default: st = SEARCH; break;
            }
            expect = end;
            open = u.duid != DU_TERM && u.duid != DU_TERMLC;
            openUntil = end + (uint64_t)(0.6 * FS);
            if (onUnit) { onUnit(u); }
        }

        // the last 10 ms as mean + 1.2, 2.4, 3.6 kHz (whole periods: orthogonal), wideband
        // discriminator
        void toneCheck() {
            const uint64_t PAD = 80;
            if (n < TONE_BLOCK + 3 * PAD) { return; }
            const uint64_t first = n - PAD - TONE_BLOCK, end = first + TONE_BLOCK;
            double sy = 0, syy = 0, c[3] = { 0, 0, 0 }, s[3] = { 0, 0, 0 };
            float pMin = 1e30f, pMax = 0.0f;
            for (uint64_t j = first - PAD; j < n; j++) { const float p = pw[j & (BUF - 1)]; pMin = (std::min)(pMin, p); pMax = (std::max)(pMax, p); }
            if (pMin < 0.4f * pMax) { return; }
            for (uint64_t j = first; j < end; j++) {
                const float v = yw[j & (BUF - 1)];
                const int ph = (int)(j % 40);
                sy += v; syy += (double)v * v;
                for (int h = 0; h < 3; h++) { c[h] += v * tc[h][ph]; s[h] += v * ts[h][ph]; }
            }
            const double N = TONE_BLOCK, mean = sy / N, var = syy / N - mean * mean;
            for (int h = 0; h < 3; h++) { c[h] *= 2.0 / N; s[h] *= 2.0 / N; }
            const double amp2 = c[0] * c[0] + s[0] * s[0];
            if (0.5 * amp2 < 0.8 * var || amp2 < 500.0 * 500.0 || amp2 > 5000.0 * 5000.0) { return; }
            for (int h = 0; h < 3; h++) { const double x = M_PI * 1200.0 * (h + 1) / FS, k = x / std::sin(x); c[h] *= k; s[h] *= k; }
            double hi = 0.0, lo = 0.0;
            for (int i = 0; i < 160; i++) {
                double v = 0.0;
                for (int h = 0; h < 3; h++) { const double w = 2.0 * M_PI * (h + 1) * i / 160.0; v += c[h] * std::cos(w) + s[h] * std::sin(w); }
                hi = (std::max)(hi, v);
                lo = (std::min)(lo, v);
            }
            const int k = amp2 > 1800.0 * 1800.0 ? 1 : 0;     // high or low deviation
            ToneResult& t = tone[k];
            if (toneLast[k] == 0 || n - toneLast[k] > (uint64_t)(2.0 * FS)) { t = ToneResult(); toneFirst[k] = n; }
            toneLast[k] = n;
            lastTx = n;                                       // no noise measurement
            const double g = 1.0 / (std::min)(++t.blocks, 200);
            t.pos += g * (hi - t.pos);
            t.neg += g * (-lo - t.neg);
            t.carrierHz += g * (mean - t.carrierHz);
            t.seconds = (double)(n - toneFirst[k] + TONE_BLOCK) / FS;
            t.valid = t.blocks >= 10;
            if (t.valid && onTone) { onTone(k == 1, t); }
        }

        State st = SEARCH;
        std::deque<uint64_t> pend;
        RxUnit u;
        float val[LDU_SYMS];
        uint64_t cur0 = 0, expect = 0, candAt = 0, idleNext = 0, lastTx = 0, openUntil = 0;
        int missed = 0, last = DU_LDU2;
        bool open = false;
        float candR = 0.0f;
        float tc[3][40], ts[3][40];
        ToneResult tone[2];
        uint64_t toneFirst[2] = {}, toneLast[2] = {};
        std::function<void(const RxUnit&)> onUnit;
        std::function<void()> onLost, onEnd;
        std::function<void(uint64_t, const RfResult&)> onRf;
        std::function<void(bool, const ToneResult&)> onTone;
        RfMeter rfm;
    };
}
