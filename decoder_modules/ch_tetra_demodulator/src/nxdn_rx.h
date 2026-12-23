#pragma once
// NXDN receiver (NXDN TS 1-A): common 4FSK front end (fsk4_dsp.h) with the receive filter
// of 3.5, frame synchronisation, all symbols of a frame. One instance per transmission
// rate. Input 144 kS/s complex (analysis tap). No SDR++ dependencies, unit-testable.
//
// 9600 bit/s has 4800 symbols/s like the other 4FSK standards. For 4800 bit/s (2400
// symbols/s) the input is decimated to 72 kS/s and processed as if it were 144 kS/s: time
// runs twice as fast, all frequencies are doubled. Everything here is on this scale; k() is
// the factor to true frequencies, rescale() converts the results of the meter.
//
// The frame sync word has only 10 symbols and is found in noise and speech now and then. So
// a correlation >= 0.90 followed by a valid LICH only makes a candidate, which the caller
// (nxdn_link.h) takes when a CRC of the frame fits. Locked, the next frame sync word is
// searched +-4 samples around its place; a frame without it or without a valid LICH counts
// as lost, LOST_FRAMES of them in a row end the transmission.
//
// Deviation test patterns (TS 2-A 4.1.7, 4.1.8): +3 +3 -3 -3 and +1 +1 -1 -1 are tones of a
// quarter of the symbol rate with peak deviations of 4 / pi times the symbol deviation (3.6),
// measured in front of the receive filter. Their frequency gives the symbol rate (5.2.13).
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "fsk4_dsp.h"
#include "fsk4_meas.h"
#include "nxdn_phy.h"

namespace nxdn {
    constexpr int SPS = 10;                               // samples per symbol at 48 kS/s (scaled)
    constexpr int LOST_FRAMES = 6;                        // 0.48 s, 0.24 s
    using Meter = fsk4::Meter<FRAME_SYMS>;

    struct RxFrame {
        Lich lich;
        uint64_t sample = 0;          // 48 kS/s index (filter output) of the first sync symbol
        float unitHz = 0.0f;          // Hz per symbol unit (scaled)
        float freqHz = 0.0f;          // carrier (scaled)
        float levelDbfs = -200.0f;
        float sym[FRAME_SYMS];        // symbol values in units (+-1, +-3), as sent (scrambled)
        float wave[Meter::WAVE_LEN];
        float raw[Meter::RAW_LEN];
    };
    struct ToneResult {
        bool valid = false;
        int blocks = 0;
        double pos = 0.0, neg = 0.0;  // peak deviations against the carrier (Hz)
        double carrierHz = 0.0, seconds = 0.0;
        bool rateValid = false;
        double ratePpm = 0.0, rateSdPpm = 0.0;            // from the frequency of the tone
    };

    // results of the meter from the scaled to the true frequencies and times
    inline void rescale(fsk4::MeasResult& m, double k) {
        if (k == 1.0) { return; }
        for (int i = 0; i < 4; i++) { m.level[i] *= k; m.levelSd[i] *= k; }
        for (double* v : { &m.devOuter, &m.devInner, &m.carrierHz, &m.carrierMin, &m.carrierMax, &m.carrierSdHz, &m.settleHz, &m.filt.passAtHz, &m.filt.stopAtHz }) { *v *= k; }
        m.rateSpanS /= k;
        for (auto& p : m.trace) { p.t = (float)(p.t / k); p.carrierHz = (float)(p.carrierHz * k); }
    }

    inline fsk4::RxParams rxParams(int rate) {
        fsk4::RxParams p;
        p.sps = SPS;
        p.rrcSyms = 32;
        p.rxFilter = rxFilter;
        p.rxFilterMax = FILTER_MAX;
        p.chHz = rate ? 10500.0 : 8500.0;                 // 4800 bit/s: +-4.25 kHz
        p.wideHz = 15000.0;                               // 4800 bit/s: +-7.5 kHz
        return p;
    }

    class Receiver : public fsk4::FrontEnd {
    public:
        explicit Receiver(int rate_) : fsk4::FrontEnd(rxParams(rate_)), rate(rate_) {
            for (int h = 0; h < 3; h++) {
                for (int i = 0; i < 40; i++) { tc[h][i] = (float)std::cos(2.0 * M_PI * (h + 1) * i / 40.0); ts[h][i] = (float)std::sin(2.0 * M_PI * (h + 1) * i / 40.0); }
            }
            half = fsk4::lowpass(DEC_TAPS, 24000.0 / FS_IN, 7.0);
            reset();
        }
        // a frame; locked: at its place in the transmission, otherwise a candidate. Returns
        // whether it is taken
        void setFrame(std::function<bool(const RxFrame&, bool locked)> f) { onFrame = std::move(f); }
        void setLost(std::function<void()> f) { onLost = std::move(f); }
        void setEnd(std::function<void()> f) { onEnd = std::move(f); }
        void setTone(std::function<void(bool high, const ToneResult&)> f) { onTone = std::move(f); }
        double k() const { return rate ? 1.0 : 0.5; }
        double frameSec() const { return FRAME_SYMS / SYM_RATE[rate]; }
        // seconds since the start, of a sample at 48 kS/s
        double seconds(double s) const { return s / FS / k(); }
        // true input sample (144 kS/s) of filter output sample s
        int64_t trueInput(double s) const {
            const int64_t i = inputIndexOf(s);
            return rate ? i : 2 * i + 1 - (DEC_TAPS - 1) / 2;
        }
        // nothing received for a while: the channel may be free
        bool quiet() const { return st == SEARCH && n > lastTx + (uint64_t)(FS * k()); }
        void reset() {
            resetFrontEnd();
            decHist.assign(DEC_TAPS - 1, std::complex<float>(0, 0));
            decPh = 0;
            pend.clear();
            st = SEARCH;
            missed = 0;
            candR = 0.0f;
            lastTx = 0;
            for (int i = 0; i < 2; i++) { tone[i] = ToneResult(); toneLast[i] = 0; reg[i] = Reg(); }
        }
        // the transmission is over (told by its contents)
        void release() { st = SEARCH; missed = 0; candR = 0.0f; pend.clear(); }
        void process(const std::complex<float>* in, int count) {
            if (rate) { for (int i = 0; i < count; i++) { if (feed(in[i])) { sample48(); } } return; }
            const size_t base = decHist.size();
            decHist.insert(decHist.end(), in, in + count);
            for (size_t i = 0; i < (size_t)count; i++) {
                if ((decPh ^= 1) != 0) { continue; }
                std::complex<float> s(0, 0);
                const std::complex<float>* p = &decHist[base + i + 1 - DEC_TAPS];
                for (int t = 0; t < DEC_TAPS; t++) { s += p[t] * half[t]; }
                if (feed(s)) { sample48(); }
            }
            decHist.erase(decHist.begin(), decHist.end() - (DEC_TAPS - 1));
        }

    private:
        enum State { SEARCH, NEXT };
        static constexpr int DEC_TAPS = 63;
        static constexpr int TAIL = SPS + 2;              // samples needed behind the last symbol
        static constexpr int FRAME_LEN = FRAME_SYMS * SPS;
        static constexpr int LICH_END = BODY_AT * SPS;
        static constexpr int TONE_BLOCK = 480;
        struct Fit { float r = 0.0f, a = 0.0f, d = 0.0f; };
        struct Reg { double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0, last = 0, unwrap = 0; uint64_t x0 = 0; };

        Fit fit(uint64_t s0) const {
            float sy = 0, syy = 0, ssy = 0, ss = 0, sss = 0;
            for (int i = 0; i < SYNC_SYMS; i++) {
                const float v = y[(s0 + (uint64_t)(i * SPS)) & (BUF - 1)];
                sy += v; syy += v * v; ssy += SYNC[i] * v;
                ss += (float)SYNC[i]; sss += (float)(SYNC[i] * SYNC[i]);
            }
            const float N = SYNC_SYMS, cov = ssy - ss * sy / N, vs = sss - ss * ss / N, vy = syy - sy * sy / N;
            Fit f;
            if (vy <= 1e-9f) { return f; }
            f.r = cov / std::sqrt(vs * vy);
            f.a = cov / vs;
            f.d = (sy - f.a * ss) / N;
            return f;
        }
        // nominal 700 / 800 Hz per symbol unit
        static bool plausible(const Fit& f) { return f.a > 400.0f && f.a < 1300.0f && std::fabs(f.d) < 4000.0f; }
        Lich lichAt(uint64_t s0, const Fit& f) const {
            float s[LICH_SYMS], m = 0.0f;
            for (int i = 0; i < LICH_SYMS; i++) {
                const float v = (y[(s0 + (uint64_t)((LICH_AT + i) * SPS)) & (BUF - 1)] - f.d) / f.a;
                m += std::fabs(v);
                s[i] = scramble()[i] ? -v : v;
            }
            // only outer symbols
            if (m < 2.2f * LICH_SYMS) { return Lich(); }
            const Lich l = decodeLich(s);
            return l.known() ? l : Lich();
        }

        void sample48() {
            const uint64_t syncLen = (uint64_t)(SYNC_SYMS - 1) * SPS;
            if (n < (uint64_t)rrcTaps.size() + syncLen + Meter::RAW_PAD * SPS + 200) { return; }
            const uint64_t cur = n - 1;
            if (st == SEARCH && n % (TONE_BLOCK / 2) == 0) { toneCheck(); }
            // new frame sync words; also while the expected ones of a transmission are missing
            if (st == SEARCH || missed > 0) {
                const uint64_t s0 = cur - syncLen;
                const Fit f = fit(s0);
                if (f.r >= 0.90f && f.r > candR && plausible(f)) { candR = f.r; candAt = s0; }
                else if (candR > 0.0f && s0 > candAt) {
                    if (pend.size() < 32) { pend.push_back({ candAt, false }); }
                    candR = 0.0f;
                }
                for (size_t i = 0; i < pend.size(); ) {
                    Cand& c = pend[i];
                    if (!c.lichOk) {
                        if (cur < c.at + LICH_END) { break; }
                        if (lichAt(c.at, fit(c.at)).v < 0) { pend.erase(pend.begin() + (long)i); continue; }
                        c.lichOk = true;
                    }
                    i++;
                }
                if (!pend.empty() && cur >= pend.front().at + FRAME_LEN - SPS + TAIL) {
                    const uint64_t s = pend.front().at;
                    pend.pop_front();
                    build(s, fit(s));
                    if (onFrame && onFrame(u, false)) { taken(s); return; }
                }
            }
            if (st == NEXT) {
                if (!located) {
                    if (cur < expect + LICH_END + 4) { return; }
                    Fit best;
                    at = expect;
                    for (uint64_t q = expect - 4; q <= expect + 4; q++) {
                        const Fit f = fit(q);
                        if (f.r > best.r) { best = f; at = q; }
                    }
                    if (best.r < 0.6f || !plausible(best) || lichAt(at, best).v < 0) { lost(); return; }
                    located = true;
                }
                if (cur < at + FRAME_LEN - SPS + TAIL) { return; }
                build(at, fit(at));
                if (onFrame && onFrame(u, true)) { taken(at); } else if (st == NEXT) { lost(); }
            }
        }
        void taken(uint64_t s) {
            lastTx = n;
            if (released) { released = false; return; }
            st = NEXT;
            located = false;
            missed = 0;
            expect = s + FRAME_LEN;
            pend.clear();
            candR = 0.0f;
        }
        void lost() {
            located = false;
            expect += FRAME_LEN;
            missed++;
            if (missed >= LOST_FRAMES) { release(); lastTx = n; if (onEnd) { onEnd(); } }
            else if (onLost) { onLost(); }
        }
        void build(uint64_t s0, const Fit& f) {
            // scale and carrier from the sync, then refined with the decisions of the frame
            const int N = FRAME_SYMS;
            float a = f.a, d = f.d;
            u.lich = lichAt(s0, f);
            for (int i = 0; i < N; i++) { val[i] = y[(s0 + (uint64_t)(i * SPS)) & (BUF - 1)]; }
            // short bursts of the RCCH end with 48 symbols of guard time
            const int M = u.lich.v >= 0 && u.lich.control() && !u.lich.outbound() ? N - 48 : N;
            for (int it = 0; it < 3; it++) {
                double sy = 0, ss = 0, sss = 0, ssy = 0;
                for (int i = 0; i < M; i++) {
                    const double s = i < SYNC_SYMS ? SYNC[i] : slice((val[i] - d) / a);
                    sy += val[i]; ss += s; sss += s * s; ssy += s * val[i];
                }
                const double vs = sss - ss * ss / M, a2 = vs > 0.0 ? (ssy - ss * sy / M) / vs : 0.0;
                if (!(a2 > 0.6 * f.a && a2 < 1.6 * f.a)) { break; }
                a = (float)a2;
                d = (float)((sy - a2 * ss) / M);
            }
            u.sample = s0;
            u.unitHz = a;
            u.freqHz = d;
            for (int i = 0; i < N; i++) { u.sym[i] = (val[i] - d) / a; }
            const uint64_t c0 = s0 - (uint64_t)rrcDelay();     // the same symbol in yw, pw
            for (int m = 0; m < Meter::WAVE_LEN; m++) { u.wave[m] = y[(s0 - SPS + (uint64_t)m) & (BUF - 1)]; }
            for (int m = 0; m < Meter::RAW_LEN; m++) { u.raw[m] = yw[(c0 - Meter::RAW_PAD * SPS + (uint64_t)m) & (BUF - 1)]; }
            double sp = 0.0;
            for (int m = 0; m < (M - 1) * SPS; m++) { sp += pw[(c0 + (uint64_t)m) & (BUF - 1)]; }
            sp /= (M - 1) * SPS;
            u.levelDbfs = sp > 0.0 ? (float)(10.0 * std::log10(sp)) : -200.0f;
        }

        // the last 10 ms as mean + 1.2, 2.4, 3.6 kHz (whole periods: orthogonal), wideband
        // discriminator (4800 bit/s: 20 ms, half the frequencies)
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
            const double phase = std::atan2(-s[0], c[0]);
            for (int h = 0; h < 3; h++) { const double x = M_PI * 1200.0 * (h + 1) / FS, g = x / std::sin(x); c[h] *= g; s[h] *= g; }
            double hi = 0.0, lo = 0.0;
            for (int i = 0; i < 160; i++) {
                double v = 0.0;
                for (int h = 0; h < 3; h++) { const double w = 2.0 * M_PI * (h + 1) * i / 160.0; v += c[h] * std::cos(w) + s[h] * std::sin(w); }
                hi = (std::max)(hi, v);
                lo = (std::min)(lo, v);
            }
            const int q = amp2 > 1800.0 * 1800.0 ? 1 : 0;     // high or low deviation
            ToneResult& t = tone[q];
            Reg& r = reg[q];
            const bool gap = toneLast[q] == 0 || n - toneLast[q] > TONE_BLOCK / 2;
            if (toneLast[q] == 0 || n - toneLast[q] > (uint64_t)(2.0 * FS)) { t = ToneResult(); toneFirst[q] = n; }
            if (gap) { r = Reg(); r.x0 = n; r.last = phase; t.rateValid = false; }
            toneLast[q] = n;
            lastTx = n;                                       // no noise measurement
            const double g = 1.0 / (std::min)(++t.blocks, 200);
            t.pos += g * (hi * k() - t.pos);
            t.neg += g * (-lo * k() - t.neg);
            t.carrierHz += g * (mean * k() - t.carrierHz);
            t.seconds = (double)(n - toneFirst[q] + TONE_BLOCK) / FS / k();
            t.valid = t.blocks >= 10;
            // phase against a tone of exactly 1.2 kHz: its slope is the error of the symbol rate
            double dp = phase - r.last;
            while (dp > M_PI) { dp -= 2.0 * M_PI; }
            while (dp < -M_PI) { dp += 2.0 * M_PI; }
            r.unwrap += dp;
            r.last = phase;
            const double x = (double)(n - r.x0) / FS;
            r.n++; r.x += x; r.y += r.unwrap; r.xx += x * x; r.xy += x * r.unwrap; r.yy += r.unwrap * r.unwrap;
            if (r.n >= 100) {                                 // 0.5 s, 1 s
                const double sxx = r.xx - r.x * r.x / r.n, sxy = r.xy - r.x * r.y / r.n, syy = r.yy - r.y * r.y / r.n, b = sxy / sxx;
                t.ratePpm = b / (2.0 * M_PI * 1200.0) * 1e6;
                // half of the blocks overlap: only every second one counts
                t.rateSdPpm = std::sqrt(2.0 * (std::max)(0.0, syy - b * sxy) / (r.n - 2.0) / sxx) / (2.0 * M_PI * 1200.0) * 1e6;
                t.rateValid = true;
            }
            if (t.valid && onTone) { onTone(q == 1, t); }
        }

    public:
        // called within the frame callback: the transmission ends with this frame
        void releaseAfterFrame() { release(); released = true; }

    private:
        struct Cand { uint64_t at; bool lichOk; };
        const int rate;
        State st = SEARCH;
        std::deque<Cand> pend;
        RxFrame u;
        float val[FRAME_SYMS];
        uint64_t expect = 0, at = 0, candAt = 0, lastTx = 0;
        int missed = 0;
        bool located = false, released = false;
        float candR = 0.0f;
        std::vector<float> half;
        std::vector<std::complex<float>> decHist;
        int decPh = 0;
        float tc[3][40], ts[3][40];
        ToneResult tone[2];
        Reg reg[2];
        uint64_t toneFirst[2] = {}, toneLast[2] = {};
        std::function<bool(const RxFrame&, bool)> onFrame;
        std::function<void()> onLost, onEnd;
        std::function<void(bool, const ToneResult&)> onTone;
    };
}
