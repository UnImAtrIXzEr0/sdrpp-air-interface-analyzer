#pragma once
// C4FM (System Fusion) receiver, Yaesu Amateur Radio Digital Standards 1.02: common 4FSK
// front end (fsk4_dsp.h, RRC alpha 0.2), frame synchronisation on the 20 symbols of the
// frame sync, all 480 symbols of a frame. Input 144 kS/s complex (analysis tap), processed
// at 48 kS/s. No SDR++ dependencies, unit-testable.
//
// Frame sync: least squares fit y = a * s + d of the sync symbols on the RRC output (a: Hz
// per symbol unit, 900 wide and 450 narrow; d: carrier). Unlocked, a peak of the
// correlation >= 0.90 with a plausible deviation opens a candidate, which the caller
// confirms when its FICH decodes. Locked, the next sync is searched +-4 samples around one
// frame later; 4 frames without one end the transmission (4.7 (2)).
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "fsk4_dsp.h"
#include "fsk4_meas.h"
#include "fsk4_rf.h"
#include "ysf_phy.h"

namespace ysf {
    constexpr int SPS = 10;                             // samples per symbol at 48 kS/s
    constexpr int FRAME_LEN = FRAME_SYMS * SPS;
    constexpr int LOST_FRAMES = 4;                      // N2 of 4.7 (2)
    using Meter480 = fsk4::Meter<FRAME_SYMS>;

    struct RxFrame {
        bool valid = false;           // false: no sync at the expected position
        uint64_t sample = 0;          // 48 kS/s index (RRC output) of the first sync symbol
        float corr = 0.0f;
        float unitHz = 0.0f;          // Hz per symbol unit, over the frame
        float freqHz = 0.0f;          // carrier over the frame
        float levelDbfs = -200.0f;
        float sym[FRAME_SYMS];        // symbol values in units (+-1, +-3)
        float wave[Meter480::WAVE_LEN];
        float raw[Meter480::RAW_LEN];
        // largest deviation over the frame, both directions against the carrier, and what the
        // noise may add to it (3 sigma)
        float peakPos = 0.0f, peakNeg = 0.0f, peakNoise = 0.0f;
    };

    // channel filter flat to 8.3 kHz and wideband filter as for M17; RRC over 24 symbols
    // (roll-off 0.2 decays slowly)
    inline fsk4::RxParams rxParams() {
        fsk4::RxParams p;
        p.alpha = 0.2;
        p.sps = SPS;
        p.rrcSyms = 24;
        p.chHz = 10500.0;
        p.wideHz = 15000.0;
        return p;
    }

    class Receiver : public fsk4::FrontEnd {
    public:
        Receiver() : fsk4::FrontEnd(rxParams()) {
            // peak deviation: 5 kHz low pass on the wideband discriminator (the modulation ends
            // at 2.88 kHz, its noise rises with the frequency), compensated for the average of
            // the discriminator over a sample
            std::vector<float> l = fsk4::lowpass(PK_TAPS - 2, 5000.0 / FS, 6.0);
            pkTaps.assign(PK_TAPS, 0.0f);
            const float c = 1.0f / 24.0f;
            for (int k = 0; k < PK_TAPS - 2; k++) {
                pkTaps[k] -= c * l[k];
                pkTaps[k + 1] += (1.0f + 2.0f * c) * l[k];
                pkTaps[k + 2] -= c * l[k];
            }
            reset();
        }
        void setCallback(std::function<void(const RxFrame&)> cb) { onFrame = std::move(cb); }
        void setRfCallback(std::function<void(uint64_t, const fsk4::RfResult&)> cb) { onRf = std::move(cb); }
        fsk4::RfMeter& rf() { return rfm; }
        void reset() {
            resetFrontEnd();
            rfm.reset();
            pend.clear();
            locked = false;
            missed = 0;
            candR = 0.0f;
            idleNext = 0;
            lastTx = 0;
        }
        // called from the frame callback: the frame decoded, the next one follows
        void confirm(const RxFrame& f) {
            locked = true;
            expect = f.sample + FRAME_LEN;
            missed = 0;
            lastTx = f.sample;
        }
        void unlock() { locked = false; }
        bool isLocked() const { return locked; }
        int missedFrames() const { return missed; }

        void process(const std::complex<float>* in, int count) {
            rfm.push(in, count);
            for (int i = 0; i < count; i++) { if (feed(in[i])) { sample48(); } }
            uint64_t tag;
            fsk4::RfResult rr;
            if (rfm.poll(tag, rr) && onRf) { onRf(tag, rr); }
        }

    private:
        static constexpr int PK_TAPS = 41;
        static constexpr int TAIL = SPS + 2;           // samples needed behind the last symbol
        struct Fit { float r = 0.0f, a = 0.0f, d = 0.0f; };
        struct Pending { uint64_t s0; float r; };

        // fit of the frame sync with its first symbol at sample s0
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
        static bool plausible(const Fit& f) { return f.a > 250.0f && f.a < 1500.0f && std::fabs(f.d) < 4000.0f; }

        void sample48() {
            const uint64_t syncLen = (uint64_t)(SYNC_SYMS - 1) * SPS;
            if (n < (uint64_t)rrcTaps.size() + syncLen + 2 * SPS + 200) { return; }
            const uint64_t cur = n - 1;
            // receiver noise between the transmissions, every 250 ms
            if (!locked && pend.empty() && n >= idleNext) {
                idleNext = n + (uint64_t)(FS / 4);
                if (cur > lastTx + (uint64_t)FS) { rfm.idle(); }
            }
            while (!pend.empty() && cur >= pend.front().s0 + (uint64_t)FRAME_LEN - SPS + TAIL) {
                const Pending p = pend.front();
                pend.pop_front();
                const bool was = locked;
                emit(p);
                if (locked) { pend.clear(); }          // candidates inside the accepted frame
                else if (was) { break; }
            }
            if (locked) {
                if (!pend.empty() || cur < expect + syncLen + 4) { return; }
                Fit best;
                uint64_t at = expect;
                for (uint64_t k = expect - 4; k <= expect + 4; k++) {
                    const Fit f = fit(k);
                    if (f.r > best.r) { best = f; at = k; }
                }
                if (best.r >= 0.6f && plausible(best)) { pend.push_back({ at, best.r }); return; }
                missed++;
                expect += FRAME_LEN;
                frame.valid = false;
                frame.sample = expect - FRAME_LEN;
                if (missed >= LOST_FRAMES) { locked = false; }
                if (onFrame) { onFrame(frame); }
                return;
            }
            const uint64_t s0 = cur - syncLen;
            const Fit f = fit(s0);
            if (f.r >= 0.90f && f.r > candR && plausible(f)) { candR = f.r; candAt = s0; return; }
            if (candR > 0.0f && s0 > candAt) {
                if (pend.size() < 16) { pend.push_back({ candAt, candR }); }
                candR = 0.0f;
            }
        }

        void emit(const Pending& p) {
            RxFrame& fr = frame;
            const uint64_t s0 = p.s0;
            fr.valid = true;
            fr.sample = s0;
            fr.corr = p.r;
            // scale and carrier from the sync, then refined with the decisions of the frame
            Fit f = fit(s0);
            float a = f.a, d = f.d;
            float v[FRAME_SYMS];
            for (int i = 0; i < FRAME_SYMS; i++) { v[i] = y[(s0 + (uint64_t)(i * SPS)) & (BUF - 1)]; }
            for (int it = 0; it < 2; it++) {
                double sy = 0, ss = 0, sss = 0, ssy = 0;
                for (int i = 0; i < FRAME_SYMS; i++) {
                    const double s = i < SYNC_SYMS ? syncSymbols()[i] : slice((v[i] - d) / a);
                    sy += v[i]; ss += s; sss += s * s; ssy += s * v[i];
                }
                const double N = FRAME_SYMS, vs = sss - ss * ss / N;
                const double a2 = vs > 0.0 ? (ssy - ss * sy / N) / vs : 0.0;
                if (!(a2 > 0.7 * f.a && a2 < 1.4 * f.a)) { break; }
                a = (float)a2;
                d = (float)((sy - a2 * ss) / N);
            }
            fr.unitHz = a;
            fr.freqHz = d;
            for (int i = 0; i < FRAME_SYMS; i++) { fr.sym[i] = (v[i] - d) / a; }
            for (int m = 0; m < Meter480::WAVE_LEN; m++) { fr.wave[m] = y[(s0 - SPS + (uint64_t)m) & (BUF - 1)]; }
            const uint64_t c0 = s0 - (uint64_t)rrcDelay();     // the same symbol in yw, pw
            for (int m = 0; m < Meter480::RAW_LEN; m++) { fr.raw[m] = yw[(c0 - Meter480::RAW_PAD * SPS + (uint64_t)m) & (BUF - 1)]; }
            double sp = 0.0;
            for (int m = 0; m < FRAME_LEN - SPS; m++) { sp += pw[(c0 + (uint64_t)m) & (BUF - 1)]; }
            sp /= FRAME_LEN - SPS;
            fr.levelDbfs = sp > 0.0 ? (float)(10.0 * std::log10(sp)) : -200.0f;
            peaks(fr, c0);
            const bool was = locked;
            locked = false;
            if (onFrame) { onFrame(fr); }
            // not confirmed although the transmission goes on: the timing stays
            if (!locked && was && !ended) { locked = true; expect = s0 + FRAME_LEN; missed = 0; }
            ended = false;
        }
        void peaks(RxFrame& fr, uint64_t c0) const {
            double hp = 0.0;
            float mx = -1e9f, mn = 1e9f, z1 = 0.0f, z2 = 0.0f;
            const int M = FRAME_LEN - SPS;
            auto peak = [](float a, float b, float c) {          // parabola through 3 samples
                const float den = a - 2.0f * b + c;
                return std::fabs(den) > 1e-6f ? b - 0.125f * (a - c) * (a - c) / den : b;
            };
            for (int m = 0; m < M; m++) {
                float s = 0.0f;
                const uint64_t c = c0 + (uint64_t)m;
                for (int k = 0; k < PK_TAPS; k++) { s += pkTaps[k] * yw[(c + (uint64_t)k - PK_TAPS / 2) & (BUF - 1)]; }
                const float r = yw[c & (BUF - 1)] - s;
                hp += (double)r * r;
                if (m >= 2) {
                    if (z1 >= z2 && z1 >= s) { mx = (std::max)(mx, peak(z2, z1, s)); }
                    if (z1 <= z2 && z1 <= s) { mn = (std::min)(mn, peak(z2, z1, s)); }
                }
                z2 = z1; z1 = s;
            }
            fr.peakPos = mx - fr.freqHz;
            fr.peakNeg = fr.freqHz - mn;
            // noise of the discriminator grows with the frequency: power up to f ~ f^3; from the
            // part above 5 kHz (to about 14 kHz) to the part below
            fr.peakNoise = (float)(3.0 * std::sqrt(hp / M * 0.05));
        }

    public:
        // from the frame callback: the transmission ended with this frame (terminator)
        void finish() { locked = false; ended = true; }

    private:
        std::vector<float> pkTaps;
        std::deque<Pending> pend;
        RxFrame frame;
        bool locked = false, ended = false;
        uint64_t expect = 0;
        int missed = 0;
        float candR = 0.0f;
        uint64_t candAt = 0;
        uint64_t idleNext = 0, lastTx = 0;
        std::function<void(const RxFrame&)> onFrame;
        std::function<void(uint64_t, const fsk4::RfResult&)> onRf;
        fsk4::RfMeter rfm;
    };
}
