#pragma once
// P25 transmitters on RF, TIA-102.CAAB-C (2010):
//  - adjacent channel power ratio (3.2.8.1): 67 dB or more, measurement bandwidth 6 kHz,
//    resolution bandwidth 100 Hz. Here: mean spectrum over the voice data units (4096 point
//    FFT, 4 term Blackman-Harris window: 70 Hz), power within +-9.5 kHz of the carrier over
//    the power within +-3 kHz around +-12.5 kHz from the carrier
//  - transient frequency behaviour (3.2.18, figures 1 and 2, table 3-23): mean frequency
//    against the carrier of the transmission after switching on (t1, t2) and before the
//    power is gone (t3), mean over 1 ms
// The method of measurement (TIA-102.CAAA) was not at hand: how the instants of switching and
// the reference power are defined there may differ.
// Input: the 144 kS/s samples of the analysis tap. The noise of the receiver is measured
// between transmissions. No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>
#include "fsk4_dsp.h"

namespace p25 {
    constexpr double ACPR_DB = 67.0;                      // 3.2.8.1
    constexpr double ACPR_LIMITED_DB = 10.0;              // within this of the receiver noise: not rated
    constexpr double TRANS_T13_HZ = 12500.0, TRANS_T2_HZ = 6250.0;   // 3.2.18
    constexpr double TRANS_EXEMPT_DBM = 37.8;             // 6 W or less: t1 and t3 may exceed it
    // table 3-23 (ms); false: no values for this frequency
    struct TransTimes { double t1 = 0.0, t2 = 0.0, t3 = 0.0; };
    inline bool transTimes(double hz, TransTimes& t) {
        if (hz >= 30e6 && hz <= 300e6) { t = { 5.0, 20.0, 5.0 }; return true; }
        if (hz > 300e6 && hz <= 512e6) { t = { 10.0, 25.0, 10.0 }; return true; }
        if (hz > 512e6 && hz <= 1000e6) { t = { 20.0, 50.0, 10.0 }; return true; }
        return false;
    }

    struct RfResult {
        int frames = 0;
        double acprDb[2] = { 0, 0 };         // -12.5, +12.5 kHz
        bool floorValid = false;
        double floorDb[2] = { 0, 0 };        // the ratio the noise of the receiver alone gives
        bool onValid = false, offValid = false;
        double t1Hz = 0.0, t2Hz = 0.0, t3Hz = 0.0;   // largest mean frequency difference (signed)
        TransTimes times;
        double acpr() const { return (std::min)(acprDb[0], acprDb[1]); }
        double floor() const { return (std::min)(floorDb[0], floorDb[1]); }
    };

    class RfMeter {
    public:
        using cf = std::complex<float>;
        static constexpr double FS = 144000.0;
        static constexpr int RING = 1 << 19;              // 3.6 s
        static constexpr int NF = 4096;
        static constexpr int NT = 65, HALF = NT / 2, AVG = 144;   // discriminator: filter, mean over 1 ms

        RfMeter() {
            win.resize(NF);
            for (int i = 0; i < NF; i++) {
                const double x = 2.0 * M_PI * i / NF;
                win[i] = (float)(0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2 * x) - 0.01168 * std::cos(3 * x));
            }
            tw.resize(NF / 2);
            for (int i = 0; i < NF / 2; i++) { tw[i] = cf((float)std::cos(2.0 * M_PI * i / NF), (float)-std::sin(2.0 * M_PI * i / NF)); }
            lp = fsk4::lowpass(NT, 22000.0 / FS, 6.0);
            ring.assign(RING, cf(0, 0));
            reset();
        }
        void setFrequency(double hz) { rfHz = hz; }
        void reset() { n = 0; floorN = 0; offPending = false; beginTx(0); }
        void push(const cf* x, int count) {
            for (int i = 0; i < count; i++) { ring[(n + (uint64_t)i) & (RING - 1)] = x[i]; }
            n += (uint64_t)count;
        }
        void beginTx(uint64_t tag) {
            r = RfResult();
            curTag = tag;
            refSum = sum[0] = sum[1] = carrSum = pwrSum = 0.0;
            onPending = false;
        }
        // the transmitter values start anew within a transmission
        void restart() { const bool p = onPending; const uint64_t t = curTag; beginTx(t); onPending = p; }
        // a data unit of the transmission: input samples [from, to), carrier (Hz)
        void steady(int64_t from, int64_t to, double carrierHz) {
            double p[3];
            if (!spectrum(from, to, carrierHz, p)) { return; }
            r.frames++;
            refSum += p[0]; sum[0] += p[1]; sum[1] += p[2];
            carrSum += carrierHz;
            for (int c = 0; c < 2; c++) { r.acprDb[c] = ratio(refSum, sum[c]); }
            double s = 0.0;
            for (int64_t m = from; m < to; m += 8) { s += std::norm(at(m)); }
            pwrSum += s / (double)((to - from + 7) / 8);
            applyFloor();
            if (onPending) { onPending = false; edgeOn(); }
        }
        // first symbol of the transmission (input index); analysed with the first steady data unit
        void requestOn(int64_t first) { onAt = first; onPending = true; }
        // last symbol; analysed 0.5 s later
        void requestOff(int64_t last) {
            if (r.frames == 0) { return; }
            offAt = last; offPending = true; offTag = curTag; offRes = r;
            offCarrier = carrSum / r.frames; offPower = pwrSum / r.frames;
        }
        // no transmission: noise of the receiver (the last 100 ms, the quietest of 8)
        void idle() {
            double p[3];
            if (!spectrum((int64_t)n - (int64_t)(0.1 * FS), (int64_t)n, 0.0, p)) { return; }
            for (int c = 0; c < 3; c++) { floors[floorN % 8][c] = p[c]; }
            floorN++;
            const int cnt = (std::min)(floorN, 8);
            int best = 0;
            for (int i = 1; i < cnt; i++) { if (floors[i][0] < floors[best][0]) { best = i; } }
            fl[0] = floors[best][1]; fl[1] = floors[best][2];
            applyFloor();
        }
        // switching off analysed: true with the tag and the results of that transmission
        bool poll(uint64_t& tag, RfResult& out) {
            if (!offPending || (int64_t)n < offAt + (int64_t)(0.5 * FS)) { return false; }
            offPending = false;
            edgeOff();
            tag = offTag;
            out = offRes;
            return true;
        }
        const RfResult& result() const { return r; }

    private:
        static double ratio(double a, double b) { return a > 0.0 && b > 0.0 ? 10.0 * std::log10(a / b) : 0.0; }
        const cf& at(int64_t m) const { return ring[(uint64_t)m & (RING - 1)]; }
        bool avail(int64_t from, int64_t to) const { return from >= 0 && from >= (int64_t)n - RING && to <= (int64_t)n && to > from; }
        void applyFloor() {
            r.floorValid = floorN > 0 && r.frames > 0;
            if (r.floorValid) { for (int c = 0; c < 2; c++) { r.floorDb[c] = ratio(refSum / r.frames, fl[c]); } }
        }
        // mean power around the carrier, at -12.5 and at +12.5 kHz
        bool spectrum(int64_t from, int64_t to, double c, double* p) {
            if (!avail(from, to) || to - from < NF) { return false; }
            p[0] = p[1] = p[2] = 0.0;
            int k = 0;
            std::vector<cf> x(NF);
            for (int64_t s = from; s + NF <= to; s += NF / 2, k++) {
                for (int i = 0; i < NF; i++) { x[i] = at(s + i) * win[i]; }
                fft(x);
                for (int i = 0; i < NF; i++) {
                    const double f = (i < NF / 2 ? i : i - NF) * FS / NF - c, e = std::norm(x[i]);
                    if (std::fabs(f) <= 9500.0) { p[0] += e; }
                    else if (std::fabs(f + 12500.0) <= 3000.0) { p[1] += e; }
                    else if (std::fabs(f - 12500.0) <= 3000.0) { p[2] += e; }
                }
            }
            for (int i = 0; i < 3; i++) { p[i] /= k; }
            return true;
        }
        void fft(std::vector<cf>& x) const {
            for (int i = 1, j = 0; i < NF; i++) {
                int b = NF >> 1;
                for (; j & b; b >>= 1) { j ^= b; }
                j ^= b;
                if (i < j) { std::swap(x[i], x[j]); }
            }
            for (int L = 2; L <= NF; L <<= 1) {
                const int st = NF / L;
                for (int i = 0; i < NF; i += L) {
                    for (int k = 0; k < L / 2; k++) { const cf u = x[i + k], v = x[i + k + L / 2] * tw[k * st]; x[i + k] = u + v; x[i + k + L / 2] = u - v; }
                }
            }
        }
        // mean power over 0.5 ms
        double env(int64_t m) const { double s = 0.0; for (int k = -36; k < 36; k++) { s += std::norm(at(m + k)); } return s / 72.0; }
        // largest mean frequency difference (1 ms) from 'carrier' within [a, b); parts with less
        // than ref - 20 dB are left out
        double worst(int64_t a, int64_t b, double carrier, double ref) const {
            const int N = (int)(b - a);
            std::vector<double> d(N, 0.0);
            std::vector<char> ok(N, 0);
            cf prev(0, 0);
            for (int i = -1; i < N; i++) {
                cf s(0, 0);
                for (int k = 0; k < NT; k++) { s += at(a + i + k - HALF) * lp[k]; }
                if (i >= 0) { ok[i] = std::norm(s) > 0.01 * ref && std::norm(prev) > 0.01 * ref; d[i] = std::arg(s * std::conj(prev)) * FS / (2.0 * M_PI) - carrier; }
                prev = s;
            }
            double sm = 0.0, w = 0.0;
            int cnt = 0;
            for (int i = 0; i < N; i++) {
                if (ok[i]) { sm += d[i]; cnt++; }
                if (i >= AVG && ok[i - AVG]) { sm -= d[i - AVG]; cnt--; }
                if (i >= AVG - 1 && cnt == AVG && std::fabs(sm / cnt) > std::fabs(w)) { w = sm / cnt; }
            }
            return w;
        }
        void edgeOn() {
            TransTimes t;
            if (!transTimes(rfHz, t)) { return; }
            const double ref = pwrSum / r.frames, car = carrSum / r.frames;
            int64_t e = -1;
            for (int64_t m = onAt; m > onAt - (int64_t)(0.5 * FS); m -= 36) {
                if (!avail(m - 40, m + 40)) { return; }
                if (env(m) < 1e-3 * ref) { e = m; break; }
            }
            const int64_t a = (int64_t)(t.t1 * FS / 1000.0), b = (int64_t)(t.t2 * FS / 1000.0);
            if (e < 0 || !avail(e - NT, e + a + b + NT)) { return; }
            r.times = t;
            r.t1Hz = worst(e, e + a, car, ref);
            r.t2Hz = worst(e + a, e + a + b, car, ref);
            r.onValid = true;
        }
        void edgeOff() {
            TransTimes t;
            if (!transTimes(rfHz, t)) { return; }
            int64_t e = -1;
            for (int64_t m = offAt; m < offAt + (int64_t)(0.45 * FS); m += 36) {
                if (!avail(m - 40, m + 40)) { return; }
                if (env(m) < 1e-3 * offPower) { e = m; break; }
            }
            const int64_t a = (int64_t)(t.t3 * FS / 1000.0);
            if (e < 0 || !avail(e - a - NT, e + NT)) { return; }
            offRes.times = t;
            offRes.t3Hz = worst(e - a, e, offCarrier, offPower);
            offRes.offValid = true;
        }

        std::vector<float> win, lp;
        std::vector<cf> tw, ring;
        uint64_t n = 0, curTag = 0, offTag = 0;
        double rfHz = 0.0;
        RfResult r, offRes;
        double refSum = 0.0, sum[2] = {}, carrSum = 0.0, pwrSum = 0.0, offCarrier = 0.0, offPower = 0.0;
        bool onPending = false, offPending = false;
        int64_t onAt = 0, offAt = 0;
        double floors[8][3] = {}, fl[2] = {};
        int floorN = 0;
    };
}
