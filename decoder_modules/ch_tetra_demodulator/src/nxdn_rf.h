#pragma once
// NXDN transmitters on RF, NXDN TS 2-A version 1.1 (2012), values recommended there:
//  - adjacent channel power ratio (5.2.7): 55 dB or more. Here: mean spectrum over the frames
//    (4096 point FFT, 4 term Blackman-Harris window: 70 Hz; 5.2.7 asks for 100 Hz), power
//    around the carrier over the power within 4.0 / 8.3 kHz around +-6.25 / +-12.5 kHz from
//    the carrier. The bandwidth of the reference is the "authorized bandwidth": 6 / 11.25 kHz
//    (47 CFR 90.209)
//  - the same as ETSI defines it, for reference: EN 301 166 V2.1.1 (6.25 kHz; +-3.125 kHz,
//    4.375 kHz wide) and EN 300 113 V3.1.1 (12.5 kHz; filter of annex C), reference tuned to
//    the transmitter, adjacent channels at their nominal frequency: 60 dB
//  - transient frequency behaviour (5.2.3): mean frequency against the carrier of the
//    transmission after switching on (t1, t2) and before the power is gone (t3), mean over
//    1 ms
// Input: the 144 kS/s samples of the analysis tap, centred on the nominal frequency. The
// noise of the receiver is measured between transmissions. No SDR++ dependencies,
// unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>
#include "fsk4_dsp.h"

namespace nxdn {
    constexpr double ACPR_DB = 55.0;                      // table 5.2-2
    constexpr double ETSI_ACP_DB = 60.0;
    constexpr double ACPR_LIMITED_DB = 10.0;              // within this of the receiver noise: not rated
    constexpr double TRANS_T13_HZ[2] = { 6250.0, 12500.0 }, TRANS_T2_HZ[2] = { 3125.0, 6250.0 };   // table 5.2-1
    constexpr double TRANS_EXEMPT_DBM = 37.8;             // 6 W or less: t1 and t3 may exceed it
    // table 5.2-1 (ms); false: no values for this frequency
    struct TransTimes { double t1 = 0.0, t2 = 0.0, t3 = 0.0; };
    inline bool transTimes(double hz, TransTimes& t) {
        if (hz >= 30e6 && hz <= 174e6) { t = { 5.0, 20.0, 5.0 }; return true; }
        if (hz >= 406e6 && hz <= 512e6) { t = { 10.0, 25.0, 10.0 }; return true; }
        if (hz >= 806e6 && hz <= 940e6) { t = { 20.0, 50.0, 10.0 }; return true; }
        return false;
    }

    struct RfResult {
        int frames = 0;
        double acprDb[2] = { 0, 0 };         // channel below, above
        double etsiDb[2] = { 0, 0 };         // the same, ETSI
        bool floorValid = false;
        double floorDb[2] = { 0, 0 };        // the ratio the noise of the receiver alone gives
        double etsiFloorDb = 0.0;
        bool onValid = false, offValid = false;
        double t1Hz = 0.0, t2Hz = 0.0, t3Hz = 0.0;   // largest mean frequency difference (signed)
        TransTimes times;
        double acpr() const { return (std::min)(acprDb[0], acprDb[1]); }
        double etsi() const { return (std::min)(etsiDb[0], etsiDb[1]); }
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
            // power response of the filter of EN 300 113 annex C (-6 dB at +-4.25 kHz)
            const std::vector<float> c = fsk4::lowpass(289, 4250.0 / FS, 9.0);
            annexC.resize(800);
            for (int i = 0; i < 800; i++) {
                double v = 0.0;
                for (int k = 0; k < 289; k++) { v += c[k] * std::cos(2.0 * M_PI * i * 10.0 * (k - 144) / FS); }
                annexC[i] = v * v;
            }
            ring.assign(RING, cf(0, 0));
            reset();
        }
        void setFrequency(double hz) { rfHz = hz; }
        void reset() { n = 0; floorN = 0; offPending = false; beginTx(0, rate); }
        void push(const cf* x, int count) {
            for (int i = 0; i < count; i++) { ring[(n + (uint64_t)i) & (RING - 1)] = x[i]; }
            n += (uint64_t)count;
        }
        void beginTx(uint64_t tag, int rate_) {
            r = RfResult();
            curTag = tag;
            rate = rate_;
            std::fill(sum, sum + BANDS, 0.0);
            carrSum = pwrSum = 0.0;
            onPending = false;
        }
        // the transmitter values start anew within a transmission
        void restart() { const bool p = onPending; const uint64_t t = curTag; beginTx(t, rate); onPending = p; }
        // a frame of the transmission: input samples [from, to), carrier (Hz)
        void steady(int64_t from, int64_t to, double carrierHz) {
            double p[BANDS];
            if (!spectrum(from, to, carrierHz, rate, p)) { return; }
            r.frames++;
            for (int c = 0; c < BANDS; c++) { sum[c] += p[c]; }
            carrSum += carrierHz;
            for (int c = 0; c < 2; c++) { r.acprDb[c] = ratio(sum[0], sum[1 + c]); r.etsiDb[c] = ratio(sum[3], sum[4 + c]); }
            double s = 0.0;
            for (int64_t m = from; m < to; m += 8) { s += std::norm(at(m)); }
            pwrSum += s / (double)((to - from + 7) / 8);
            applyFloor();
            if (onPending) { onPending = false; edgeOn(); }
        }
        // first symbol of the transmission (input index); analysed with the first steady frame
        void requestOn(int64_t first) { onAt = first; onPending = true; }
        // last symbol; analysed 0.5 s later
        void requestOff(int64_t last) {
            if (r.frames == 0) { return; }
            offAt = last; offPending = true; offTag = curTag; offRes = r;
            offCarrier = carrSum / r.frames; offPower = pwrSum / r.frames;
        }
        // no transmission: noise of the receiver (the last 100 ms, the quietest of 8)
        void idle() {
            const int q = floorN % 8;
            for (int k = 0; k < 2; k++) { if (!spectrum((int64_t)n - (int64_t)(0.1 * FS), (int64_t)n, 0.0, k, floors[k][q])) { return; } }
            floorN++;
            const int cnt = (std::min)(floorN, 8);
            for (int k = 0; k < 2; k++) {
                int best = 0;
                for (int i = 1; i < cnt; i++) { if (floors[k][i][0] < floors[k][best][0]) { best = i; } }
                std::copy(floors[k][best], floors[k][best] + BANDS, fl[k]);
            }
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
            if (r.floorValid) {
                for (int c = 0; c < 2; c++) { r.floorDb[c] = ratio(sum[0] / r.frames, fl[rate][1 + c]); }
                r.etsiFloorDb = ratio(sum[3] / r.frames, fl[rate][4]);
            }
        }
        // BANDS mean powers: around the carrier, channel below, above; the same by ETSI
        bool spectrum(int64_t from, int64_t to, double c, int rt, double* p) const {
            const double sp = rt ? 12500.0 : 6250.0, ref = rt ? 5625.0 : 3000.0, half = rt ? 4150.0 : 2000.0;
            auto weight = [&](double f) {                // ETSI: adjacent channel
                f = std::fabs(f);
                return rt ? (f < 7990.0 ? annexC[(size_t)(f / 10.0 + 0.5)] : 0.0) : f <= 2187.5 ? 1.0 : 0.0;
            };
            if (!avail(from, to) || to - from < NF) { return false; }
            std::fill(p, p + BANDS, 0.0);
            int k = 0;
            std::vector<cf> x(NF);
            for (int64_t s = from; s + NF <= to; s += NF / 2, k++) {
                for (int i = 0; i < NF; i++) { x[i] = at(s + i) * win[i]; }
                fft(x);
                for (int i = 0; i < NF; i++) {
                    const double nom = (i < NF / 2 ? i : i - NF) * FS / NF, f = nom - c, e = std::norm(x[i]);
                    if (std::fabs(f) <= ref) { p[0] += e; }
                    else if (std::fabs(f + sp) <= half) { p[1] += e; }
                    else if (std::fabs(f - sp) <= half) { p[2] += e; }
                    p[3] += rt ? e * weight(f) : std::fabs(f) <= 3125.0 ? e : 0.0;
                    p[4] += e * weight(nom + sp);
                    p[5] += e * weight(nom - sp);
                }
            }
            for (int i = 0; i < BANDS; i++) { p[i] /= k; }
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

        static constexpr int BANDS = 6;
        int rate = 0;
        std::vector<float> win, lp;
        std::vector<double> annexC;
        std::vector<cf> tw, ring;
        uint64_t n = 0, curTag = 0, offTag = 0;
        double rfHz = 0.0;
        RfResult r, offRes;
        double sum[BANDS] = {}, carrSum = 0.0, pwrSum = 0.0, offCarrier = 0.0, offPower = 0.0;
        bool onPending = false, offPending = false;
        int64_t onAt = 0, offAt = 0;
        double floors[2][8][BANDS] = {}, fl[2][BANDS] = {};
        int floorN = 0;
    };
}
