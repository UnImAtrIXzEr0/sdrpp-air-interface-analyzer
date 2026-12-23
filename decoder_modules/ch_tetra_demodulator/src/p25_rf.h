#pragma once
// P25 transmitters on RF: limits of TIA-102.CAAB-D (2013), measured as in TIA-102.CAAA-E.
//  - adjacent channel power ratio (CAAB 3.2.8.1, CAAA 2.2.8): 67 dB or more, measurement
//    bandwidth 6 kHz, resolution bandwidth 100 Hz, average power, reference: the power in the
//    authorized bandwidth (11.25 kHz), the smaller ratio of both sides counts. Here: mean
//    spectrum over the voice data units (20 ms, 4 term Blackman-Harris window: 100 Hz).
//    Offsets from the carrier of the transmitter; speech instead of the test pattern
//  - transient frequency behaviour (CAAB 3.2.18, figures 1 and 2, table 25, CAAA 2.2.18):
//    middle between the positive and negative peak of the demodulated signal (audio
//    bandwidth 15 kHz) in t1 and t2 after switching on and in t3 before switching off.
//    The transmitter captures the demodulator from a signal 30 dB weaker (2.2.18.2 m), n)):
//    that is where t1 starts and t3 ends. The peaks are taken over 4 symbols, a period of
//    the low deviation pattern. The high pass of 15 Hz is left out: it would hide a
//    lasting offset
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
    constexpr double ACPR_REF_HZ = 11250.0;               // authorized bandwidth at 12.5 kHz spacing (CAAA 1.4.4.8)
    // 3.2.8.1 does not hold in the 700 MHz band
    inline bool acprLimit(double hz) { return hz < 1e9 && !(hz >= 746e6 && hz <= 806e6); }
    constexpr double ACPR_LIMITED_DB = 10.0;              // within this of the receiver noise: not rated
    constexpr double TRANS_T13_HZ = 12500.0, TRANS_T2_HZ = 6250.0;   // 3.2.18
    constexpr double TRANS_EXEMPT_DBM = 37.8;             // 6 W or less: t1 and t3 may exceed it
    constexpr double TRANS_MOD_HZ = 2400.0;               // the middle of the peaks moves this much with speech
    // table 25 (ms); false: no values for this frequency
    struct TransTimes { double t1 = 0.0, t2 = 0.0, t3 = 0.0; };
    inline bool transTimes(double hz, TransTimes& t) {
        if (hz >= 30e6 && hz <= 300e6) { t = { 5.0, 20.0, 5.0 }; return true; }
        if (hz > 300e6 && hz <= 512e6) { t = { 10.0, 25.0, 10.0 }; return true; }
        if (hz > 512e6 && hz <= 1000e6) { t = { 20.0, 50.0, 10.0 }; return true; }
        return false;
    }

    // range of the mean frequency against the carrier of the transmission (Hz)
    struct TransRange {
        double lo = 0.0, hi = 0.0;
        // largest difference (signed), 'off': carrier against the assigned frequency
        double worst(double off = 0.0) const { return std::fabs(lo + off) > std::fabs(hi + off) ? lo + off : hi + off; }
    };

    struct RfResult {
        int frames = 0;
        double acprDb[2] = { 0, 0 };         // -12.5, +12.5 kHz
        bool floorValid = false;
        double floorDb[2] = { 0, 0 };        // the ratio the noise of the receiver alone gives
        bool onValid = false, offValid = false;
        TransRange t1, t2, t3;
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
        static constexpr int NW = 2880;                   // window: 20 ms
        static constexpr int NT = 65, HALF = NT / 2, PK = 120;   // discriminator: filters, peaks over 4 symbols

        RfMeter() {
            win.resize(NW);
            for (int i = 0; i < NW; i++) {
                const double x = 2.0 * M_PI * i / NW;
                win[i] = (float)(0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2 * x) - 0.01168 * std::cos(3 * x));
            }
            tw.resize(NF / 2);
            for (int i = 0; i < NF / 2; i++) { tw[i] = cf((float)std::cos(2.0 * M_PI * i / NF), (float)-std::sin(2.0 * M_PI * i / NF)); }
            lp = fsk4::lowpass(NT, 22000.0 / FS, 6.0);
            audio = fsk4::lowpass(NT, 15000.0 / FS, 6.0);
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
            if (!avail(from, to) || to - from < NW) { return false; }
            p[0] = p[1] = p[2] = 0.0;
            int k = 0;
            std::vector<cf> x(NF);
            for (int64_t s = from; s + NW <= to; s += NW / 2, k++) {
                for (int i = 0; i < NF; i++) { x[i] = i < NW ? at(s + i) * win[i] : cf(0, 0); }
                fft(x);
                for (int i = 0; i < NF; i++) {
                    const double f = (i < NF / 2 ? i : i - NF) * FS / NF - c, e = std::norm(x[i]);
                    if (std::fabs(f) <= 0.5 * ACPR_REF_HZ) { p[0] += e; }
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
        // power behind the filter of the discriminator
        double filtered(int64_t m, cf& s) const {
            s = cf(0, 0);
            for (int k = 0; k < NT; k++) { s += at(m + k - HALF) * lp[k]; }
            return std::norm(s);
        }
        // middle of the peaks against 'carrier' within [a, b); quiet: 2 ms without the
        // transmitter. Parts below ref - 30 dB or less than 10 dB above the noise are left out,
        // false when that is more than half
        bool middle(int64_t a, int64_t b, int64_t quiet, double carrier, double ref, TransRange& out) const {
            const int N = (int)(b - a), G = HALF;
            double noise = 0.0;
            cf s, prev(0, 0);
            for (int i = 0; i < 288; i++) { noise += filtered(quiet + i, s) / 288.0; }
            const double thr = (std::max)(1e-3 * ref, 10.0 * noise);
            std::vector<float> d(N + 2 * G, 0.0f), y(N, 0.0f);
            std::vector<char> ok(N + 2 * G, 0);
            bool was = false;
            int last = -1;
            for (int i = 0; i <= N; i++) {
                const bool is = filtered(a + i - 1, s) > thr;
                if (i > 0 && is && was) {
                    const int q = G + i - 1;
                    d[q] = (float)(std::arg(s * std::conj(prev)) * FS / (2.0 * M_PI) - carrier);
                    ok[q] = 1;
                    // gaps take the nearest value: no noise through the audio filter
                    for (int g = last + 1; g < q; g++) { d[g] = last < 0 || q - g < g - last ? d[q] : d[last]; }
                    last = q;
                }
                was = is;
                prev = s;
            }
            if (last < 0) { return false; }
            for (int g = last + 1; g < N + 2 * G; g++) { d[g] = d[last]; }
            for (int i = 0; i < N; i++) { for (int k = 0; k < NT; k++) { y[i] += d[i + k] * audio[k]; } }
            int run = 0, cnt = 0;
            for (int i = 0; i < N; i++) {
                run = ok[G + i] ? run + 1 : 0;
                if (run < PK) { continue; }
                const auto mm = std::minmax_element(y.begin() + (i - PK + 1), y.begin() + (i + 1));
                const double v = 0.5 * ((double)*mm.first + (double)*mm.second);
                if (cnt == 0) { out.lo = out.hi = v; }
                out.lo = (std::min)(out.lo, v);
                out.hi = (std::max)(out.hi, v);
                cnt++;
            }
            return 2 * cnt >= N;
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
            if (e < 0 || !avail(e - 504 - NT, e + a + b + NT)) { return; }
            r.times = t;
            const int64_t q = e - 504;                    // 3.5 ms before
            r.onValid = middle(e, e + a, q, car, ref, r.t1) && middle(e + a, e + a + b, q, car, ref, r.t2);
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
            if (e < 0 || !avail(e - a - NT, e + 504 + NT)) { return; }
            offRes.times = t;
            offRes.offValid = middle(e - a, e, e + 216, offCarrier, offPower, offRes.t3);
        }

        std::vector<float> win, lp, audio;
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
