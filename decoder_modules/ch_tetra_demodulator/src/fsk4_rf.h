#pragma once
// 4FSK transmitters (M17, DMR) on RF, measured as ETSI EN 300 113 V3.1.1 does for a
// 12.5 kHz channel (land mobile, constant envelope angle modulation). DMR refers to this
// standard (TS 102 361-1 10.1.0); M17 2.2.0 sets no limits for this. Amateur radio
// equipment is not subject to EN 300 113, so the program rates against it as a reference
// only ("Bezug EN 300 113"):
//  - adjacent and alternate channel power (7.4): rms power through the filter of
//    annex C (-6 dB at +-4.25 kHz, table C.1) centred +-12.5 / +-25 kHz from the
//    nominal frequency (-6 dB points at 8.25 / 20.75 kHz, table 3), against the 0 dB
//    response of the same filter tuned to the transmitter (7.4.2 b, here modulated);
//    limit -60 dBc, need not be below -37 dBm (7.4.3)
//  - adjacent channel transient power (7.9.3.3.2): peak envelope through the same
//    filter at +-12.5 kHz over about 50 ms around switching on and off; constant
//    envelope: -50 dBc, need not be below -27 dBm (7.9.4.2.1)
// Input: the 144 kS/s samples of the analysis tap, centred on the nominal (VFO)
// frequency. The levels refer to the SDR input; dBm limits need the transmitter
// power at its antenna (setting). The noise of the receiver is measured between
// transmissions: values within 10 dB of it (transients: 13 dB, peak of noise) are
// limited by the receiver and not rated. No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace fsk4 {
    constexpr double EN113_SPACING_HZ = 12500.0;      // channel separation
    constexpr double EN113_ACP_DBC = -60.0;           // 7.4.3
    constexpr double EN113_ACP_DBM = -37.0;           // 0.2 uW
    constexpr double EN113_TRANS_DBC = -50.0;         // 7.9.4.2.1, 12.5 kHz
    constexpr double EN113_TRANS_DBM = -27.0;         // 2 uW
    constexpr double EN113_LIMITED_DB = 10.0;         // within this of the receiver noise: not rated
    constexpr double EN113_LIMITED_PEAK_DB = 13.0;    // peaks of noise over 50 ms

    // results of one transmission; channels: 0 = -25, 1 = -12.5, 2 = +12.5, 3 = +25 kHz
    struct RfResult {
        int frames = 0;               // steady frames in the average
        double refDbfs = -200.0;      // 0 dB response (filter on the transmitter)
        double acpDbc[4] = { 0, 0, 0, 0 };
        bool floorValid = false;      // receiver noise measured between transmissions
        double floorDbc[4] = { 0, 0, 0, 0 };   // that noise against the 0 dB response
        bool onValid = false, offValid = false;
        double onDbc[2] = { 0, 0 }, offDbc[2] = { 0, 0 };   // peak at -12.5 / +12.5 kHz
        double transFloorDbc = 0.0;   // mean noise at +-12.5 kHz against the 0 dB response
        // M17 and DMR key with modulation, so the window around switching holds peaks
        // of the modulation too: their peak in steady frames, for comparison
        bool modPeakValid = false;
        double modPeakDbc = 0.0;
        // worst values
        double acpAdj() const { return (std::max)(acpDbc[1], acpDbc[2]); }
        double acpAlt() const { return (std::max)(acpDbc[0], acpDbc[3]); }
        bool transValid() const { return onValid || offValid; }
        double trans() const {
            double v = -300.0;
            if (onValid) { v = (std::max)(v, (std::max)(onDbc[0], onDbc[1])); }
            if (offValid) { v = (std::max)(v, (std::max)(offDbc[0], offDbc[1])); }
            return v;
        }
    };

    class RfMeter {
    public:
        using cf = std::complex<float>;
        static constexpr double FS = 144000.0;
        static constexpr int RING = 1 << 19;          // 3.6 s
        static constexpr int NT = 289;                // filter length (2 ms)
        static constexpr int HALF = NT / 2;
        static constexpr int STEADY_STRIDE = 16;      // rms: every 16th output (0.11 ms)
        static constexpr int EDGE_STRIDE = 2;         // peaks: every 2nd output (14 us)
        static constexpr double OFFS[4] = { -25000.0, -12500.0, 12500.0, 25000.0 };

        RfMeter() {
            // annex C filter (12.5 kHz): -6 dB at 4.25 kHz (D2), -2 dB within 3 .. 4.35 kHz,
            // -26 dB within 4.15 .. 5.5 kHz, -90 dB below 9.5 kHz (tables C.1 to C.3):
            // windowed sinc, cutoff 4.25 kHz, Kaiser beta 9 over 289 taps (transition
            // about +-1.4 kHz around the cutoff)
            std::vector<double> d(NT);
            const double fc = 4250.0 / FS;
            auto i0 = [](double x) {
                double s = 1.0, t = 1.0;
                for (int k = 1; k < 60; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; }
                return s;
            };
            double sum = 0.0;
            for (int k = 0; k < NT; k++) {
                int x = k - HALF;
                double sinc = x == 0 ? 2.0 * fc : std::sin(2.0 * M_PI * fc * x) / (M_PI * x);
                double r = (double)x / HALF;
                d[k] = sinc * i0(9.0 * std::sqrt((std::max)(0.0, 1.0 - r * r))) / i0(9.0);
                sum += d[k];
            }
            g.resize(NT);
            for (int k = 0; k < NT; k++) { g[k] = (float)(d[k] / sum); }
            for (int c = 0; c < 4; c++) { tune(off[c], OFFS[c]); }
            tune(carr, 0.0);
            ring.assign(RING, cf(0, 0));
            reset();
        }
        void reset() {
            n = 0;
            floorN = 0;
            beginTx(0);
        }
        // samples of the tap, in order
        void push(const cf* x, int count) {
            for (int i = 0; i < count; i++) { ring[(n + (uint64_t)i) & (RING - 1)] = x[i]; }
            n += (uint64_t)count;
        }
        uint64_t count() const { return n; }

        void beginTx(uint64_t tag) {
            r = RfResult();
            refSum = 0.0;
            for (double& s : acpSum) { s = 0.0; }
            sumN = 0;
            modPeak = 0.0;
            curTag = tag;
            onPending = false;   // a pending switching off of the previous one stays
            carrHz = 0.0;
            tune(carr, 0.0);
            applyFloor();
        }
        // a frame of the transmission, fully modulated: input samples [from, to)
        void steady(int64_t from, int64_t to, double carrierHz) {
            if (!avail(from, to)) { return; }
            if (std::fabs(carrierHz - carrHz) > 50.0) { carrHz = carrierHz; tune(carr, carrHz); }
            double s0 = 0.0, s[4] = { 0, 0, 0, 0 };
            int k = 0;
            for (int64_t m = from; m < to; m += STEADY_STRIDE, k++) {
                s0 += std::norm(filt(carr, m));
                for (int c = 0; c < 4; c++) { s[c] += std::norm(filt(off[c], m)); }
            }
            if (k == 0) { return; }
            // peaks of the modulation alone (first 5 frames, 40 ms each like the windows)
            if (sumN < 5) {
                double pk = 0.0;
                for (int64_t m = from; m < to; m += EDGE_STRIDE) {
                    pk = (std::max)(pk, (double)std::norm(filt(off[1], m)));
                    pk = (std::max)(pk, (double)std::norm(filt(off[2], m)));
                }
                modPeak = (std::max)(modPeak, pk);
            }
            refSum += s0 / k;
            for (int c = 0; c < 4; c++) { acpSum[c] += s[c] / k; }
            sumN++;
            r.frames = sumN;
            double ref = refSum / sumN;
            r.refDbfs = db(ref);
            for (int c = 0; c < 4; c++) { r.acpDbc[c] = db(acpSum[c] / sumN) - r.refDbfs; }
            r.modPeakValid = modPeak > 0.0;
            r.modPeakDbc = db(modPeak) - r.refDbfs;
            applyFloor();
            if (onPending && sumN >= 5) { onPending = false; edgeOn(); }
        }
        // start of the transmission (first preamble symbol, input index): the switching on
        // is analysed when the 0 dB response is known (5 frames)
        void requestOn(int64_t preambleStart) {
            onAt = preambleStart;
            onPending = true;
            if (sumN >= 5) { onPending = false; edgeOn(); }
        }
        // end of the transmission (last symbol, input index): analysed 0.5 s later
        void requestOff(int64_t lastSymbol) {
            if (sumN < 1) { return; }
            offAt = lastSymbol;
            offPending = true;
            offTag = curTag;
            offRes = r;
        }
        // no transmission: noise of the receiver in the channels (from the last 50 ms)
        void idle() {
            if (n < (uint64_t)(FS * 0.06)) { return; }
            int64_t to = (int64_t)n - HALF - 1, from = to - (int64_t)(FS * 0.05);
            if (!avail(from, to)) { return; }
            double s0 = 0.0, s[4] = { 0, 0, 0, 0 };
            int k = 0;
            for (int64_t m = from; m < to; m += STEADY_STRIDE, k++) {
                s0 += std::norm(filt(carr0(), m));
                for (int c = 0; c < 4; c++) { s[c] += std::norm(filt(off[c], m)); }
            }
            s0 /= k;
            // the quietest of the last 8 measurements (a signal in the channel is no noise)
            Floor f;
            f.ch = s0;
            for (int c = 0; c < 4; c++) { f.acp[c] = s[c] / k; }
            floors[floorN % 8] = f;
            floorN++;
            int best = 0, cnt = (std::min)(floorN, 8);
            for (int i = 1; i < cnt; i++) { if (floors[i].ch < floors[best].ch) { best = i; } }
            fl = floors[best];
            applyFloor();
        }
        // due work (switching off); returns true and the tag when a finished transmission got its result
        bool poll(uint64_t& tag, RfResult& out) {
            if (!offPending || n < (uint64_t)(offAt + (int64_t)(FS * 0.5))) { return false; }
            offPending = false;
            RfResult keep = r;
            r = offRes;
            edgeOff();
            out = r;
            tag = offTag;
            bool same = offTag == curTag;
            r = same ? out : keep;
            if (!same) { applyFloor(); }
            return true;
        }
        const RfResult& result() const { return r; }

    protected:
        struct Floor { double ch = 0.0, acp[4] = { 0, 0, 0, 0 }; };
        static double db(double p) { return p > 0.0 ? 10.0 * std::log10(p) : -300.0; }
        void tune(std::vector<cf>& h, double hz) {
            h.resize(NT);
            for (int k = 0; k < NT; k++) {
                double w = 2.0 * M_PI * hz / FS * (double)k;
                h[k] = cf((float)(g[k] * std::cos(w)), (float)(g[k] * std::sin(w)));
            }
        }
        const std::vector<cf>& carr0() {
            if (c0.empty()) { tune(c0, 0.0); }
            return c0;
        }
        bool avail(int64_t from, int64_t to) const {
            return from - HALF >= 0 && from - HALF >= (int64_t)n - RING && to + HALF <= (int64_t)n && to > from;
        }
        // filter output centred at input index m (taps in time order)
        cf filt(const std::vector<cf>& h, int64_t m) const {
            cf acc(0, 0);
            const int64_t s = m - HALF;
            for (int k = 0; k < NT; k++) { acc += ring[(uint64_t)(s + NT - 1 - k) & (RING - 1)] * h[k]; }
            return acc;
        }
        void applyFloor() {
            if (floorN == 0 || sumN == 0) { r.floorValid = false; return; }
            double ref = refSum / sumN;
            r.floorValid = true;
            for (int c = 0; c < 4; c++) { r.floorDbc[c] = db(fl.acp[c]) - db(ref); }
            r.transFloorDbc = db(0.5 * (fl.acp[1] + fl.acp[2])) - db(ref);
        }
        // power of the transmitter filter averaged over 0.5 ms (envelope for the -30 dB point)
        double env(int64_t m) const {
            double s = 0.0;
            for (int k = -2; k <= 2; k++) { s += std::norm(filt(carr, m + k * 18)); }
            return s / 5.0;
        }
        // peak envelope through the filters at +-12.5 kHz over [from, to)
        void peaks(int64_t from, int64_t to, double ref, double* out) {
            double pk[2] = { 0.0, 0.0 };
            for (int64_t m = from; m < to; m += EDGE_STRIDE) {
                pk[0] = (std::max)(pk[0], (double)std::norm(filt(off[1], m)));
                pk[1] = (std::max)(pk[1], (double)std::norm(filt(off[2], m)));
            }
            out[0] = db(pk[0]) - db(ref);
            out[1] = db(pk[1]) - db(ref);
        }
        // switching on: the last time before the preamble with the power below the 0 dB
        // response - 30 dB (7.9.4.1), then 10 ms before to 40 ms after it
        void edgeOn() {
            if (sumN == 0) { return; }
            const double ref = refSum / sumN, thr = ref * 1e-3;
            const int64_t step = 72;   // 0.5 ms
            int64_t m = onAt, lim = onAt - (int64_t)(FS * 0.5);
            int64_t edge = -1;
            for (; m > lim; m -= step) {
                if (!avail(m - 40, m + 40)) { break; }
                if (env(m) < thr) { edge = m; break; }
            }
            if (edge < 0) { return; }
            int64_t a = edge - (int64_t)(FS * 0.010), b = edge + (int64_t)(FS * 0.040);
            if (!avail(a, b)) { return; }
            peaks(a, b, ref, r.onDbc);
            r.onValid = true;
        }
        // switching off: the first time after the last symbol with the power below
        // -30 dB, then 40 ms before to 10 ms after it
        void edgeOff() {
            if (r.frames == 0) { return; }
            const double ref = std::pow(10.0, r.refDbfs / 10.0), thr = ref * 1e-3;
            const int64_t step = 72;
            int64_t m = offAt, lim = offAt + (int64_t)(FS * 0.45);
            int64_t edge = -1;
            for (; m < lim; m += step) {
                if (!avail(m - 40, m + 40)) { break; }
                if (env(m) < thr) { edge = m; break; }
            }
            if (edge < 0) { return; }
            int64_t a = edge - (int64_t)(FS * 0.040), b = edge + (int64_t)(FS * 0.010);
            if (!avail(a, b)) { return; }
            peaks(a, b, ref, r.offDbc);
            r.offValid = true;
        }

        std::vector<float> g;
        std::vector<cf> off[4], carr, c0;
        std::vector<cf> ring;
        uint64_t n = 0;
        RfResult r, offRes;
        double refSum = 0.0, acpSum[4] = { 0, 0, 0, 0 };
        int sumN = 0;
        double modPeak = 0.0;
        double carrHz = 0.0;
        uint64_t curTag = 0, offTag = 0;
        bool onPending = false, offPending = false;
        int64_t onAt = 0, offAt = 0;
        Floor floors[8], fl;
        int floorN = 0;
    };
}
