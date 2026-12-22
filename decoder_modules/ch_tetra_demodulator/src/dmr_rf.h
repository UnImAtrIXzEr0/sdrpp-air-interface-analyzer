#pragma once
// DMR transmitters in time slots: power, frequency and spectrum over the burst.
//  - power against time (TS 102 361-1 V2.7.1 10.2.3.1.1, figure 10.3): 0 dBp = mean power
//    over the 27.5 ms of the symbols; there -3 .. +1 dBp, in the 1.5 ms before and after
//    at most +4 dBp, outside at most -57 dBm (needs the transmitter power)
//  - frequency over the burst (10.2.3.4): at most +-100 Hz from its mean, without the
//    modulation: the known symbols are subtracted
//  - adjacent channel power and transient power as EN 300 113 V3.1.1 (fsk4_rf.h), during
//    the bursts and around switching
//  - switching (EN 300 113 7.9.4.1): tp and td (Pc - 30 dB to Pc - 6 dB) >= 0.10 ms, no change
//    of the sign of the slope in between, frequency within half a channel (6.25 kHz)
//    while the power is above Pc - 30 dB
// Mean over the bursts of a transmission (power curve, frequency), peak hold for the
// transients. A base station transmits continuously: only frequency and spectrum.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>
#include "dmr_phy.h"
#include "fsk4_dsp.h"
#include "fsk4_rf.h"

namespace dmr {
    constexpr double MASK_LO_DB = -3.0, MASK_HI_DB = 1.0, MASK_RAMP_DB = 4.0;   // dBp, figure 10.3
    constexpr double MASK_OUT_DBM = -57.0;
    constexpr double MASK_HALF_MS = 13.75, MASK_RAMP_MS = 1.5;
    constexpr double FREQ_COURSE_HZ = 100.0;                                    // 10.2.3.4
    constexpr double RAMP_MIN_MS = 0.10, RAMP_FREQ_HZ = 6250.0;                 // EN 300 113 7.9.4.1

    // values of one transmission; a side of the burst counts only while the other slot is free
    struct BurstRf {
        // power against time: mean over the bursts, dB against 0 dBp, every STEP ms
        static constexpr int PTS = 701;                 // -17.5 .. +17.5 ms from the slot centre
        static constexpr double STEP_MS = 0.05;
        bool powerValid = false;
        int bursts = 0;                                 // in the power curve
        int sides[2] = { 0, 0 };                        // bursts with a free slot before / after
        float curve[PTS] = {};
        double inMin = 0.0, inMax = 0.0;                // region B, first and last 0.15 ms left out
        double rampMax = -300.0;                        // 1.5 ms before / after
        double outMax = -300.0;                         // beyond: up to 17.5 ms from the centre
        double floorDb = 0.0;                           // receiver noise in the filter of the curve
        bool floorValid = false;
        // switching: 0 on, 1 off
        bool rampValid[2] = { false, false };
        double rampMs[2] = { 0, 0 };                    // shortest tp / td
        bool monotonic[2] = { true, true };
        double rampFreqHz[2] = { 0, 0 };                // largest offset from the carrier above Pc - 30 dB
        bool rampFreqValid = false;
        // frequency over the burst without modulation, against its mean (Hz)
        static constexpr int COURSE = BURST_SYMS;
        bool courseValid = false;
        int courseBursts = 0;
        float course[COURSE] = {};
        double courseMax = 0.0;                         // largest offset, with its sign
        double courseAtMs = 0.0;                        // from the slot centre
        fsk4::RfResult rf;
    };

    // ring of the input samples and the filters; one for all transmitters on the channel
    class RfBench : public fsk4::RfMeter {
    public:
        static constexpr int NP = 41;                   // power filter: 0.28 ms, about 18 kHz wide (narrower
                                                        // ones turn the modulation into ripple)
        static constexpr int NE = 15;                   // switching: 0.1 ms, about 25 kHz wide

        RfBench() {
            power = fsk4::lowpass(NP, 9000.0 / FS, 4.0);
            edge = fsk4::lowpass(NE, 9000.0 / FS, 3.0);
        }
        // accumulators of one transmitter
        struct Acc {
            BurstRf r;
            double ref = 0.0, acp[4] = { 0, 0, 0, 0 }, modPk = 0.0;
            int nAcp = 0;
            std::vector<double> cur;                    // power curve, linear against 0 dBp
            std::vector<int> curN;
            double refP = 0.0;                          // 0 dBp, linear (dBFS)
            int nP = 0;
            double edgePk[2][2] = { { 0, 0 }, { 0, 0 } };   // [on, off][-12.5, +12.5 kHz]
            int edgeN[2] = { 0, 0 };
            double course[BURST_SYMS] = {};
            int nCourse = 0;
        };

        // receiver noise, nothing on the channel
        void noise() {
            idle();
            if (count() < (uint64_t)(FS * 0.06)) { return; }
            const int64_t to = (int64_t)count() - 200, from = to - (int64_t)(FS * 0.05);
            double s = 0.0;
            int k = 0;
            for (int64_t m = from; m < to; m += 16, k++) { s += std::norm(at(power, m, 0.0)); }
            s /= k;
            // the quietest of the last ones: a signal is no noise
            nz[nzN++ % 8] = s;
            nzMin = *std::min_element(nz, nz + (std::min)(nzN, 8));
        }
        void resetAll() { reset(); nzN = 0; }

        // a burst whose symbols are known. at0: input index of the centre of symbol 0 (and
        // 30 per symbol, fractions rounded), carrier in Hz against the tuned frequency;
        // slotted: a transmitter that switches off between its bursts
        void add(Acc& a, double at0, double carrierHz, bool slotted) {
            const int64_t s0 = (int64_t)std::llround(at0), s1 = s0 + 131 * SPS;
            if (!avail(s0 - EDGE_WIN - 200, s1 + EDGE_WIN + 200)) { return; }
            if (carr.empty() || std::fabs(carrierHz - carrHz) > 25.0) { carrHz = carrierHz; tune(carr, carrHz); }
            spectrum(a, s0, s1);
            if (slotted) { powerCurve(a, s0, s1, carrierHz); }
            finish(a);
        }
        // frequency error of every symbol against the known one (Hz)
        static void addCourse(Acc& a, const double* e) {
            double mean = 0.0;
            for (int q = C0; q < C1; q++) { mean += e[q]; }
            mean /= C1 - C0;
            for (int q = 0; q < BURST_SYMS; q++) { a.course[q] += e[q] - mean; }
            a.nCourse++;
            // 8 symbols (1.7 ms) mean: single symbols still carry the modulation error
            BurstRf& r = a.r;
            r.courseBursts = a.nCourse;
            r.courseMax = 0.0;
            for (int q = 0; q < BURST_SYMS; q++) {
                double s = 0.0;
                int n = 0;
                for (int k = (std::max)(C0, q - 4); k < (std::min)(C1, q + 4); k++, n++) { s += a.course[k]; }
                r.course[q] = n ? (float)(s / n / a.nCourse) : 0.0f;
                if (q >= C0 + 3 && q <= C1 - 4 && std::fabs(r.course[q]) > std::fabs(r.courseMax)) {
                    r.courseMax = r.course[q];
                    r.courseAtMs = (q - 65.5) / 4.8;
                }
            }
            r.courseValid = a.nCourse >= 8;
        }

    private:
        static constexpr int SPS = 30;                                  // 144 kS/s
        static constexpr int C0 = 2, C1 = BURST_SYMS - 2;               // symbols of the frequency course
        static constexpr int EDGE_WIN = 720;                            // 5 ms around switching
        static constexpr double CENTRE = 65.5 * SPS;

        std::complex<float> at(const std::vector<float>& h, int64_t m, double hz) const {
            const int N = (int)h.size(), H = N / 2;
            std::complex<double> s(0, 0);
            const double w = -2.0 * M_PI * hz / FS;
            for (int k = 0; k < N; k++) {
                const cf v = ring[(uint64_t)(m - H + k) & (RING - 1)];
                s += std::complex<double>(v) * std::polar((double)h[k], w * (k - H));
            }
            return std::complex<float>(s);
        }
        void spectrum(Acc& a, int64_t s0, int64_t s1) {
            // the filter reaches 1 ms to both sides: from symbol 5 to symbol 126
            double sr = 0.0, sc[4] = { 0, 0, 0, 0 };
            int k = 0;
            for (int64_t m = s0 + 5 * SPS; m < s1 - 5 * SPS; m += STEADY_STRIDE, k++) {
                sr += std::norm(filt(carr, m));
                for (int c = 0; c < 4; c++) { sc[c] += std::norm(filt(off[c], m)); }
            }
            a.ref += sr / k;
            for (int c = 0; c < 4; c++) { a.acp[c] += sc[c] / k; }
            if (a.nAcp < 5) {
                for (int64_t m = s0 + 5 * SPS; m < s1 - 5 * SPS; m += EDGE_STRIDE * 2) {
                    a.modPk = (std::max)(a.modPk, (double)(std::max)(std::norm(filt(off[1], m)), std::norm(filt(off[2], m))));
                }
            }
            a.nAcp++;
        }
        void powerCurve(Acc& a, int64_t s0, int64_t s1, double hz) {
            BurstRf& r = a.r;
            if (a.cur.empty()) { a.cur.assign(BurstRf::PTS, 0.0); a.curN.assign(BurstRf::PTS, 0); }
            const double c = s0 + CENTRE;
            std::vector<double> p(BurstRf::PTS);
            for (int i = 0; i < BurstRf::PTS; i++) {
                const double t = (i - BurstRf::PTS / 2) * BurstRf::STEP_MS;
                p[i] = std::norm(at(power, (int64_t)std::llround(c + t * FS / 1000.0), hz));
            }
            auto idx = [](double ms) { return BurstRf::PTS / 2 + (int)std::lround(ms / BurstRf::STEP_MS); };
            double ref = 0.0;
            int n = 0;
            for (int i = idx(-MASK_HALF_MS + 0.15); i <= idx(MASK_HALF_MS - 0.15); i++, n++) { ref += p[i]; }
            ref /= n;
            if (!(ref > 0.0)) { return; }
            // the other slot in use: its burst follows the 1.5 ms ramp at once
            const bool freeSide[2] = { p[idx(-17.0)] < 0.03 * ref && p[idx(-16.0)] < 0.03 * ref, p[idx(17.0)] < 0.03 * ref && p[idx(16.0)] < 0.03 * ref };
            for (int i = 0; i < BurstRf::PTS; i++) {
                const int side = i < BurstRf::PTS / 2 ? 0 : 1;
                if (std::abs(i - BurstRf::PTS / 2) * BurstRf::STEP_MS > MASK_HALF_MS && !freeSide[side]) { continue; }
                a.cur[i] += p[i] / ref;
                a.curN[i]++;
            }
            a.refP += ref;
            a.nP++;
            for (int s = 0; s < 2; s++) {
                if (!freeSide[s]) { continue; }
                r.sides[s]++;
                edges(a, s, s ? s1 : s0, ref, hz);
            }
        }
        // switching on (s = 0) at the first symbol, off (s = 1) at the last one
        void edges(Acc& a, int s, int64_t sym, double ref, double hz) {
            BurstRf& r = a.r;
            for (int64_t m = sym - EDGE_WIN; m < sym + EDGE_WIN; m += EDGE_STRIDE * 2) {
                a.edgePk[s][0] = (std::max)(a.edgePk[s][0], (double)std::norm(filt(off[1], m)));
                a.edgePk[s][1] = (std::max)(a.edgePk[s][1], (double)std::norm(filt(off[2], m)));
            }
            a.edgeN[s]++;
            // from inside the burst outwards until the power is below Pc - 30 dB
            const int dir = s ? 1 : -1;
            const double p6 = ref * 0.2512, p30 = ref * 1e-3;
            int64_t m = sym - dir * 5 * SPS;
            double t6 = -1.0, t30 = -1.0, prev = std::norm(at(edge, m, hz)), low = prev;
            bool mono = true;
            double fmax = 0.0;
            cf pz = at(edge, m, hz);
            for (int k = 1; k < 600; k++) {
                const cf z = at(edge, m + dir * k, hz);
                const double p = std::norm(z);
                const double f = std::fabs(std::arg(z * std::conj(pz))) * FS / (2.0 * M_PI);
                pz = z;
                if (p > p30 && k > 2 * SPS) { fmax = (std::max)(fmax, f); }
                if (t6 < 0.0 && p < p6 && prev >= p6) { t6 = k - (p6 - p) / (std::max)(1e-30, prev - p); low = p; }
                else if (t6 >= 0.0) {
                    if (p > low * 1.12) { mono = false; }   // rises again by more than 0.5 dB
                    low = (std::min)(low, p);
                }
                if (t6 >= 0.0 && p < p30) { t30 = k - (p30 - p) / (std::max)(1e-30, prev - p); break; }
                prev = p;
            }
            if (t6 < 0.0 || t30 < 0.0) { return; }
            const double ms = (t30 - t6) * 1000.0 / FS;
            if (!r.rampValid[s] || ms < r.rampMs[s]) { r.rampMs[s] = ms; }
            r.rampValid[s] = true;
            r.monotonic[s] = r.monotonic[s] && mono;
            r.rampFreqHz[s] = (std::max)(r.rampFreqHz[s], fmax);
        }
        static double dB(double p) { return p > 0.0 ? 10.0 * std::log10(p) : -300.0; }
        void finish(Acc& a) {
            BurstRf& r = a.r;
            const double ref = a.ref / a.nAcp;
            r.rf.frames = a.nAcp;
            r.rf.refDbfs = dB(ref);
            for (int c = 0; c < 4; c++) { r.rf.acpDbc[c] = dB(a.acp[c] / a.nAcp) - r.rf.refDbfs; }
            r.rf.modPeakValid = true;
            r.rf.modPeakDbc = dB(a.modPk) - r.rf.refDbfs;
            r.rf.floorValid = floorN > 0;
            if (floorN > 0) {
                for (int c = 0; c < 4; c++) { r.rf.floorDbc[c] = dB(fl.acp[c]) - r.rf.refDbfs; }
                r.rf.transFloorDbc = dB(0.5 * (fl.acp[1] + fl.acp[2])) - r.rf.refDbfs;
            }
            r.rf.onValid = a.edgeN[0] > 0;
            r.rf.offValid = a.edgeN[1] > 0;
            for (int c = 0; c < 2; c++) {
                r.rf.onDbc[c] = dB(a.edgePk[0][c]) - r.rf.refDbfs;
                r.rf.offDbc[c] = dB(a.edgePk[1][c]) - r.rf.refDbfs;
            }
            if (a.nP == 0) { return; }
            r.powerValid = true;
            r.bursts = a.nP;
            r.inMin = 300.0;
            r.inMax = r.rampMax = r.outMax = -300.0;
            for (int i = 0; i < BurstRf::PTS; i++) {
                const double t = std::fabs((i - BurstRf::PTS / 2) * BurstRf::STEP_MS);
                r.curve[i] = a.curN[i] ? (float)(std::max)(-120.0, dB(a.cur[i] / a.curN[i])) : -999.0f;
                if (!a.curN[i]) { continue; }
                if (t <= MASK_HALF_MS - 0.149) { r.inMin = (std::min)(r.inMin, (double)r.curve[i]); r.inMax = (std::max)(r.inMax, (double)r.curve[i]); }
                else if (t > MASK_HALF_MS && t <= MASK_HALF_MS + MASK_RAMP_MS) { r.rampMax = (std::max)(r.rampMax, (double)r.curve[i]); }
                // the filter of the curve spreads the end of the ramp by 0.15 ms
                else if (t > MASK_HALF_MS + MASK_RAMP_MS + 0.15) { r.outMax = (std::max)(r.outMax, (double)r.curve[i]); }
            }
            r.floorValid = nzN > 0;
            r.floorDb = nzN > 0 ? dB(nzMin) - dB(a.refP / a.nP) : 0.0;
            // the frequency at Pc - 30 dB needs 15 dB to the noise (about 25 kHz wide) there
            r.rampFreqValid = r.floorValid && r.floorDb < -48.0;
        }

        std::vector<float> power, edge;
        double nz[8] = {}, nzMin = 0.0;
        int nzN = 0;
    };
}
