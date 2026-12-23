#pragma once
// Adjacent channel power due to modulation as in TS 100 394-1 V4.1.1 8.3:
// average power through the TETRA filter at +-25/50/75 kHz, sampled at twice
// the symbol rate, only during the useful part (symbol times SN0 .. SNmax,
// TS 100 392-2 V3.10.1 clause 9) of normal downlink bursts with normal training
// sequence 1, averaged over the last 200 bursts. 0 dB reference (8.1.1.2 b2):
// average power over the useful part, sampled at the symbol times.
// Input: 288 kS/s tap centred on the TETRA VFO; the carrier may sit 'carrierHz'
// off the tap centre (AFC residual); the adjacent channels sit at 'refHz' + offset
// (7.1.3.1: offsets from the nominal centre frequency of the allocated channel).

#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <vector>
#include "etsi_vem.h"

namespace etsi_acp {
    using cf = std::complex<float>;
    static constexpr double FS = 288000.0;
    static constexpr int DEC = 2;                          // 288 -> 144 kS/s for the slot grid
    static constexpr int SPS = etsi_vem::SPS * DEC;        // 16 samples per symbol
    static constexpr double OFF[6] = { -75000.0, -50000.0, -25000.0, 25000.0, 50000.0, 75000.0 };
    static constexpr int TARGET = 200;                     // 8.3: 200 burst measurements

    struct Stats {
        int n = 0;                     // bursts in the average (last TARGET)
        double acpDbc[6] = { 0, 0, 0, 0, 0, 0 };
        uint64_t otherBursts = 0;      // slots that are not NDB with training sequence 1
        bool gridValid = false;
    };

    class Engine {
    public:
        Engine() : h(etsi_vem::tetraFilter(etsi_vem::FILTER_SYM, SPS)) {}
        void reset() { hist.clear(); st = Stats(); doneValid = false; }
        const Stats& stats() const { return st; }
        // samples needed around the useful part
        size_t margin() const { return h.size() + 4 * (size_t)SPS; }

        // x: 288 kS/s, x[0] at absolute sample index 'base' (any even number)
        void process(const std::vector<cf>& x, uint64_t base, double carrierHz, double refHz) {
            const int n = (int)h.size(), half = n / 2;
            const int W = (int)x.size();
            const int W2 = W / DEC;
            const int M2 = (int)(margin() / DEC) + etsi_vem::SPS;
            if (W2 < 3 * etsi_vem::SLOT + 2 * M2) { return; }
            const double wc = 2.0 * etsi_vem::PI_D * carrierHz / FS;
            // complex taps: TETRA filter after shifting 'f' to 0 Hz
            std::vector<cf> gc = taps(wc);
            std::vector<std::vector<cf>> go(6);
            for (int i = 0; i < 6; i++) { go[i] = taps(2.0 * etsi_vem::PI_D * (refHz + OFF[i]) / FS); }
            // channel at 144 kS/s (every second output of the 288 kS/s TETRA filter), carrier at 0 Hz
            std::vector<cf> y(W2, cf(0.0f, 0.0f));
            for (int m = 0; m < W2; m++) {
                int i = m * DEC;
                if (i - half < 0 || i - half + n > W) { continue; }
                cf v = dot(gc, x, i - half);
                double ph = -wc * (double)(i - half);
                y[m] = v * cf((float)std::cos(ph), (float)std::sin(ph));
            }
            etsi_vem::Grid g = etsi_vem::findSlotGrid(y, (size_t)M2, (size_t)(W2 - M2));
            st.gridValid = g.valid;
            if (!g.valid) { return; }
            const uint64_t base2 = base / DEC;
            const double SLOT = etsi_vem::SLOT;
            double gridT0 = std::fmod((double)base2 + g.t0, SLOT);
            double rel = std::fmod(gridT0 - (double)(base2 % (uint64_t)SLOT) + 2.0 * SLOT, SLOT);
            for (double t = rel; t + SLOT + M2 < (double)W2; t += SLOT) {
                if (t < (double)M2) { continue; }
                uint64_t abs = base2 + (uint64_t)t;
                if (doneValid && abs <= doneAbs + (uint64_t)SLOT / 2) { continue; }
                doneAbs = abs;
                doneValid = true;
                // coarse timing and burst type from the training sequence (no CRC needed)
                double best = INFINITY, bt = t;
                for (int dt = -4; dt <= 4; dt++) {
                    double e = etsi_vem::ddError(y, t + dt);
                    if (e < best) { best = e; bt = t + dt; }
                }
                uint8_t bits[etsi_vem::NBITS];
                etsi_vem::demodBits(y, bt, g.mirror, bits);
                int dN = etsi_vem::hamming(bits + 244, etsi_vem::N_BITS, 22);
                int dP = etsi_vem::hamming(bits + 244, etsi_vem::P_BITS, 22);
                int dY = etsi_vem::hamming(bits + 214, etsi_vem::Y_BITS, 38);
                if (dN > 3 || dN >= dP || dN >= dY) { st.otherBursts++; continue; }
                // useful part: symbol times SN0 .. SN255 (symbol k of the burst = SN(k+1) at bt + k*8)
                const double sn0 = DEC * (bt - etsi_vem::SPS);
                double ref = 0.0;
                int nr = 0;
                for (int k = 0; k <= etsi_vem::NSYM; k++) {
                    int p = (int)std::lround(sn0 + (double)k * SPS);
                    if (p - half < 0 || p - half + n > W) { continue; }
                    ref += std::norm(dot(gc, x, p - half));
                    nr++;
                }
                if (nr < etsi_vem::NSYM || !(ref > 0.0)) { continue; }
                ref /= nr;
                One o;
                o.ref = ref;
                for (int i = 0; i < 6; i++) {
                    double s = 0.0;
                    int ns = 0;
                    const int p0 = (int)std::lround(sn0), p1 = (int)std::lround(sn0 + (double)etsi_vem::NSYM * SPS);
                    for (int p = p0; p <= p1; p += SPS / 2) {   // twice the symbol rate
                        if (p - half < 0 || p - half + n > W) { continue; }
                        s += std::norm(dot(go[i], x, p - half));
                        ns++;
                    }
                    o.off[i] = ns ? s / ns : 0.0;
                }
                hist.push_back(o);
                if ((int)hist.size() > TARGET) { hist.pop_front(); }
            }
            summarise();
        }

    private:
        struct One { double ref = 0.0; double off[6] = { 0, 0, 0, 0, 0, 0 }; };
        std::vector<cf> taps(double w) const {
            std::vector<cf> g(h.size());
            for (size_t k = 0; k < h.size(); k++) { g[k] = h[k] * cf((float)std::cos(-w * (double)k), (float)std::sin(-w * (double)k)); }
            return g;
        }
        static cf dot(const std::vector<cf>& g, const std::vector<cf>& x, int start) {
            float re = 0.0f, im = 0.0f;
            const cf* p = &x[(size_t)start];
            for (size_t k = 0; k < g.size(); k++) {
                re += g[k].real() * p[k].real() - g[k].imag() * p[k].imag();
                im += g[k].real() * p[k].imag() + g[k].imag() * p[k].real();
            }
            return cf(re, im);
        }
        void summarise() {
            st.n = (int)hist.size();
            if (hist.empty()) { return; }
            // 8.3: adjacent power averaged over the bursts, referred to the output
            // power averaged over the same bursts (8.1)
            double r = 0.0, s[6] = { 0, 0, 0, 0, 0, 0 };
            for (auto& o : hist) {
                r += o.ref;
                for (int i = 0; i < 6; i++) { s[i] += o.off[i]; }
            }
            for (int i = 0; i < 6; i++) { st.acpDbc[i] = 10.0 * std::log10((std::max)(s[i], 1e-30) / r); }
        }

        std::vector<float> h;
        std::deque<One> hist;
        Stats st;
        uint64_t doneAbs = 0;
        bool doneValid = false;
    };
}
