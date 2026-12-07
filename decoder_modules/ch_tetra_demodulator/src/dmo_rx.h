#pragma once
// Burst receiver for TETRA direct mode (DMO), ETSI EN 300 396-2 V1.4.1:
//   - DM devices transmit in bursts (one timeslot of a DM frame, 9.3), so the
//     receiver works burst by burst instead of with the continuous loops of
//     the downlink: power detection, then for every transmission the TETRA
//     filter, symbol timing (best of 8 sampling phases) and differential
//     decisions of the pi/4-DQPSK symbols (5.4, same mapping as TMO).
//   - burst types (9.4.3.2): DM synchronization burst (DSB, table 16):
//     preamble P3, synchronization training sequence y at BN 215..252;
//     DM normal burst (DNB, table 15): preamble P1 + normal training sequence 1
//     (TCH, SCH/F) or P2 + normal training sequence 2 (STCH), at BN 231..252.
//     The training sequences are the same as in TMO; only the preambles
//     (9.4.3.3.3, 9.4.3.3.4) tell a DM burst from a TMO burst, so a burst is
//     only accepted with its preamble at the right place.
//   - per burst: the 470 modulation bits BN 1..470, the carrier offset from
//     the phase rotation per symbol and the level.
// Input: 144 kS/s (8 samples per symbol), not filtered, centred on the DM
// carrier. No SDR++ dependencies: unit-testable (e2e/gen/test_dmo.cpp).

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>
#include "etsi_vem.h"

namespace dmo {
    static constexpr int SPS = 8;
    static constexpr double FS = 144000.0;
    static constexpr double SYMRATE = 18000.0;
    static constexpr int BURST_BITS = 470;   // BN 1..470 (tables 15 and 16)

    enum BurstType { BURST_DSB = 0, BURST_DNB1 = 1, BURST_DNB2 = 2 };

    // EN 300 396-2 V1.4.1, 9.4.3.3.3 and 9.4.3.3.4, equations (61) to (66)
    static const uint8_t PRE_P1[12] = { 0,0, 1,1, 0,0, 1,0, 0,0, 1,1 };
    static const uint8_t PRE_P2[12] = { 1,0, 0,1, 1,0, 1,0, 1,0, 0,1 };
    static const uint8_t PRE_P3[12] = { 0,0, 0,1, 0,1, 0,0, 0,1, 1,1 };
    static const uint8_t TRAIN_N[22] = { 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0 };
    static const uint8_t TRAIN_P[22] = { 0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0 };
    static const uint8_t TRAIN_Y[38] = { 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1 };

    struct Burst {
        BurstType type = BURST_DNB1;
        uint8_t bits[BURST_BITS];   // BN 1..470 -> bits[0..469]
        uint64_t sn1 = 0;            // input sample index of the symbol time of SN1
        double freqHz = 0.0;         // carrier offset (positive: carrier above the tuned frequency)
        double levelDb = 0.0;        // mean power over the burst, dB relative to full scale 1.0
        double snrDb = NAN;          // symbol power vs. the noise after the TETRA filter (noise in the gaps), NAN = not known
        double peakDbfs = -200.0;    // largest I or Q value of the input over the burst, dB relative to full scale 1.0
        int trainErr = 0;            // bit errors in the training sequence
        int preErr = 0;              // bit errors in the preamble
        // for the measurement (dmo_vem.h): the TETRA-filtered samples around the
        // burst (8 per symbol) and the position of the symbol time of SN1 in them
        std::vector<std::complex<float>> y;
        double t1 = 0.0;
    };

    class BurstReceiver {
    public:
        using Callback = std::function<void(const Burst&)>;
        void setCallback(Callback cb) { onBurst = cb; }

        void reset() {
            buf.clear();
            bufStart = total;
            blockAcc = 0.0;
            blockN = 0;
            floorP = -1.0;
            histPos = 0;
            histN = 0;
            on = false;
            pending = false;
            offBlocks = 0;
            lastEnd = 0;
        }

        // detection threshold above the noise floor (dB)
        void setThresholdDb(double db) { thr = std::pow(10.0, db / 10.0); }

        void process(const std::complex<float>* x, int n) {
            for (int i = 0; i < n; i++) {
                buf.push_back(x[i]);
                blockAcc += (double)std::norm(x[i]);
                if (++blockN < BLOCK) { total++; continue; }
                total++;
                double p = blockAcc / BLOCK;
                blockAcc = 0.0;
                blockN = 0;
                hist[histPos] = (float)p;
                histPos = (histPos + 1) % HIST;
                if (histN < HIST) { histN++; }
                block(p);
            }
            // keep only what a coming segment can still need
            uint64_t keep = (on || pending) ? (segStart > bufStart ? segStart : bufStart) : (total > (uint64_t)(2 * MARGIN) ? total - 2 * MARGIN : 0);
            if (keep > bufStart + (uint64_t)(2 * MARGIN)) {
                size_t drop = (size_t)(keep - bufStart);
                if (drop > buf.size()) { drop = buf.size(); }
                buf.erase(buf.begin(), buf.begin() + drop);
                bufStart += drop;
            }
        }

        uint64_t samples() const { return total; }
        double noiseFloorDb() const { return floorP > 0 ? 10.0 * std::log10(floorP) : -200.0; }

    private:
        static constexpr int BLOCK = 4 * SPS;          // power detection in blocks of 4 symbols
        static constexpr int MARGIN = 48 * SPS;        // samples kept before/after a transmission
        static constexpr int MAX_SEG = (int)(0.5 * FS); // longest piece processed at once
        static constexpr int OVERLAP = 300 * SPS;      // overlap of long pieces (more than one burst)
        static constexpr int Y_GUARD = 26;             // symbols kept before SN1 and after SNmax for the measurement (time mask: t1 + 1 + 5, t3 + 5)

        void block(double p) {
            if (floorP < 0) { floorP = p; }
            if (pending && total >= segEnd) {
                pending = false;
                segment(segStart, segEnd);
            }
            if (!on) {
                if (p < floorP) { floorP = p; }
                else { floorP *= 1.0002; }   // slow rise (about 4 dB/s) if the floor came up
                if (floorP < 1e-20) { floorP = 1e-20; }
                if (p > floorP * thr) {
                    on = true;
                    offBlocks = 0;
                    // a transmission right after the last one: one segment
                    if (!pending) { segStart = total > (uint64_t)(BLOCK + MARGIN) ? total - BLOCK - MARGIN : 0; }
                    pending = false;
                }
                return;
            }
            if (p > floorP * thr) { offBlocks = 0; }
            else if (++offBlocks >= 3) {
                // processed once the filter has the samples after the end
                on = false;
                pending = true;
                segEnd = total + MARGIN;
                return;
            }
            if (total - segStart > (uint64_t)MAX_SEG) {
                segment(segStart, total);
                segStart = total - OVERLAP;
            }
        }

        // processes the samples [a, b) (absolute indices, clipped to the buffer)
        void segment(uint64_t a, uint64_t b) {
            if (a < bufStart) { a = bufStart; }
            if (b > bufStart + buf.size()) { b = bufStart + buf.size(); }
            if (b <= a || b - a < (uint64_t)(240 * SPS)) { return; }
            std::vector<std::complex<float>> x(buf.begin() + (a - bufStart), buf.begin() + (b - bufStart));
            if (h.empty()) { h = etsi_vem::tetraFilter(); }
            std::vector<std::complex<float>> y = etsi_vem::filterCentred(x, h);
            const int half = (int)h.size() / 2;

            // sampling phase: largest 4th-power line of the symbol to symbol phase changes
            // (pi/4-DQPSK: all four changes become pi), which also gives the rotation per symbol
            int bestPh = 0;
            double bestM = -1.0;
            for (int ph = 0; ph < SPS; ph++) {
                std::complex<double> c(0.0, 0.0);
                double e = 0.0;
                for (int i = half + ph + SPS; i + half < (int)y.size(); i += SPS) {
                    std::complex<double> d = std::complex<double>(y[i]) * std::conj(std::complex<double>(y[i - SPS]));
                    double m = std::abs(d);
                    if (m <= 0.0) { continue; }
                    std::complex<double> u = d / m;
                    c += m * (u * u * u * u);
                    e += m;
                }
                double mm = e > 0 ? std::abs(c) / e : 0.0;
                if (mm > bestM) { bestM = mm; bestPh = ph; }
            }

            // symbols and differential bits at that phase
            std::vector<std::complex<double>> s;
            std::vector<uint64_t> sIdx;
            for (int i = half + bestPh; i + half < (int)y.size(); i += SPS) {
                s.push_back(std::complex<double>(y[i]));
                sIdx.push_back(a + (uint64_t)i);
            }
            if (s.size() < 240) { return; }
            const int nd = (int)s.size() - 1;
            std::vector<std::complex<double>> d(nd);
            for (int k = 0; k < nd; k++) { d[k] = s[k + 1] * std::conj(s[k]); }
            std::vector<uint8_t> bits(2 * nd);
            auto decide = [&](int k0, int k1, double rot) {
                for (int k = k0; k < k1; k++) {
                    double v = std::arg(d[k] * std::polar(1.0, -rot));
                    uint8_t* b = &bits[2 * k];
                    if (v >= 0 && v < etsi_vem::PI_D / 2) { b[0] = 0; b[1] = 0; }
                    else if (v >= etsi_vem::PI_D / 2) { b[0] = 0; b[1] = 1; }
                    else if (v < -etsi_vem::PI_D / 2) { b[0] = 1; b[1] = 1; }
                    else { b[0] = 1; b[1] = 0; }
                }
            };
            auto rotation = [&](int k0, int k1) {
                std::complex<double> c(0.0, 0.0);
                for (int k = k0; k < k1; k++) {
                    double m = std::abs(d[k]);
                    if (m <= 0.0) { continue; }
                    std::complex<double> u = d[k] / m;
                    c += m * (u * u * u * u);
                }
                // 4 x (pi/4 + rot) = pi + 4 rot
                return std::arg(-c) / 4.0;
            };
            decide(0, nd, rotation(0, nd));

            // bursts: training sequence with the preamble at its place
            const int nb = (int)bits.size();
            int next = 0;
            for (int o = 0; o + 38 <= nb; o++) {
                int type = -1, start = 0, te = 0, pe = 0;
                if (o >= 214 && o - 214 >= next && o - 214 + BURST_BITS <= nb) {
                    te = etsi_vem::hamming(&bits[o], TRAIN_Y, 38);
                    if (te <= 3) {
                        pe = etsi_vem::hamming(&bits[o - 214], PRE_P3, 12);
                        if (pe <= 2) { type = BURST_DSB; start = o - 214; }
                    }
                }
                if (type < 0 && o >= 230 && o - 230 >= next && o - 230 + BURST_BITS <= nb) {
                    int e1 = etsi_vem::hamming(&bits[o], TRAIN_N, 22);
                    int e2 = etsi_vem::hamming(&bits[o], TRAIN_P, 22);
                    if (e1 <= 2 && e1 <= e2) {
                        pe = etsi_vem::hamming(&bits[o - 230], PRE_P1, 12);
                        if (pe <= 2) { type = BURST_DNB1; start = o - 230; te = e1; }
                    }
                    else if (e2 <= 2) {
                        pe = etsi_vem::hamming(&bits[o - 230], PRE_P2, 12);
                        if (pe <= 2) { type = BURST_DNB2; start = o - 230; te = e2; }
                    }
                }
                if (type < 0) { continue; }
                // bit index 2k comes from d[k] = s[k+1] s*[k]: BN 1 is the symbol s[start/2 + 1]
                const int k0 = start / 2, k1 = k0 + BURST_BITS / 2;
                uint64_t sn1 = sIdx[k0 + 1];
                if (sn1 < lastEnd) { o = start + BURST_BITS - 1; continue; }   // already sent (overlap)
                double rot = rotation(k0, k1);
                decide(k0, k1, rot);
                Burst bu;
                bu.type = (BurstType)type;
                memcpy(bu.bits, &bits[start], BURST_BITS);
                bu.sn1 = sn1;
                bu.freqHz = rot * SYMRATE / (2.0 * etsi_vem::PI_D);
                double pw = 0.0;
                for (int k = k0 + 1; k <= k1; k++) { pw += std::norm(s[k]); }
                bu.levelDb = 10.0 * std::log10(pw / (k1 - k0) + 1e-30);
                {
                    // input (not filtered) from SN1 to SNmax: overload of the receiver shows up here
                    float pk = 0.0f;
                    const size_t i0 = (size_t)(sn1 - a), i1 = (std::min)(x.size(), i0 + (size_t)(BURST_BITS / 2) * SPS);
                    for (size_t i = i0; i < i1; i++) { pk = (std::max)(pk, (std::max)(std::fabs(x[i].real()), std::fabs(x[i].imag()))); }
                    bu.peakDbfs = 20.0 * std::log10((double)pk + 1e-12);
                }
                {
                    double e = 0.0;
                    for (float c : h) { e += (double)c * c; }
                    double pn = noisePower() * e;   // noise power per sample after the filter
                    bu.snrDb = pn > 0.0 ? 10.0 * std::log10(pw / (k1 - k0) / pn + 1e-30) : NAN;
                }
                bu.trainErr = te;
                bu.preErr = pe;
                {
                    const int64_t iSn1 = (int64_t)(sn1 - a);
                    const int64_t y0 = (std::max)((int64_t)0, iSn1 - (int64_t)Y_GUARD * SPS);
                    const int64_t y1 = (std::min)((int64_t)y.size(), iSn1 + (int64_t)(BURST_BITS / 2 + Y_GUARD) * SPS);
                    bu.y.assign(y.begin() + y0, y.begin() + y1);
                    bu.t1 = (double)(iSn1 - y0);
                }
                lastEnd = sn1 + (uint64_t)(BURST_BITS / 2) * SPS;
                next = start + BURST_BITS;
                o = next - 1;
                if (onBurst) { onBurst(bu); }
            }
        }

        Callback onBurst;
        std::vector<std::complex<float>> buf;
        std::vector<float> h;
        uint64_t bufStart = 0, total = 0, segStart = 0, segEnd = 0, lastEnd = 0;
        bool pending = false;
        double blockAcc = 0.0;
        int blockN = 0;
        double floorP = -1.0;
        // noise power per input sample: 10th percentile of the block powers of the
        // last 0.9 s (DM channels carry at most about half bursts), scaled to the mean
        // (block of 32 complex samples: chi-square with 64 degrees of freedom, the 10th
        // percentile is 0.774 of the mean); 0 = not known yet (too few blocks, digital silence)
        static constexpr int HIST = 4096;
        std::vector<float> hist = std::vector<float>(HIST, 0.0f);
        int histPos = 0, histN = 0;
        double noisePower() const {
            if (histN < HIST / 4) { return 0.0; }
            std::vector<float> v(hist.begin(), hist.begin() + histN);
            std::nth_element(v.begin(), v.begin() + histN / 10, v.end());
            double p10 = v[histN / 10];
            return p10 > 1e-18 ? p10 / 0.774 : 0.0;
        }
        double thr = std::pow(10.0, 0.8);
        bool on = false;
        int offBlocks = 0;
    };
}
