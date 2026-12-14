#pragma once
// M17 transmitter measurements (M17 Protocol Specification 2.2.0, 1.3 and 1.5) on
// decoded frames: the ideal symbols are rebuilt from the decoded contents (sync
// burst + re-encoded payload), so every symbol of a frame is known. Measured at the
// symbol centres after the receive RRC filter, where the deviations of Table 1.1
// are defined (1.3):
//  - mean frequency of each of the 4 symbol levels against the carrier -> outer and
//    inner deviation (nominal 2400 / 800 Hz, tolerance +-5 %, 1.5)
//  - carrier: mean frequency of the frames (tolerance +-1 kHz, 1.5)
//  - symbol rate: frame timing over the transmission (tolerance +-100 ppm, 1.5)
//  - FSK error: rms deviation of the symbol centres from the fitted ideal levels,
//    in % of the outer deviation (no limit in the specification)
// plus the eye diagram (traces of the RRC output +-1 symbol around every symbol
// centre) and the histogram of the symbol centre frequencies.
// Calibration tone (1.3): repeating +3 +3 -3 -3 (or +1 +1 -1 -1) gives a 1.2 kHz tone
// of 3394 Hz (1131 Hz) peak deviation +-5 %, measured with a frequency demodulator
// (ToneMeter, from the ToneBlock results of m17_rx.h).
// Frequencies and the symbol rate are measured against the clock of the SDR.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "m17_phy.h"
#include "m17_rx.h"

namespace m17 {
    constexpr double DEV_OUTER_HZ = 2400.0, DEV_INNER_HZ = 800.0;   // Table 1.1
    constexpr double DEV_TOL = 0.05;                               // 1.5
    constexpr double CARRIER_TOL_HZ = 1000.0;                      // 1.5
    constexpr double RATE_TOL_PPM = 100.0;                         // 1.5
    constexpr double TONE_OUTER_HZ = 2400.0 * 1.41421356237, TONE_INNER_HZ = 800.0 * 1.41421356237;   // 1.3
    constexpr int RATE_MIN_FRAMES = 25;                            // 1 s of frames for a symbol rate

    // results of a transmission (kept with it in the log)
    struct MeasResult {
        long nSym = 0;                // symbols measured
        int nFrames = 0;              // frames measured
        double level[4] = {};         // mean frequency of the levels -3, -1, +1, +3 against the carrier (Hz)
        double levelSd[4] = {};       // their standard deviation (Hz)
        double devOuter = 0.0, devInner = 0.0;   // half the distance of the outer / inner levels (Hz)
        double carrierHz = 0.0;       // mean frequency against the tuned frequency (Hz)
        double carrierMin = 0.0, carrierMax = 0.0;   // of the frames
        double carrierSdHz = 0.0;     // standard deviation of the frame carriers (wander of the modulator)
        double fskErrPct = 0.0;       // rms, in % of the outer deviation
        bool rateValid = false;
        double ratePpm = 0.0;         // symbol rate against 4800 symbols/s
        double rateSdPpm = 0.0;       // standard error of the estimate
        double rateSpanS = 0.0;       // time over which it was measured
        bool valid() const { return nFrames > 0; }
    };

    // eye diagram and histogram of the current transmission (shown by the GUI)
    struct EyeData {
        static constexpr int TRACES = 2 * FRAME_SYMS;   // the last two frames
        static constexpr int PTS = 2 * RX_SPS + 1;      // -1 .. +1 symbol
        static constexpr int BINS = 160;                 // -4000 .. +4000 Hz, 50 Hz each
        static constexpr float HMIN = -4000.0f, HBIN = 50.0f;
        float tr[TRACES][PTS] = {};
        int nTr = 0, head = 0;        // valid traces, next write position
        uint32_t hist[BINS] = {};
        uint64_t serial = 0;          // frames added (for the GUI: new data)
        void clear() { nTr = head = 0; memset(hist, 0, sizeof(hist)); serial++; }
    };

    class Meter {
    public:
        void reset() {
            r = MeasResult();
            for (int i = 0; i < 4; i++) { ls[i] = lss[i] = 0.0; ln[i] = 0; }
            errSq = 0.0;
            carrSum = carrSq = 0.0;
            tn = 0;
            tx0 = txMax = 0.0; tsx = tsy = tsxx = tsxy = tsyy = 0.0;
            eye.clear();
        }
        const MeasResult& result() const { return r; }
        const EyeData& eyeData() const { return eye; }

        // one decoded frame; ideal: the 192 symbols of the frame (sync burst + payload)
        void addFrame(const RxFrame& f, const int* ideal) {
            // frame timing: the sync position k is an integer sample; refined over all 192
            // known symbols by the correlation with the ideal symbols at -1, 0, +1 sample
            double c[3] = { 0, 0, 0 };
            double sy = 0, ss = 0, sss = 0, ssy = 0;
            for (int q = 0; q < FRAME_SYMS; q++) {
                int m = (q + 1) * RX_SPS;
                double v = f.wave[m];
                sy += v; ss += ideal[q]; sss += ideal[q] * ideal[q]; ssy += ideal[q] * v;
            }
            const double N = FRAME_SYMS;
            double vs = sss - ss * ss / N;
            if (vs <= 0) { return; }
            double a = (ssy - ss * sy / N) / vs;     // Hz per symbol unit
            double d = (sy - a * ss) / N;            // carrier of this frame
            if (!(a > 100.0)) { return; }
            for (int q = 0; q < FRAME_SYMS; q++) {
                int m = (q + 1) * RX_SPS;
                for (int k = -1; k <= 1; k++) { c[k + 1] += ideal[q] * (f.wave[m + k] - d); }
            }
            double den = c[0] - 2.0 * c[1] + c[2];
            double frac = den < 0.0 ? std::clamp(0.5 * (c[0] - c[2]) / den, -0.5, 0.5) : 0.0;
            double pos = (double)f.sample + frac;
            // symbol centres at the refined timing (the sync position is only to +-0.5
            // sample = 1/20 symbol), and the fit again with them
            double v[FRAME_SYMS];
            sy = ssy = 0.0;
            for (int q = 0; q < FRAME_SYMS; q++) {
                v[q] = interp(f.wave, (q + 1) * RX_SPS + frac);
                sy += v[q]; ssy += ideal[q] * v[q];
            }
            a = (ssy - ss * sy / N) / vs;
            d = (sy - a * ss) / N;
            if (!(a > 100.0)) { return; }

            // levels against the carrier of the frame (the carrier may drift over a transmission)
            for (int q = 0; q < FRAME_SYMS; q++) {
                double vc = v[q] - d;
                int li = levelIndex(ideal[q]);
                ls[li] += vc; lss[li] += vc * vc; ln[li]++;
                double e = vc - a * ideal[q];
                errSq += e * e;
                // histogram of the symbol centres
                int b = (int)std::floor((vc - EyeData::HMIN) / EyeData::HBIN);
                if (b >= 0 && b < EyeData::BINS) { eye.hist[b]++; }
            }
            // eye: traces around every symbol centre (the first and last symbol of the frame
            // have only one neighbour inside the frame, the wave reaches one symbol beyond)
            for (int q = 0; q < FRAME_SYMS; q++) {
                int m0 = q * RX_SPS;
                for (int p = 0; p < EyeData::PTS; p++) {
                    double x = m0 + p + frac;
                    eye.tr[eye.head][p] = (float)((x >= 1.0 && x <= WAVE_LEN - 3) ? interp(f.wave, x) - d : f.wave[m0 + p] - d);
                }
                eye.head = (eye.head + 1) % EyeData::TRACES;
                eye.nTr = (std::min)(eye.nTr + 1, EyeData::TRACES);
            }
            eye.serial++;

            carrSum += d;
            carrSq += d * d;
            if (r.nFrames == 0) { r.carrierMin = r.carrierMax = d; }
            r.carrierMin = (std::min)(r.carrierMin, d);
            r.carrierMax = (std::max)(r.carrierMax, d);
            r.nFrames++;
            r.nSym += FRAME_SYMS;

            // symbol rate: frame position against the frame number counted from the first
            // frame (frames not received leave gaps); slope = samples per frame
            if (tn == 0) { tx0 = pos; }
            double x = std::round((pos - tx0) / (double)(FRAME_SYMS * RX_SPS));
            double yv = pos - tx0;
            tsx += x; tsy += yv; tsxx += x * x; tsxy += x * yv; tsyy += yv * yv;
            tn++;
            txMax = (std::max)(txMax, x);
            update();
        }

    private:
        // cubic (4 point Lagrange) interpolation of the wave at x (1 <= x <= WAVE_LEN - 3)
        static double interp(const float* w, double x) {
            int i = (int)std::floor(x);
            double t = x - i;
            double y0 = w[i - 1], y1 = w[i], y2 = w[i + 1], y3 = w[i + 2];
            return y1 + t * (0.5 * (y2 - y0) + t * (y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3 + t * (1.5 * (y1 - y2) + 0.5 * (y3 - y0))));
        }
        static int levelIndex(int s) { return s <= -3 ? 0 : s < 0 ? 1 : s < 3 ? 2 : 3; }
        void update() {
            for (int i = 0; i < 4; i++) {
                if (ln[i] > 0) {
                    r.level[i] = ls[i] / ln[i];
                    r.levelSd[i] = std::sqrt((std::max)(0.0, lss[i] / ln[i] - r.level[i] * r.level[i]));
                }
            }
            r.devOuter = (ln[0] > 0 && ln[3] > 0) ? 0.5 * (r.level[3] - r.level[0]) : 0.0;
            r.devInner = (ln[1] > 0 && ln[2] > 0) ? 0.5 * (r.level[2] - r.level[1]) : 0.0;
            r.carrierHz = carrSum / r.nFrames;
            r.carrierSdHz = std::sqrt((std::max)(0.0, carrSq / r.nFrames - r.carrierHz * r.carrierHz));
            double rms = std::sqrt(errSq / (double)r.nSym);
            r.fskErrPct = r.devOuter > 0 ? 100.0 * rms / r.devOuter : 0.0;
            if (tn >= RATE_MIN_FRAMES) {
                double n = (double)tn;
                double sxx = tsxx - tsx * tsx / n, sxy = tsxy - tsx * tsy / n, syy = tsyy - tsy * tsy / n;
                if (sxx > 0) {
                    double b = sxy / sxx;                                  // samples per frame
                    double res = (std::max)(0.0, (syy - b * sxy) / (n - 2.0));
                    double sb = std::sqrt(res / sxx);
                    const double nom = (double)(FRAME_SYMS * RX_SPS);
                    r.ratePpm = (nom / b - 1.0) * 1e6;
                    r.rateSdPpm = sb / b * 1e6;
                    r.rateSpanS = txMax * nom / Receiver::FS;
                    r.rateValid = true;
                }
            }
        }

        MeasResult r;
        double ls[4] = {}, lss[4] = {};
        long ln[4] = {};
        double errSq = 0.0, carrSum = 0.0, carrSq = 0.0;
        long tn = 0;
        double tx0 = 0.0, txMax = 0.0, tsx = 0.0, tsy = 0.0, tsxx = 0.0, tsxy = 0.0, tsyy = 0.0;
        EyeData eye;
    };

    // calibration tone (1.3) from consecutive ToneBlocks: amplitude, carrier and the
    // tone frequency (1.2 kHz = symbol rate / 4) from the phase over the blocks
    struct ToneResult {
        bool valid = false;
        bool outer = true;            // +3 +3 -3 -3 (else +1 +1 -1 -1)
        int blocks = 0;
        double ampHz = 0.0;           // peak deviation
        double devErrPct = 0.0;       // against 3394 / 1131 Hz
        double carrierHz = 0.0;
        bool rateValid = false;
        double ratePpm = 0.0;         // tone frequency against 1200 Hz = symbol rate against 4800
        double seconds = 0.0;
    };
    class ToneMeter {
    public:
        static constexpr float MIN_RATIO = 0.9f, MIN_AMP = 400.0f;
        void reset() { t = ToneResult(); run = 0; }
        const ToneResult& result() const { return t; }
        // returns true if the block belongs to a calibration tone
        bool add(const ToneBlock& b) {
            if (b.ratio < MIN_RATIO || b.amp < MIN_AMP) { run = 0; return false; }
            bool outer = b.amp > 0.5 * (TONE_OUTER_HZ + TONE_INNER_HZ);
            // a new tone (other pattern, or blocks not consecutive): start again
            if (run == 0 || outer != t.outer || b.sample != lastSample + Receiver::TONE_BLOCK) {
                t = ToneResult();
                t.outer = outer;
                run = 0;
                ampSum = dcSum = 0.0;
                px = py = pxx = pxy = 0.0;
                unwrap = 0.0;
            }
            else {
                double dp = b.phase - lastPhase;
                while (dp > M_PI) { dp -= 2.0 * M_PI; }
                while (dp < -M_PI) { dp += 2.0 * M_PI; }
                unwrap += dp;
            }
            lastSample = b.sample;
            lastPhase = b.phase;
            double x = (double)run;
            px += x; py += unwrap; pxx += x * x; pxy += x * unwrap;
            run++;
            ampSum += b.amp;
            dcSum += b.dc;
            t.valid = true;
            t.blocks = run;
            t.ampHz = ampSum / run;
            double nom = outer ? TONE_OUTER_HZ : TONE_INNER_HZ;
            t.devErrPct = 100.0 * (t.ampHz / nom - 1.0);
            t.carrierHz = dcSum / run;
            t.seconds = run * (double)Receiver::TONE_BLOCK / Receiver::FS;
            if (run >= 10) {
                double n = run, sxx = pxx - px * px / n;
                if (sxx > 0) {
                    double slope = (pxy - px * py / n) / sxx;   // rad per block
                    double df = slope / (2.0 * M_PI) / ((double)Receiver::TONE_BLOCK / Receiver::FS);
                    t.ratePpm = df / 1200.0 * 1e6;
                    t.rateValid = true;
                }
            }
            return true;
        }

    private:
        ToneResult t;
        int run = 0;
        uint64_t lastSample = 0;
        double lastPhase = 0.0, unwrap = 0.0;
        double ampSum = 0.0, dcSum = 0.0;
        double px = 0.0, py = 0.0, pxx = 0.0, pxy = 0.0;
    };
}
