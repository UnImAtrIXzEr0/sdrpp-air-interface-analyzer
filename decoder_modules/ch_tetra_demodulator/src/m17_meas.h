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
// Transmit filter (1.3): the response of the transmitter from the symbols to its
// frequency, identified by least squares on the wideband discriminator output (pulse
// of 161 taps = +-8 symbols at 48 kS/s, 10 polyphase parts with a constant each)
// over the frames measured; normalised to 0 Hz and compared with the ideal RRC
// (alpha 0.5): at most 0.5 dB off from 0 to 2.4 kHz, at least 40 dB down from 4.8 kHz
// (evaluated up to 10 kHz). The noise of the estimate follows from the residual;
// a stopband within 10 dB of it is limited by the receiver.
// Course over the transmission: carrier and FSK error of every frame, and the carrier
// of the first 200 ms against the rest (from 1 s on) as the settling after keying.
// Frequencies and the symbol rate are measured against the clock of the SDR.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "m17_phy.h"
#include "m17_rx.h"

namespace m17 {
    constexpr double DEV_OUTER_HZ = 2400.0, DEV_INNER_HZ = 800.0;   // Table 1.1
    constexpr double DEV_TOL = 0.05;                               // 1.5
    constexpr double CARRIER_TOL_HZ = 1000.0;                      // 1.5
    constexpr double RATE_TOL_PPM = 100.0;                         // 1.5
    constexpr double TONE_OUTER_HZ = 2400.0 * 1.41421356237, TONE_INNER_HZ = 800.0 * 1.41421356237;   // 1.3
    constexpr int RATE_MIN_FRAMES = 25;                            // 1 s of frames for a symbol rate
    constexpr double FILT_PASS_DB = 0.5, FILT_PASS_HZ = 2400.0;      // 1.3
    constexpr double FILT_STOP_DB = -40.0, FILT_STOP_HZ = 4800.0;    // 1.3
    constexpr double FILT_EVAL_MAX_HZ = 10000.0;                   // stopband evaluated up to
    constexpr double SETTLE_HEAD_S = 0.2, SETTLE_TAIL_S = 1.0;     // settling: first 200 ms against the rest from 1 s

    // ideal RRC (alpha 0.5, 4800 symbols/s), magnitude normalised to 0 Hz
    inline double rrcIdeal(double f) {
        const double a = 0.5, T = 1.0 / 4800.0, f1 = (1.0 - a) / (2.0 * T), f2 = (1.0 + a) / (2.0 * T);
        f = std::fabs(f);
        if (f <= f1) { return 1.0; }
        if (f >= f2) { return 0.0; }
        return std::sqrt(0.5 * (1.0 + std::cos(M_PI * T / a * (f - f1))));
    }

    // transmit filter response (1.3)
    struct FilterResp {
        static constexpr int PTS = 121;   // 0 .. 12 kHz
        static constexpr double DF = 100.0;
        bool valid = false;
        int frames = 0;
        float magDb[PTS] = {};        // measured, against 0 Hz
        double noiseDb = 0.0;         // noise of the estimate against 0 Hz
        double passDevDb = 0.0;       // largest deviation from the ideal RRC, 0 .. 2.4 kHz
        double passAtHz = 0.0;
        double stopDb = 0.0;          // highest response 4.8 .. 10 kHz
        double stopAtHz = 0.0;
        bool stopLimited = true;      // noise within 10 dB of -40 dB
    };
    // one frame of the course over the transmission
    struct TracePoint {
        float t = 0.0f;               // s from the first frame measured
        float carrierHz = 0.0f;
        float fskErrPct = 0.0f;
    };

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
        FilterResp filt;              // transmit filter (1.3)
        std::vector<TracePoint> trace;// course (at most TRACE_MAX frames)
        bool settleValid = false;
        double settleHz = 0.0;        // carrier first 200 ms minus carrier from 1 s on
        static constexpr int TRACE_MAX = 3000;   // 2 min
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
            for (auto& ph : fp) { ph = Phase(); }
            filtFrames = 0;
            hSum = hHead = 0.0; hN = hHeadN = 0;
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
            double errFrame = 0.0;
            for (int q = 0; q < FRAME_SYMS; q++) {
                double vc = v[q] - d;
                int li = levelIndex(ideal[q]);
                ls[li] += vc; lss[li] += vc * vc; ln[li]++;
                double e = vc - a * ideal[q];
                errSq += e * e;
                errFrame += e * e;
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

            // transmit filter: wideband discriminator at the refined timing, carrier of the frame removed
            addFilter(f, ideal, frac, d);
            // course
            if (r.nFrames == 0) { t0 = pos; }
            double tp = (pos - t0) / Receiver::FS;
            if ((int)r.trace.size() < MeasResult::TRACE_MAX) {
                TracePoint p;
                p.t = (float)tp;
                p.carrierHz = (float)d;
                p.fskErrPct = (float)(100.0 * std::sqrt(errFrame / FRAME_SYMS) / (3.0 * a));
                r.trace.push_back(p);
            }
            if (tp < SETTLE_HEAD_S) { hHead += d; hHeadN++; }
            else if (tp >= SETTLE_TAIL_S) { hSum += d; hN++; }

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
        // polyphase part p of the pulse: taps t = p + 10 j, j = -8 .. 8 (p = 0) or -8 .. 7,
        // plus a constant; normal equations over all frames
        static constexpr int JMIN = -8, NJ_MAX = 17, NU_MAX = NJ_MAX + 1;
        struct Phase {
            double G[NU_MAX][NU_MAX] = {};
            double b[NU_MAX] = {};
            double yy = 0.0;
            long neq = 0;
        };
        static int nTaps(int p) { return p == 0 ? 17 : 16; }
        void addFilter(const RxFrame& f, const int* ideal, double frac, double d) {
            for (int p = 0; p < RX_SPS; p++) {
                Phase& P = fp[p];
                const int nj = nTaps(p), nu = nj + 1;
                double x[NU_MAX];
                for (int m = 8; m < FRAME_SYMS - 8; m++) {
                    double pos = (double)((RAW_PAD + m) * RX_SPS + p) + frac;
                    double z = interp(f.raw, pos) - d;
                    for (int j = 0; j < nj; j++) { x[j] = ideal[m - (JMIN + j)]; }
                    x[nj] = 1.0;
                    for (int i = 0; i < nu; i++) {
                        P.b[i] += x[i] * z;
                        for (int k = 0; k <= i; k++) { P.G[i][k] += x[i] * x[k]; }
                    }
                    P.yy += z * z;
                    P.neq++;
                }
            }
            filtFrames++;
        }
        // Cholesky solution of G x = rhs (lower triangle of G filled); false if not positive definite
        static bool cholSolve(const double G[NU_MAX][NU_MAX], int nu, double L[NU_MAX][NU_MAX], bool factor, const double* rhs, double* x) {
            if (factor) {
                for (int i = 0; i < nu; i++) {
                    for (int k = 0; k <= i; k++) {
                        double s = G[i][k];
                        for (int j = 0; j < k; j++) { s -= L[i][j] * L[k][j]; }
                        if (i == k) {
                            if (s <= 1e-9) { return false; }
                            L[i][i] = std::sqrt(s);
                        }
                        else { L[i][k] = s / L[k][k]; }
                    }
                }
            }
            double z[NU_MAX];
            for (int i = 0; i < nu; i++) {
                double s = rhs[i];
                for (int j = 0; j < i; j++) { s -= L[i][j] * z[j]; }
                z[i] = s / L[i][i];
            }
            for (int i = nu - 1; i >= 0; i--) {
                double s = z[i];
                for (int j = i + 1; j < nu; j++) { s -= L[j][i] * x[j]; }
                x[i] = s / L[i][i];
            }
            return true;
        }
        void solveFilter() {
            FilterResp& fr = r.filt;
            if (filtFrames < 1) { return; }
            double h[161] = {};
            double varH = 0.0;
            for (int p = 0; p < RX_SPS; p++) {
                const Phase& P = fp[p];
                const int nj = nTaps(p), nu = nj + 1;
                double L[NU_MAX][NU_MAX] = {}, xs[NU_MAX];
                if (!cholSolve(P.G, nu, L, true, P.b, xs)) { return; }
                double res = P.yy;
                for (int i = 0; i < nu; i++) { res -= xs[i] * P.b[i]; }
                double s2 = (std::max)(0.0, res / (double)(std::max)(1L, P.neq - nu));
                for (int j = 0; j < nj; j++) {
                    int t = p + 10 * (JMIN + j);
                    h[t + 80] = xs[j];
                    double e[NU_MAX] = {}, col[NU_MAX];
                    e[j] = 1.0;
                    cholSolve(P.G, nu, L, false, e, col);
                    varH += s2 * col[j];
                }
            }
            double h0 = 0.0;
            for (int t = 0; t < 161; t++) { h0 += h[t]; }
            if (!(std::fabs(h0) > 1e-6)) { return; }
            fr.valid = true;
            fr.frames = filtFrames;
            fr.noiseDb = 20.0 * std::log10((std::max)(1e-12, std::sqrt(varH) / std::fabs(h0)));
            fr.passDevDb = 0.0;
            fr.stopDb = -300.0;
            for (int i = 0; i < FilterResp::PTS; i++) {
                double f = i * FilterResp::DF, re = 0.0, im = 0.0;
                for (int t = 0; t < 161; t++) {
                    double w = 2.0 * M_PI * f * (double)(t - 80) / Receiver::FS;
                    re += h[t] * std::cos(w);
                    im -= h[t] * std::sin(w);
                }
                // the discriminator averages over one sample: response sinc(f / 48 kHz), removed
                double xs = M_PI * f / Receiver::FS;
                double mag = std::sqrt(re * re + im * im) / std::fabs(h0) / (xs > 0.0 ? std::sin(xs) / xs : 1.0);
                fr.magDb[i] = (float)(20.0 * std::log10((std::max)(1e-9, mag)));
                if (f <= FILT_PASS_HZ + 1.0) {
                    double dev = fr.magDb[i] - 20.0 * std::log10(rrcIdeal(f));
                    if (std::fabs(dev) > std::fabs(fr.passDevDb)) { fr.passDevDb = dev; fr.passAtHz = f; }
                }
                if (f >= FILT_STOP_HZ - 1.0 && f <= FILT_EVAL_MAX_HZ + 1.0 && fr.magDb[i] > fr.stopDb) {
                    fr.stopDb = fr.magDb[i];
                    fr.stopAtHz = f;
                }
            }
            fr.stopLimited = fr.noiseDb > FILT_STOP_DB - 10.0;
        }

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
            r.settleValid = hHeadN > 0 && hN > 0;
            r.settleHz = r.settleValid ? hHead / hHeadN - hSum / hN : 0.0;
            // transmit filter: solved every 5th frame (and the first ones)
            if (filtFrames <= 5 || filtFrames % 5 == 0) { solveFilter(); }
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
        Phase fp[RX_SPS];
        int filtFrames = 0;
        double t0 = 0.0, hSum = 0.0, hHead = 0.0;
        int hN = 0, hHeadN = 0;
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
