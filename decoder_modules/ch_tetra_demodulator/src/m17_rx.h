#pragma once
// M17 4FSK receiver (M17 Protocol Specification 2.2.0, chapter 1): channel filter,
// frequency discriminator, receive RRC filter (alpha 0.5, 10 samples per symbol),
// frame synchronisation on the sync bursts (Table 2.3) and soft symbols of the
// 184 payload symbols of every frame. Input 144 kS/s complex (analysis tap),
// processed at 48 kS/s. No SDR++ dependencies, unit-testable.
//
// Frame sync: the 8 symbols of a sync burst are fitted as y = a * s + d (least
// squares) on the RRC output; a is the frequency deviation per symbol unit
// (nominal 800 Hz), d the mean frequency (carrier offset of the transmitter
// against the receiver). The polarity is fixed (1.5), so a > 0 tells the LSF
// burst from its inverse, the stream burst (and packet from BERT). Unlocked, a
// burst is a candidate from a correlation >= 0.93 with a plausible deviation (several
// may be open at once); its frame is decoded and only kept by the caller if it
// decodes. Locked, the
// next burst is expected one frame (1920 samples) later and searched +-4 samples.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "m17_phy.h"
#include "m17_rf.h"

namespace m17 {
    constexpr int RX_SPS = 10;                                   // samples per symbol at 48 kS/s
    constexpr int WAVE_LEN = (FRAME_SYMS + 1) * RX_SPS + 1;      // RRC output over a frame +-1 symbol
    constexpr int RAW_PAD = 9;                                   // symbols before / after the frame in raw[]
    constexpr int RAW_LEN = (FRAME_SYMS + 2 * RAW_PAD) * RX_SPS; // wideband discriminator over a frame +-9 symbols
    constexpr int RRC_DELAY = 81;                                // samples (163 taps: RRC + discriminator correction)
    constexpr int PRE_SYMS_TOL = 4;                              // preamble symbols at keying the receive filter cannot read

    struct RxFrame {
        FrameType type = FT_NONE;
        uint64_t sample = 0;      // 48 kS/s sample index of the last sync symbol
        float corr = 0.0f;        // correlation with the sync burst
        float devPerUnit = 0.0f;  // a: Hz per symbol unit (sync fit)
        float freqHz = 0.0f;      // d: mean frequency of the burst (Hz)
        float levelDbfs = -200.0f;// mean power in the channel over the frame
        bool locked = false;      // found at the expected position of a running transmission
        float soft[PAYLOAD_BITS]; // > 0 for 1
        float sym[PAYLOAD_SYMS];  // symbol values in units (+-1, +-3)
        // RRC output in Hz from one symbol before the sync burst to one symbol after the
        // payload: symbol q of the frame (0..7 sync, 8..191 payload) is at wave[(q + 1) * RX_SPS]
        float wave[WAVE_LEN];
        // wideband discriminator output (no RRC; for the transmit filter, 1.3): symbol q
        // of the frame is centred at raw[(RAW_PAD + q) * RX_SPS]
        float raw[RAW_LEN];
        // preamble before an LSF or BERT sync burst found while not locked (1.4.1, 2.4):
        // alternating outer symbols counted back from the burst; -1: not looked at
        int preSyms = -1;
        bool preLastOk = false;   // last preamble symbol opposite to the first sync symbol
        float preDevHz = 0.0f;    // peak deviation of the preamble symbols (nominal 2400 Hz)
        float preCarrierHz = 0.0f;
        // FT_EOT: symbols of the end of transmission marker found in a row (1.4.5: 192)
        int eotSyms = 0;
    };

    // 1.2 kHz calibration tone (1.3: repeating symbols +3 +3 -3 -3 or +1 +1 -1 -1) in a
    // block of 50 ms of the RRC output: y = dc + amp * cos(2 pi 1200 n / 48000 + phase)
    struct ToneBlock {
        uint64_t sample = 0;      // first sample of the block (48 kS/s)
        float amp = 0.0f;         // peak deviation of the tone (Hz)
        float dc = 0.0f;          // mean frequency (carrier offset, Hz)
        float phase = 0.0f;       // against the sample index (rad)
        float ratio = 0.0f;       // share of the tone in the variance of the block
    };

    class Receiver {
    public:
        static constexpr double FS_IN = 144000.0;
        static constexpr double FS = 48000.0;
        static constexpr int SPS = RX_SPS;
        static constexpr int TONE_BLOCK = 2400;   // 50 ms, 60 periods of 1.2 kHz
        static constexpr int EOT_SYMS = 192;      // 1.4.5
        // input sample (144 kS/s, RfMeter) of RRC output sample k: RRC delay 81, channel
        // filters centred 72 input samples back, decimation output after 3 inputs
        static int64_t inputIndex(double k) { return (int64_t)std::llround(3.0 * (k - RRC_DELAY) + 2.0 - 72.0); }

        Receiver() {
            // channel filter at 144 kS/s before the decimation by 3: flat to about 8.3 kHz
            // (2.4 kHz deviation + the 4FSK sidebands + 1 kHz carrier tolerance; a narrower
            // filter cuts the second sidebands of the preamble and reads its deviation
            // low), down from 12.7 kHz
            chTaps = lowpass(145, 10500.0 / FS_IN, 7.0);
            // wideband channel filter for the transmit filter measurement (1.3, up to 10 kHz
            // of the baseband): flat to about 12.8 kHz, down from 17 kHz
            wideTaps = lowpass(145, 15000.0 / FS_IN, 7.0);
            // receive RRC over 16 symbols (the specification asks for at least 8, 1.3): the
            // measurement of the deviation is defined after an ideal RRC; 8 symbols read
            // about 0.2 % low
            rrcTaps = rrc(161, 0.5, SPS);
            // the discriminator (phase step over one sample) averages the frequency over a
            // sample: response sinc(f / 48 kHz), -0.41 % at 2.4 kHz. Compensated with
            // [-1/24, 1 + 1/12, -1/24] (1 + w^2/24 against 1 - w^2/24) in the RRC: 163 taps
            {
                const double c = 1.0 / 24.0;
                std::vector<float> t(rrcTaps.size() + 2, 0.0f);
                for (size_t k = 0; k < rrcTaps.size(); k++) {
                    t[k] += (float)(-c * rrcTaps[k]);
                    t[k + 1] += (float)((1.0 + 2.0 * c) * rrcTaps[k]);
                    t[k + 2] += (float)(-c * rrcTaps[k]);
                }
                rrcTaps.swap(t);
            }
            chHist.assign(wideTaps.size() - 1, std::complex<float>(0, 0));
            // gain of the receive RRC at 1.2 kHz (the edge of its flat part): the calibration
            // tone is measured in front of it (1.3), so its amplitude is divided by this
            double re = 0.0, im = 0.0;
            for (size_t t = 0; t < rrcTaps.size(); t++) {
                re += rrcTaps[t] * std::cos(2.0 * M_PI * 1200.0 * (double)t / FS);
                im += rrcTaps[t] * std::sin(2.0 * M_PI * 1200.0 * (double)t / FS);
            }
            rrcGain1200 = (float)std::sqrt(re * re + im * im);
            for (int i = 0; i < 40; i++) {
                toneCos[i] = (float)std::cos(2.0 * M_PI * i / 40.0);
                toneSin[i] = (float)std::sin(2.0 * M_PI * i / 40.0);
            }
            reset();
        }
        void setCallback(std::function<void(const RxFrame&)> cb) { onFrame = std::move(cb); }
        void setToneCallback(std::function<void(const ToneBlock&)> cb) { onTone = std::move(cb); }
        // switching off of a finished transmission analysed (RfMeter::requestOff, tag)
        void setRfCallback(std::function<void(uint64_t, const RfResult&)> cb) { onRf = std::move(cb); }
        RfMeter& rf() { return rfm; }
        void reset() {
            std::fill(chHist.begin(), chHist.end(), std::complex<float>(0, 0));
            ph = 0;
            prev = prevW = std::complex<float>(0, 0);
            rfm.reset();
            yw.assign(BUF, 0.0f);
            eotPending = false;
            idleNext = 0;
            lastTxK = 0;
            rrcHist.assign(rrcTaps.size(), 0.0f);
            rrcPos = 0;
            y.assign(BUF, 0.0f);
            pw.assign(BUF, 0.0f);
            n = 0;
            pend.clear();
            locked = false;
            lockType = FT_NONE;
            missed = 0;
            lastSearch = 0;
        }
        // the caller ends a transmission (stream end bit, last packet frame): the end of
        // transmission marker is looked for one frame after the last frame
        void unlock() {
            locked = false;
            lockType = FT_NONE;
            startEot(lastK + (uint64_t)FRAME_SYMS * SPS);
        }
        // the caller confirms a decoded frame: the next burst is expected one frame later
        void confirm(const RxFrame& f, FrameType next) {
            locked = true;
            lockType = next;
            expect = f.sample + (uint64_t)FRAME_SYMS * SPS;
            missed = 0;
            lastTxK = f.sample;
        }
        bool isLocked() const { return locked; }
        int missedFrames() const { return missed; }
        uint64_t samples() const { return n; }

        void process(const std::complex<float>* in, int count) {
            rfm.push(in, count);
            for (int i = 0; i < count; i++) {
                // channel filters (both centred on the same sample) + decimation by 3
                chHist.push_back(in[i]);
                if (++ph < 3) { continue; }
                ph = 0;
                std::complex<float> acc(0, 0), accW(0, 0);
                const size_t L = chTaps.size(), LW = wideTaps.size();
                const std::complex<float>* p = &chHist[chHist.size() - LW];
                for (size_t t = 0; t < LW; t++) { accW += p[t] * wideTaps[t]; }
                p += (LW - L) / 2;
                for (size_t t = 0; t < L; t++) { acc += p[t] * chTaps[t]; }
                chHist.erase(chHist.begin(), chHist.end() - (long)(LW - 1));
                sample48(acc, accW);
            }
            uint64_t tag;
            RfResult rr;
            if (rfm.poll(tag, rr) && onRf) { onRf(tag, rr); }
        }

    private:
        static constexpr int BUF = 16384;  // ring buffers of RRC / wideband output (power of 2, 341 ms)

        static std::vector<float> lowpass(int N, double fcNorm, double beta) {
            auto i0 = [](double x) {
                double s = 1.0, t = 1.0;
                for (int k = 1; k < 50; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; }
                return s;
            };
            std::vector<float> h(N);
            double sum = 0.0;
            int m = (N - 1) / 2;
            std::vector<double> d(N);
            for (int k = 0; k < N; k++) {
                int x = k - m;
                double sinc = x == 0 ? 2.0 * fcNorm : std::sin(2.0 * M_PI * fcNorm * x) / (M_PI * x);
                double r = (double)x / m;
                d[k] = sinc * i0(beta * std::sqrt((std::max)(0.0, 1.0 - r * r))) / i0(beta);
                sum += d[k];
            }
            for (int k = 0; k < N; k++) { h[k] = (float)(d[k] / sum); }
            return h;
        }
        // root raised cosine, normalised to unit gain at 0 Hz (a constant frequency passes unchanged)
        static std::vector<float> rrc(int N, double a, int sps) {
            std::vector<double> d(N);
            int m = (N - 1) / 2;
            double sum = 0.0;
            for (int k = 0; k < N; k++) {
                double t = (double)(k - m) / sps;
                double v;
                if (std::fabs(t) < 1e-9) { v = 1.0 - a + 4.0 * a / M_PI; }
                else if (std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9) {
                    v = a / std::sqrt(2.0) * ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a)));
                }
                else {
                    v = (std::sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * std::cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)));
                }
                d[k] = v;
                sum += v;
            }
            std::vector<float> h(N);
            for (int k = 0; k < N; k++) { h[k] = (float)(d[k] / sum); }
            return h;
        }

        // 48 kS/s: discriminator, RRC, sync search
        void sample48(std::complex<float> x, std::complex<float> xw) {
            float p = std::norm(x);
            float fd = std::arg(x * std::conj(prev)) * (float)(FS / (2.0 * M_PI));
            prev = x;
            yw[n & (BUF - 1)] = std::arg(xw * std::conj(prevW)) * (float)(FS / (2.0 * M_PI));
            prevW = xw;
            rrcHist[rrcPos] = fd;
            rrcPos = (rrcPos + 1) % rrcHist.size();
            float acc = 0.0f;
            const size_t L = rrcTaps.size();
            for (size_t t = 0; t < L; t++) { acc += rrcHist[(rrcPos + t) % L] * rrcTaps[t]; }
            y[n & (BUF - 1)] = acc;
            pw[n & (BUF - 1)] = p;
            n++;
            if (n < (uint64_t)(rrcTaps.size() + 8 * SPS)) { return; }
            const uint64_t cur = n - 1;   // newest RRC output; its group delay is irrelevant to frame sync
            // calibration tone (no frames): every 50 ms while no transmission is locked
            if (!locked && pend.empty() && !eotPending && onTone && n % TONE_BLOCK == 0) { toneCheck(); }
            // end of transmission marker complete
            if (eotPending && cur >= eotAt + (uint64_t)(EOT_SYMS - 8) * SPS + 5) { checkEot(); }
            // receiver noise between transmissions (RfMeter), every 250 ms
            if (!locked && pend.empty() && !eotPending && n >= idleNext) {
                idleNext = n + (uint64_t)(FS / 4);
                if (cur > lastTxK + (uint64_t)FS) { rfm.idle(); }
            }

            // frames whose payload is complete; unlocked, several candidates may be open at
            // once (a sync-like pattern in the payload must not hide the real burst after it)
            while (!pend.empty() && cur >= pend.front().end) {
                Pending pf = pend.front();
                pend.pop_front();
                emit(pf);
                if (locked) { pend.clear(); }   // a candidate inside the accepted frame is no burst
            }
            if (locked && !pend.empty()) { return; }

            if (locked) {
                if (cur < expect + 4) { return; }
                // search +-4 samples around the expected position for the expected burst
                FrameType ft = lockType;
                uint16_t w = ft == FT_STREAM ? SYNC_STREAM : ft == FT_PACKET ? SYNC_PACKET : ft == FT_BERT ? SYNC_BERT : SYNC_LSF;
                float best = -2.0f;
                uint64_t bi = expect;
                Fit bf;
                for (uint64_t k = expect - 4; k <= expect + 4; k++) {
                    Fit ft2 = fit(k, w);
                    if (ft2.r > best) { best = ft2.r; bi = k; bf = ft2; }
                }
                // end of transmission marker at the expected position: counted when complete
                Fit eot = fit(expect, EOT_WORD);
                if (eot.r > 0.9f && eot.r > best && eot.a > 0.0f) {
                    locked = false;
                    lockType = FT_NONE;
                    startEot(expect);
                    return;
                }
                if (best >= 0.6f && bf.a > 300.0f && bf.a < 1500.0f) {
                    start(ft, bi, bf, true);
                }
                else {
                    // not found: one frame period without a burst; the caller ends the
                    // stream after 6 (2.8); keep the frame timing
                    missed++;
                    expect += (uint64_t)FRAME_SYMS * SPS;
                    RxFrame fr;
                    fr.type = FT_NONE;
                    fr.sample = expect - (uint64_t)FRAME_SYMS * SPS;
                    fr.locked = true;
                    if (onFrame) { onFrame(fr); }
                    if (missed >= 6) { locked = false; lockType = FT_NONE; }
                }
                return;
            }
            // unlocked: test this position for any sync burst (pattern or its inverse)
            const uint64_t k = cur;
            if (k < lastSearch + 1) { return; }
            lastSearch = k;
            Fit a = fit(k, SYNC_LSF), b = fit(k, SYNC_PACKET);
            Fit* best = std::fabs(a.r) >= std::fabs(b.r) ? &a : &b;
            if (std::fabs(best->r) < 0.93f) { candR = 0.0f; return; }
            // peak: keep the candidate while the correlation still rises
            if (std::fabs(best->r) > candR) {
                candR = std::fabs(best->r);
                candK = k;
                candFit = *best;
                candLsfPair = best == &a;
                return;
            }
            if (k != candK + 1) { candR = 0.0f; return; }   // only right after the peak
            candR = 0.0f;
            Fit f = candFit;
            // a < 0: the inverse burst. Deviation plausible: 300..1500 Hz per unit (nominal 800)
            float dev = std::fabs(f.a);
            if (dev < 300.0f || dev > 1500.0f) { return; }
            FrameType ft = candLsfPair ? (f.a > 0 ? FT_LSF : FT_STREAM) : (f.a > 0 ? FT_PACKET : FT_BERT);
            if (f.a < 0) { f.a = -f.a; }
            start(ft, candK, f, false);
        }

        struct Fit { float r = 0.0f, a = 0.0f, d = 0.0f; };
        // least squares fit y = a*s + d over the 8 symbols ending at sample k (word w)
        Fit fit(uint64_t k, uint16_t w) const {
            static thread_local uint16_t lastW = 0;
            static thread_local std::array<int, 8> s;
            if (w != lastW) { s = wordSymbols(w); lastW = w; }
            float sy = 0, ss = 0, syy = 0, ssy = 0, sss = 0;
            for (int i = 0; i < 8; i++) {
                float v = y[(k - (uint64_t)(7 - i) * SPS) & (BUF - 1)];
                sy += v; syy += v * v;
                ss += (float)s[i]; sss += (float)(s[i] * s[i]); ssy += s[i] * v;
            }
            Fit f;
            float cov = ssy - ss * sy / 8.0f, vs = sss - ss * ss / 8.0f, vy = syy - sy * sy / 8.0f;
            if (vs <= 0 || vy <= 1e-9f) { return f; }
            f.r = cov / std::sqrt(vs * vy);
            f.a = cov / vs;
            f.d = (sy - f.a * ss) / 8.0f;
            return f;
        }

        struct Pending {
            FrameType type;
            uint64_t sample, end;
            Fit fit;
            bool locked;
        };
        void start(FrameType t, uint64_t k, const Fit& f, bool lockedHit) {
            if (pend.size() >= 16) { return; }
            pend.push_back({ t, k, k + (uint64_t)(PAYLOAD_SYMS + 1) * SPS + 1, f, lockedHit });
            if (lockedHit) { missed = 0; }
        }
        void emit(const Pending& pf) {
            RxFrame& fr = frame;
            fr.type = pf.type;
            fr.sample = pf.sample;
            fr.corr = std::fabs(pf.fit.r);
            fr.devPerUnit = pf.fit.a;
            fr.freqHz = pf.fit.d;
            fr.locked = pf.locked;
            const uint64_t k = fr.sample;
            // the burst position is the correlation peak (+-0.5 sample, 1/20 symbol);
            // payload symbol i is at k + (i+1)*SPS
            double sp = 0.0;
            for (int i = 0; i < PAYLOAD_SYMS; i++) {
                float v = y[(k + (uint64_t)(i + 1) * SPS) & (BUF - 1)];
                fr.sym[i] = (v - fr.freqHz) / fr.devPerUnit;
            }
            for (int m = 0; m < WAVE_LEN; m++) { fr.wave[m] = y[(k - 8 * SPS + (uint64_t)m) & (BUF - 1)]; }
            const uint64_t rawBase = k - 7 * SPS - RRC_DELAY - RAW_PAD * SPS;
            for (int m = 0; m < RAW_LEN; m++) { fr.raw[m] = yw[(rawBase + (uint64_t)m) & (BUF - 1)]; }
            fr.preSyms = -1;
            fr.preLastOk = false;
            fr.preDevHz = fr.preCarrierHz = 0.0f;
            fr.eotSyms = 0;
            if (!pf.locked && (pf.type == FT_LSF || pf.type == FT_BERT)) { preamble(fr, pf.type == FT_LSF ? SYNC_LSF : SYNC_BERT); }
            lastK = k;
            lastA = pf.fit.a;
            lastD = pf.fit.d;
            for (uint64_t j = k - 7 * SPS; j <= k + (uint64_t)PAYLOAD_SYMS * SPS; j++) { sp += pw[j & (BUF - 1)]; }
            sp /= (double)(FRAME_SYMS * SPS);
            fr.levelDbfs = sp > 0 ? (float)(10.0 * std::log10(sp)) : -200.0f;
            symbolsToSoft(fr.sym, PAYLOAD_SYMS, fr.soft);
            // the caller decides (confirm / unlock); default: an unconfirmed frame does not lock
            bool wasLocked = locked;
            locked = false;
            if (onFrame) { onFrame(fr); }
            if (!locked && wasLocked) {
                // the caller did not confirm a frame of a running transmission: keep the
                // timing for the stream timeout (a received burst counts, 2.8)
                locked = true;
                expect = k + (uint64_t)FRAME_SYMS * SPS;
            }
        }

        // cubic interpolation of the RRC output at the (fractional) sample x
        float yAt(double x) const {
            int64_t i = (int64_t)std::floor(x);
            double t = x - (double)i;
            double y0 = y[(uint64_t)(i - 1) & (BUF - 1)], y1 = y[(uint64_t)i & (BUF - 1)];
            double y2 = y[(uint64_t)(i + 1) & (BUF - 1)], y3 = y[(uint64_t)(i + 2) & (BUF - 1)];
            return (float)(y1 + t * (0.5 * (y2 - y0) + t * (y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3 + t * (1.5 * (y1 - y2) + 0.5 * (y3 - y0)))));
        }
        // preamble (1.4.1): alternating outer symbols right before the sync burst, counted
        // back from it; its last symbol must be opposite to the first sync symbol, which
        // gives the pattern of Table 2.3 (LSF +3 -3, BERT -3 +3)
        void preamble(RxFrame& fr, uint16_t sync) {
            const uint64_t s0 = fr.sample - 7 * SPS;     // first sync symbol
            const float a = fr.devPerUnit, d = fr.freqHz;
            if (!(a > 0.0f)) { return; }
            const int maxSyms = (int)((BUF - (n - 1 - s0) - 4 * SPS) / SPS);
            const int first = wordSymbols(sync)[0] > 0 ? 1 : -1;   // sign of the first sync symbol
            int cnt = 0, prevSign = 0;
            for (int i = 1; i <= maxSyms; i++) {
                float v = (y[(s0 - (uint64_t)i * SPS) & (BUF - 1)] - d) / a;
                int sg = v > 0.0f ? 1 : -1;
                if (std::fabs(v) < 2.0f || std::fabs(v) > 4.0f) { break; }
                if (i == 1) { fr.preLastOk = sg == -first; }
                else if (sg == prevSign) { break; }
                prevSign = sg;
                cnt++;
            }
            fr.preSyms = cnt;
            // deviation of the last (up to 192) preamble symbols at their refined centres
            // the oldest 8 symbols left out: the receive filter still sees the time before keying
            int m = (std::min)(cnt - 8, EOT_SYMS) & ~1;
            if (m < 16) { return; }
            int sg1 = fr.preLastOk ? -first : (y[(s0 - SPS) & (BUF - 1)] > d ? 1 : -1);
            double c[3] = { 0, 0, 0 }, dm = 0.0;
            for (int i = 1; i <= m; i++) { dm += y[(s0 - (uint64_t)i * SPS) & (BUF - 1)]; }
            dm /= m;
            for (int k = -1; k <= 1; k++) {
                for (int i = 1; i <= m; i++) {
                    int sg = (i & 1) ? sg1 : -sg1;
                    c[k + 1] += sg * (y[(s0 - (uint64_t)i * SPS + (uint64_t)(int64_t)k) & (BUF - 1)] - dm);
                }
            }
            double den = c[0] - 2.0 * c[1] + c[2];
            double frac = den < 0.0 ? std::clamp(0.5 * (c[0] - c[2]) / den, -0.5, 0.5) : 0.0;
            double sum = 0.0, sd = 0.0;
            for (int i = 1; i <= m; i++) {
                int sg = (i & 1) ? sg1 : -sg1;
                float v = yAt((double)(s0 - (uint64_t)i * SPS) + frac);
                sum += sg * v;
                sd += v;
            }
            fr.preCarrierHz = (float)(sd / m);
            fr.preDevHz = (float)(sum / m - 0.0);
        }
        // end of transmission marker (1.4.5): 192 symbols of 0x555D repeated, the first
        // burst ending at sample k (one frame after the last frame)
        void startEot(uint64_t k) {
            eotPending = true;
            eotAt = k;
            eotA = lastA;
            eotD = lastD;
        }
        void checkEot() {
            eotPending = false;
            const std::array<int, 8> pat = wordSymbols(EOT_WORD);
            if (!(eotA > 0.0f)) { return; }
            // timing: +-4 samples around the expected position
            int bestOff = 0;
            double best = -1e30;
            for (int off = -4; off <= 4; off++) {
                double c = 0.0;
                for (int i = 0; i < 32; i++) {
                    uint64_t j = eotAt - 7 * SPS + (uint64_t)(i * SPS) + (uint64_t)(int64_t)off;
                    c += pat[i % 8] * (y[j & (BUF - 1)] - eotD);
                }
                if (c > best) { best = c; bestOff = off; }
            }
            // blocks of 8 symbols in a row with at most one wrong symbol
            int syms = 0;
            for (int b = 0; b < EOT_SYMS / 8; b++) {
                int ok = 0;
                for (int i = 0; i < 8; i++) {
                    uint64_t j = eotAt - 7 * SPS + (uint64_t)((b * 8 + i) * SPS) + (uint64_t)(int64_t)bestOff;
                    float v = (y[j & (BUF - 1)] - eotD) / eotA;
                    if ((v > 0.0f) == (pat[i] > 0) && std::fabs(v) > 1.5f) { ok++; }
                }
                if (ok < 7) { break; }
                syms += 8;
            }
            RxFrame& fr = frame;
            fr.type = FT_EOT;
            fr.sample = eotAt;
            fr.locked = false;
            fr.eotSyms = syms;
            fr.preSyms = -1;
            if (onFrame) { onFrame(fr); }
        }

        // least squares fit of a 1.2 kHz tone + constant over the last TONE_BLOCK samples
        // (60 whole periods: cosine, sine and constant are orthogonal)
        void toneCheck() {
            const uint64_t first = n - TONE_BLOCK;
            double sy = 0, syy = 0, sc = 0, ss = 0;
            for (uint64_t j = first; j < n; j++) {
                float v = y[j & (BUF - 1)];
                int ph40 = (int)(j % 40);
                sy += v; syy += (double)v * v;
                sc += v * toneCos[ph40];
                ss += v * toneSin[ph40];
            }
            const double N = TONE_BLOCK;
            double mean = sy / N, var = syy / N - mean * mean;
            double A = 2.0 * sc / N, B = 2.0 * ss / N;
            double p = 0.5 * (A * A + B * B);
            if (var <= 1.0) { return; }
            ToneBlock tb;
            tb.sample = first;
            tb.amp = (float)(std::sqrt(A * A + B * B) / rrcGain1200);
            tb.dc = (float)mean;
            tb.phase = (float)std::atan2(-B, A);
            tb.ratio = (float)(p / var);
            onTone(tb);
        }

        std::vector<float> chTaps, wideTaps, rrcTaps;
        float rrcGain1200 = 1.0f;
        float toneCos[40], toneSin[40];
        std::function<void(const ToneBlock&)> onTone;
        std::vector<std::complex<float>> chHist;
        int ph = 0;
        std::complex<float> prev, prevW;
        std::vector<float> rrcHist;
        size_t rrcPos = 0;
        std::vector<float> y, pw, yw;
        uint64_t n = 0;
        std::deque<Pending> pend;
        RxFrame frame;
        bool locked = false;
        FrameType lockType = FT_NONE;
        uint64_t expect = 0;
        int missed = 0;
        uint64_t lastSearch = 0;
        float candR = 0.0f;
        uint64_t candK = 0;
        Fit candFit;
        bool candLsfPair = true;
        std::function<void(const RxFrame&)> onFrame;
        std::function<void(uint64_t, const RfResult&)> onRf;
        RfMeter rfm;
        uint64_t lastK = 0;           // sync position of the last frame given to the caller
        float lastA = 0.0f, lastD = 0.0f;
        bool eotPending = false;
        uint64_t eotAt = 0;
        float eotA = 0.0f, eotD = 0.0f;
        uint64_t idleNext = 0;
        uint64_t lastTxK = 0;         // last frame confirmed by the caller
    };
}
