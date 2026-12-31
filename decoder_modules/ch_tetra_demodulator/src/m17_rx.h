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
// next burst is expected one frame (1920 samples) later and searched +-4 samples. A poor
// one, or one unlike the last decoded frames, only counts if its frame decodes: noise after
// an aborted transmission looks like a burst now and then. Besides, LSF bursts with a preamble in
// front are followed: a new LSF ends the stream (2.8). It is only taken if no frame of the
// running transmission was decoded inside it, so contents that look like one do no harm.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "m17_phy.h"
#include "fsk4_dsp.h"
#include "fsk4_rf.h"
#include "fsk4_meas.h"

namespace m17 {
    using fsk4::RfMeter;
    using fsk4::RfResult;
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
        bool weak = false;        // poor burst: counts as received only if the frame decodes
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
    // block of 50 ms of the RRC output
    using fsk4::ToneBlock;

    // channel filter flat to about 8.3 kHz (2.4 kHz deviation + the 4FSK sidebands + 1 kHz
    // carrier tolerance; a narrower filter cuts the second sidebands of the preamble and
    // reads its deviation low), down from 12.7 kHz. Wideband filter for the transmit filter
    // measurement (1.3, up to 10 kHz of the baseband): flat to about 12.8 kHz, down from
    // 17 kHz. Receive RRC over 16 symbols (the specification asks for at least 8, 1.3): the
    // measurement of the deviation is defined after an ideal RRC; 8 symbols read about
    // 0.2 % low; 163 taps with the discriminator correction
    inline fsk4::RxParams rxParams() {
        fsk4::RxParams p;
        p.alpha = 0.5;
        p.sps = RX_SPS;
        p.rrcSyms = 16;
        p.chHz = 10500.0;
        p.wideHz = 15000.0;
        return p;
    }

    class Receiver : public fsk4::FrontEnd {
    public:
        static constexpr int SPS = RX_SPS;
        static constexpr int TONE_BLOCK = 2400;   // 50 ms, 60 periods of 1.2 kHz
        static constexpr int EOT_SYMS = 192;      // 1.4.5
        // input sample (144 kS/s, RfMeter) of RRC output sample k: RRC delay 81, channel
        // filters centred 72 input samples back, decimation output after 3 inputs
        static int64_t inputIndex(double k) { return (int64_t)std::llround(3.0 * (k - RRC_DELAY) + 2.0 - 72.0); }

        Receiver() : fsk4::FrontEnd(rxParams()) {
            // gain of the receive RRC at 1.2 kHz (the edge of its flat part): the calibration
            // tone is measured in front of it (1.3), so its amplitude is divided by this
            rrcGain1200 = (float)rrcGain(1200.0);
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
            resetFrontEnd();
            rfm.reset();
            eotPending = false;
            idleNext = 0;
            lastTxK = 0;
            pend.clear();
            newLsf.clear();
            goodK = 0;
            goodA = goodD = 0.0f;
            lsfR = 0.0f;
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
        // the caller confirms a frame: the next burst is expected one frame later; decoded:
        // false for a burst whose contents could not be decoded
        void confirm(const RxFrame& f, FrameType next, bool decoded = true) {
            if (decoded) {
                // averaged: the burst right after a gap may be damaged. A new transmission starts anew
                const float w = goodA <= 0.0f || f.type == FT_LSF || lockType == FT_NONE ? 1.0f : 0.25f;
                goodK = f.sample;
                goodA += w * (f.devPerUnit - goodA);
                goodD += w * (f.freqHz - goodD);
            }
            missed = decoded || !f.weak ? 0 : missed + 1;
            gaveUp = missed >= MAX_MISSED;
            locked = !gaveUp;
            lockType = gaveUp ? FT_NONE : next;
            expect = f.sample + (uint64_t)FRAME_SYMS * SPS;
            lastTxK = f.sample;
        }
        bool isLocked() const { return locked; }
        int missedFrames() const { return missed; }

        void process(const std::complex<float>* in, int count) {
            rfm.push(in, count);
            for (int i = 0; i < count; i++) {
                if (feed(in[i])) { sample48(); }
            }
            uint64_t tag;
            RfResult rr;
            if (rfm.poll(tag, rr) && onRf) { onRf(tag, rr); }
        }

    private:
        // 48 kS/s: sync search, frames
        void sample48() {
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

            searchNewLsf(cur);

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
                if (eot.r > 0.9f && eot.r > best && eot.a > 0.0f && likeRunning(eot)) {
                    locked = false;
                    lockType = FT_NONE;
                    startEot(expect);
                    return;
                }
                if (best >= 0.6f && bf.a > 300.0f && bf.a < 1500.0f) {
                    start(ft, bi, bf, true, best < LOCKED_R || !likeRunning(bf));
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
                    if (missed >= MAX_MISSED) { locked = false; lockType = FT_NONE; }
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
        // clear burst, or one with about the deviation and carrier of the last decoded frame
        bool likeRunning(const Fit& f) const {
            if (!(goodA > 0.0f) || std::fabs(f.r) >= 0.93f) { return true; }
            return std::fabs(f.a - goodA) <= 0.4f * goodA && std::fabs(f.d - goodD) <= 1000.0f;
        }
        // LSF of a new transmission while the last one still counts as running
        void searchNewLsf(uint64_t cur) {
            while (!newLsf.empty() && cur >= newLsf.front().end) {
                Pending pf = newLsf.front();
                newLsf.pop_front();
                // a frame decoded that reaches into it: the transmission goes on
                if (goodK + (uint64_t)FRAME_SYMS * SPS > pf.sample + 4 && goodK < pf.end) { continue; }
                const bool wasLocked = locked;
                const FrameType wasType = lockType;
                const uint64_t wasExpect = expect, wasK = lastK;
                const float wasA = lastA, wasD = lastD;
                const int bad = missed;
                emit(pf);
                if (locked && lastTxK == pf.sample) { pend.clear(); newLsf.clear(); return; }
                locked = wasLocked;
                lockType = wasType;
                expect = wasExpect;
                missed = bad;
                lastK = wasK;
                lastA = wasA;
                lastD = wasD;
            }
            if (!locked) { lsfR = 0.0f; return; }
            const Fit f = fit(cur, SYNC_LSF);
            if (f.r >= 0.93f && f.r > lsfR) { lsfR = f.r; lsfK = cur; lsfFit = f; return; }
            if (lsfR > 0.0f && cur == lsfK + 1 && lsfFit.a >= 300.0f && lsfFit.a <= 1500.0f && newLsf.size() < 8 && preambleBefore(lsfK, lsfFit)) {
                newLsf.push_back({ FT_LSF, lsfK, lsfK + (uint64_t)(PAYLOAD_SYMS + 1) * SPS + 1, lsfFit, false, false });
            }
            lsfR = 0.0f;
        }
        // the 16 symbols before the LSF burst ending at sample k alternate (Table 2.3), one may be wrong
        bool preambleBefore(uint64_t k, const Fit& f) const {
            int ok = 0;
            for (int i = 1; i <= 16; i++) {
                const float v = y[(k - (uint64_t)(7 + i) * SPS) & (BUF - 1)] - f.d;
                if ((v > 0.0f) == ((i & 1) == 0)) { ok++; }   // first sync symbol +3, the last of the preamble -3
            }
            return ok >= 15;
        }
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
            bool locked, weak = false;
        };
        void start(FrameType t, uint64_t k, const Fit& f, bool lockedHit, bool weak = false) {
            if (pend.size() >= 16) { return; }
            pend.push_back({ t, k, k + (uint64_t)(PAYLOAD_SYMS + 1) * SPS + 1, f, lockedHit, weak });
            if (lockedHit && !weak) { missed = 0; }
        }
        void emit(const Pending& pf) {
            RxFrame& fr = frame;
            fr.type = pf.type;
            fr.sample = pf.sample;
            fr.corr = std::fabs(pf.fit.r);
            fr.devPerUnit = pf.fit.a;
            fr.freqHz = pf.fit.d;
            fr.locked = pf.locked;
            fr.weak = pf.weak;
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
            locked = gaveUp = false;
            if (onFrame) { onFrame(fr); }
            if (!locked && wasLocked && !gaveUp) {
                // the caller did not confirm a frame of a running transmission: keep the
                // timing for the stream timeout (a received burst counts, 2.8)
                locked = true;
                expect = k + (uint64_t)FRAME_SYMS * SPS;
            }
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

        float rrcGain1200 = 1.0f;
        float toneCos[40], toneSin[40];
        std::function<void(const ToneBlock&)> onTone;
        std::deque<Pending> pend;
        static constexpr float LOCKED_R = 0.75f;   // correlation: below, a burst at the expected position is a poor one
        static constexpr int MAX_MISSED = 6;       // 240 ms (2.8)
        bool gaveUp = false;          // ended by the last frame given to the caller
        std::deque<Pending> newLsf;   // LSF bursts found while locked
        float lsfR = 0.0f;
        uint64_t lsfK = 0;
        Fit lsfFit;
        uint64_t goodK = 0;           // last frame decoded by the caller
        float goodA = 0.0f, goodD = 0.0f;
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
