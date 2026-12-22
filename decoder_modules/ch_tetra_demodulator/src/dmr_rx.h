#pragma once
// DMR receiver (ETSI TS 102 361-1 V2.7.1): 4FSK 4800 symbols/s, receive RRC filter
// alpha 0.2, bursts of 132 symbols found by their SYNC pattern (table 9.2) in the middle.
// Input 144 kS/s complex (analysis tap), processed at 48 kS/s. No SDR++ dependencies,
// unit-testable.
//
// The 24 symbols of a SYNC are fitted as y = a * s + d (least squares) on the RRC output:
// a is the deviation per symbol unit (nominal 648 Hz), d the mean frequency; a < 0 tells
// data from voice, the pattern itself base station, mobile station or TDMA direct mode.
// Every transmitter / time slot is followed as a track with a grid of 60 ms: the voice
// bursts B to F carry no SYNC and are taken from their position. Several tracks run at
// the same time (both slots). A burst is handed over about 3 ms after its end.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>
#include "dmr_phy.h"
#include "fsk4_dsp.h"
#include "fsk4_meas.h"

namespace dmr {
    constexpr int RX_SPS = 10;
    constexpr double UNIT_HZ = 648.0;                           // 10.2.2.1
    constexpr int FRAME_SAMPLES = 2 * SLOT_SYMS * RX_SPS;       // 60 ms
    using BurstMeter = fsk4::Meter<BURST_SYMS>;

    struct Burst {
        int track = 0;                // number of the track
        bool first = false;           // first burst of the track
        bool lost = false;            // nothing found at the expected position
        int src = SRC_BS;
        int sync = 0;                 // 0 none (position only), 1 voice, 2 data
        int voiceIdx = -1;            // voice burst A..F = 0..5, -1: data
        double pos = 0.0;             // RRC output sample of the centre of symbol 0
        float unitHz = 0.0f, carrierHz = 0.0f, levelDbfs = -200.0f;
        float eyeErr = 9.0f;          // rms error of the symbols, in symbol units (1/3 of outer)
        int ideal[BURST_SYMS] = {};   // decided symbols
        double symErrHz[BURST_SYMS] = {};
        uint8_t bits[BURST_BITS] = {};
        uint8_t cach[2 * CACH_SYMS] = {};   // in front of the burst (base station only)
        float wave[BurstMeter::WAVE_LEN];
        float raw[BurstMeter::RAW_LEN];
    };

    // test signal +3 +3 -3 -3 (10.2.2.3): 1.2 kHz tone, peaks to both sides after an FM
    // demodulator (mean, 1.2, 2.4 and 3.6 kHz of the wideband discriminator)
    struct ToneResult {
        bool valid = false;
        int blocks = 0;
        double pos = 0.0, neg = 0.0;  // peak deviations against the carrier (Hz)
        double carrierHz = 0.0;
        double seconds = 0.0;
        double h2Pct = 0.0;           // 2nd harmonic
    };
    constexpr double TONE_HZ = 2749.0, TONE_TOL = 0.10;         // 2474 .. 3024 Hz

    // channel filter flat to about 6 kHz: DMR occupies 7.6 kHz, +-1 kHz carrier error.
    // Receive RRC over 20 symbols (roll-off 0.2: 16 symbols leave 0.4 % intersymbol
    // interference, 20 symbols 0.05 %). Gate: the ramps begin at -30 dB and less
    inline fsk4::RxParams rxParams() {
        fsk4::RxParams p;
        p.alpha = 0.2;
        p.sps = RX_SPS;
        p.rrcSyms = 20;
        p.chHz = 8500.0;
        p.wideHz = 15000.0;
        p.gateDb = 15.0;
        p.gateLen = 100;
        return p;
    }

    class Receiver : public fsk4::FrontEnd {
    public:
        Receiver() : fsk4::FrontEnd(rxParams()) {
            for (int s = 0; s < 4; s++) { syncSymbols(SYNC_VOICE[s], pat[s]); }
            for (int i = 0; i < 40; i++) {
                for (int h = 0; h < 3; h++) {
                    tc[h][i] = (float)std::cos(2.0 * M_PI * (h + 1) * i / 40.0);
                    ts[h][i] = (float)std::sin(2.0 * M_PI * (h + 1) * i / 40.0);
                }
            }
            reset();
        }
        // returns whether the burst is one (else a new track is dropped)
        void setBurst(std::function<bool(const Burst&)> f) { onBurst = std::move(f); }
        void setTrackEnd(std::function<void(int)> f) { onEnd = std::move(f); }
        // nothing received for 0.3 s: the noise can be measured
        void setIdle(std::function<void()> f) { onIdle = std::move(f); }
        void setTone(std::function<void(const ToneResult&)> f) { onTone = std::move(f); }
        void reset() {
            for (auto& t : tracks) { if (onEnd && t.confirmed) { onEnd(t.id); } }
            tracks.clear();
            resetFrontEnd();
            candR = 0.0f;
            idleFrom = 0;
            tone = ToneResult();
            toneLast = 0;
        }
        bool active() const { return !tracks.empty(); }
        void process(const std::complex<float>* in, int count) {
            for (int i = 0; i < count; i++) { if (feed(in[i])) { sample48(); } }
        }

    private:
        struct Fit { float r = 0.0f, a = 0.0f, d = 0.0f; };
        struct Track {
            int id = 0, src = 0;
            double next = 0.0;        // expected position of the next burst (symbol 0)
            bool hit = false;         // SYNC found there
            bool hitVoice = false;
            Fit fit;
            int voice = -1;           // last voice burst A..F, -1: no voice
            int missed = 0;
            bool confirmed = false;
            float a = 0.0f, d = 0.0f;
        };
        static constexpr int MAX_MISSED = 6;                    // one voice superframe
        static constexpr int LATE = 150;                        // samples after the last symbol
        static constexpr int TONE_BLOCK = 480;                  // 10 ms

        // SYNC of source s whose last symbol is at sample k
        Fit fit(uint64_t k, int s) const {
            float sy = 0, syy = 0, ssy = 0, ss = 0, sss = 0;
            for (int i = 0; i < SYNC_SYMS; i++) {
                const float v = y[(k - (uint64_t)((SYNC_SYMS - 1 - i) * RX_SPS)) & (BUF - 1)];
                sy += v; syy += v * v; ssy += pat[s][i] * v;
                ss += (float)pat[s][i]; sss += (float)(pat[s][i] * pat[s][i]);
            }
            Fit f;
            const float N = SYNC_SYMS, cov = ssy - ss * sy / N, vs = sss - ss * ss / N, vy = syy - sy * sy / N;
            if (vy <= 1e-3f) { return f; }
            f.r = cov / std::sqrt(vs * vy);
            f.a = cov / vs;
            f.d = (sy - f.a * ss) / N;
            return f;
        }
        static bool plausible(const Fit& f) { const float a = std::fabs(f.a); return a > 300.0f && a < 1000.0f; }

        void sample48() {
            if (n < rrcTaps.size() + (uint64_t)(SYNC_SYMS * RX_SPS + 300)) { return; }
            const uint64_t cur = n - 1;
            search(cur);
            for (size_t i = 0; i < tracks.size();) {
                if ((double)cur >= tracks[i].next + (BURST_SYMS - 1) * RX_SPS + LATE && !burst(tracks[i])) {
                    if (tracks[i].confirmed && onEnd) { onEnd(tracks[i].id); }
                    tracks.erase(tracks.begin() + (long)i);
                    idleFrom = cur + (uint64_t)(FS * 0.3);
                }
                else { i++; }
            }
            if (!tracks.empty()) { return; }
            if (cur >= idleFrom) {
                idleFrom = cur + (uint64_t)(FS * 0.25);
                if (onIdle) { onIdle(); }
            }
            if (n % (TONE_BLOCK / 2) == 0) { toneCheck(); }
        }
        // every sample: the largest correlation with one of the patterns, taken at its peak
        void search(uint64_t cur) {
            Fit b;
            int bs = 0;
            for (int s = 0; s < 4; s++) {
                const Fit f = fit(cur, s);
                if (std::fabs(f.r) > std::fabs(b.r)) { b = f; bs = s; }
            }
            if (std::fabs(b.r) >= 0.9f && std::fabs(b.r) > candR) {
                candR = std::fabs(b.r);
                candK = cur;
                candFit = b;
                candSrc = bs;
                return;
            }
            if (candR > 0.0f && cur >= candK + 4) {
                candR = 0.0f;
                if (plausible(candFit)) { found((double)candK - (SYNC_SYM0 + SYNC_SYMS - 1) * RX_SPS, candSrc, candFit); }
            }
        }
        void found(double pos, int src, const Fit& f) {
            for (auto& t : tracks) {
                if (std::fabs(pos - t.next) <= 15.0) {
                    // a TDMA direct mode or mobile station may take over the slot of another one
                    if (t.src != src && t.confirmed) { continue; }
                    t.next = pos;
                    t.src = src;
                    t.hit = true;
                    t.hitVoice = f.a > 0.0f;
                    t.fit = f;
                    return;
                }
            }
            // inside a burst of a running track: part of its contents
            for (auto& t : tracks) { if (t.confirmed && std::fabs(pos - t.next) < 100.0 * RX_SPS && t.src == src) { return; } }
            if (tracks.size() >= 6) { return; }
            Track t;
            t.id = ++trackCount;
            t.src = src;
            t.next = pos;
            t.hit = true;
            t.hitVoice = f.a > 0.0f;
            t.fit = f;
            tracks.push_back(t);
        }
        // the burst at the expected position is complete; false: the track ends
        bool burst(Track& t) {
            Burst& b = out;
            b.track = t.id;
            b.first = !t.confirmed;
            b.src = t.src;
            b.lost = false;
            b.pos = t.next;
            if (!t.hit) {
                // a disturbed SYNC at the expected position
                const uint64_t k0 = (uint64_t)std::llround(t.next) + (SYNC_SYM0 + SYNC_SYMS - 1) * RX_SPS;
                Fit bf;
                uint64_t bk = k0;
                for (int o = -5; o <= 5; o++) {
                    const Fit f = fit(k0 + (uint64_t)(int64_t)o, t.src);
                    if (std::fabs(f.r) > std::fabs(bf.r)) { bf = f; bk = k0 + (uint64_t)(int64_t)o; }
                }
                if (std::fabs(bf.r) > 0.75f && plausible(bf)) {
                    t.hit = true;
                    t.hitVoice = bf.a > 0.0f;
                    t.fit = bf;
                    b.pos = (double)bk - (SYNC_SYM0 + SYNC_SYMS - 1) * RX_SPS;
                }
            }
            if (t.hit) {
                b.sync = t.hitVoice ? 1 : 2;
                t.voice = t.hitVoice ? 0 : -1;
                t.a = std::fabs(t.fit.a);
                t.d = t.fit.d;
            }
            else {
                b.sync = 0;
                if (t.voice >= 0) { t.voice = (t.voice + 1) % 6; }
            }
            t.hit = false;
            b.voiceIdx = t.voice;
            bool ok = false;
            if (b.sync != 0 || t.voice > 0) {
                take(b, t.a, t.d);
                ok = onBurst ? onBurst(b) : true;
            }
            if (!t.confirmed && !ok) { return false; }
            t.confirmed = true;
            if (ok) {
                t.missed = 0;
                t.a = b.unitHz;
                t.d = b.carrierHz;
                setGateHz(b.carrierHz);
                t.next = b.pos + FRAME_SAMPLES;
                return true;
            }
            t.missed++;
            t.next += FRAME_SAMPLES;
            if (b.sync == 0 && t.voice <= 0) {
                b.lost = true;
                if (onBurst) { onBurst(b); }
            }
            return t.missed < MAX_MISSED;
        }
        // symbols, decisions, fit over the whole burst, timing
        void take(Burst& b, float a, float d) {
            double v[BURST_SYMS];
            for (int pass = 0; pass < 3; pass++) {
                double sy = 0, ss = 0, sss = 0, ssy = 0, N = 0;
                for (int q = 0; q < BURST_SYMS; q++) {
                    v[q] = yAt(b.pos + q * RX_SPS);
                    const double u = (v[q] - d) / a;
                    b.ideal[q] = u >= 2.0 ? 3 : u >= 0.0 ? 1 : u >= -2.0 ? -1 : -3;
                    if (q < 4 || q >= BURST_SYMS - 4) { continue; }
                    sy += v[q]; ss += b.ideal[q]; sss += b.ideal[q] * b.ideal[q]; ssy += b.ideal[q] * v[q]; N++;
                }
                const double vs = sss - ss * ss / N;
                if (vs <= 0.0) { break; }
                const double an = (ssy - ss * sy / N) / vs;
                if (an < 200.0 || an > 1200.0) { break; }
                a = (float)an;
                d = (float)((sy - an * ss) / N);
                if (pass == 2) { break; }
                // timing: peak of the correlation with the decided symbols
                double c[3] = { 0, 0, 0 };
                for (int k = -1; k <= 1; k++) {
                    for (int q = 4; q < BURST_SYMS - 4; q++) { c[k + 1] += b.ideal[q] * (yAt(b.pos + q * RX_SPS + k) - d); }
                }
                const double den = c[0] - 2.0 * c[1] + c[2];
                if (den < 0.0) { b.pos += std::clamp(0.5 * (c[0] - c[2]) / den, -0.5, 0.5); }
            }
            double e2 = 0.0;
            for (int q = 0; q < BURST_SYMS; q++) {
                b.symErrHz[q] = v[q] - d - a * b.ideal[q];
                if (q >= 4 && q < BURST_SYMS - 4) { e2 += b.symErrHz[q] * b.symErrHz[q]; }
                symbolDibit(b.ideal[q], b.bits + 2 * q);
            }
            b.eyeErr = (float)(std::sqrt(e2 / (BURST_SYMS - 8)) / a);
            b.unitHz = a;
            b.carrierHz = d;
            for (int q = 0; q < CACH_SYMS; q++) {
                const double u = (yAt(b.pos - (CACH_SYMS - q) * RX_SPS) - d) / a;
                symbolDibit(u >= 2.0 ? 3 : u >= 0.0 ? 1 : u >= -2.0 ? -1 : -3, b.cach + 2 * q);
            }
            const uint64_t s0 = (uint64_t)std::llround(b.pos), f0 = s0 - (uint64_t)rrcDelay();
            for (int m = 0; m < BurstMeter::WAVE_LEN; m++) { b.wave[m] = y[(s0 - RX_SPS + (uint64_t)m) & (BUF - 1)]; }
            for (int m = 0; m < BurstMeter::RAW_LEN; m++) { b.raw[m] = yw[(f0 - BurstMeter::RAW_PAD * RX_SPS + (uint64_t)m) & (BUF - 1)]; }
            double p = 0.0;
            for (int m = 0; m < (BURST_SYMS - 1) * RX_SPS; m++) { p += pw[(f0 + (uint64_t)m) & (BUF - 1)]; }
            p /= (BURST_SYMS - 1) * RX_SPS;
            b.levelDbfs = p > 0.0 ? (float)(10.0 * std::log10(p)) : -200.0f;
        }
        // the last 10 ms as mean + 1.2, 2.4, 3.6 kHz (whole periods: orthogonal); every
        // 5 ms, so that a transmission in time slots holds whole blocks too
        void toneCheck() {
            // ends 1.7 ms back: the carrier must be on 8 symbols beyond the block, where the
            // filter of the transmitter has settled
            const uint64_t PAD = 80, first = n - PAD - TONE_BLOCK, end = first + TONE_BLOCK;
            double sy = 0, syy = 0, c[3] = { 0, 0, 0 }, s[3] = { 0, 0, 0 };
            float pMin = 1e30f, pMax = 0.0f;
            for (uint64_t j = first - PAD; j < n; j++) {
                const float p = pw[j & (BUF - 1)];
                pMin = (std::min)(pMin, p);
                pMax = (std::max)(pMax, p);
            }
            if (pMin < 0.4f * pMax) { return; }
            for (uint64_t j = first; j < end; j++) {
                const float v = yw[j & (BUF - 1)];
                const int ph = (int)(j % 40);
                sy += v; syy += (double)v * v;
                for (int h = 0; h < 3; h++) { c[h] += v * tc[h][ph]; s[h] += v * ts[h][ph]; }
            }
            const double N = TONE_BLOCK, mean = sy / N, var = syy / N - mean * mean;
            double amp2[3];
            for (int h = 0; h < 3; h++) { c[h] *= 2.0 / N; s[h] *= 2.0 / N; amp2[h] = c[h] * c[h] + s[h] * s[h]; }
            if (0.5 * amp2[0] < 0.8 * var || amp2[0] < 1500.0 * 1500.0 || amp2[0] > 5000.0 * 5000.0) { return; }
            // the discriminator averages over a sample: sin(x)/x removed
            for (int h = 0; h < 3; h++) { const double x = M_PI * 1200.0 * (h + 1) / FS, k = x / std::sin(x); c[h] *= k; s[h] *= k; }
            double hi = 0.0, lo = 0.0;
            for (int i = 0; i < 160; i++) {
                double v = 0.0;
                for (int h = 0; h < 3; h++) { const double w = 2.0 * M_PI * (h + 1) * i / 160.0; v += c[h] * std::cos(w) + s[h] * std::sin(w); }
                hi = (std::max)(hi, v);
                lo = (std::min)(lo, v);
            }
            if (toneLast == 0 || n - toneLast > (uint64_t)(2.0 * FS)) { tone = ToneResult(); toneFirst = n; }
            toneLast = n;
            // mean of the last 200 blocks at most (1 s without gaps)
            const double g = 1.0 / (std::min)(++tone.blocks, 200);
            tone.pos += g * (hi - tone.pos);
            tone.neg += g * (-lo - tone.neg);
            tone.carrierHz += g * (mean - tone.carrierHz);
            tone.h2Pct += g * (100.0 * std::sqrt(amp2[1] / amp2[0]) - tone.h2Pct);
            tone.seconds = (double)(n - toneFirst + TONE_BLOCK) / FS;
            tone.valid = tone.blocks >= 10;
            if (tone.valid && onTone) { onTone(tone); }
        }

        int pat[4][SYNC_SYMS];
        float tc[3][40], ts[3][40];
        std::vector<Track> tracks;
        int trackCount = 0;
        float candR = 0.0f;
        uint64_t candK = 0;
        Fit candFit;
        int candSrc = 0;
        uint64_t idleFrom = 0, toneFirst = 0, toneLast = 0;
        ToneResult tone;
        Burst out;
        std::function<bool(const Burst&)> onBurst;
        std::function<void(int)> onEnd;
        std::function<void()> onIdle;
        std::function<void(const ToneResult&)> onTone;
    };
}
