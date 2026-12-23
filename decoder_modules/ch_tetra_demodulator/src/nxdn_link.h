#pragma once
// NXDN transmissions and transmitter measurements from the frames of nxdn_rx.h. Contents:
// NXDN TS 1-A version 1.3 (SACCH, FACCH1, UDCH / FACCH2, CAC and the calls in them), speech
// frames to a callback (no vocoder here). Limits: NXDN TS 2-A version 1.1, frequency error
// also ETSI EN 301 166 V2.1.1 (6.25 kHz) and EN 300 113 V3.1.1 (12.5 kHz).
// Both transmission rates are received at the same time; the first one with a frame whose
// CRC fits has the transmission until it ends.
// Measured on all frames with a CRC that fits: the ideal symbols are the frame sync word,
// the LICH and the control channels, encoded again, and the symbol decisions of the speech.
//  - FSK error (5.2.12): 5 % (class A) or 10 % (class B); over 511 symbols or more
//  - symbol rate (5.2.13): 10 ppm
//  - deviation (5.2.10, 5.2.11): limits only for the two test patterns (nxdn_rx.h); the levels
//    of the symbols in traffic have none
//  - adjacent channel power ratio, transient frequency: nxdn_rf.h
// The short bursts to the control channel of a repeater are not measured.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include "nxdn_phy.h"
#include "nxdn_rf.h"
#include "nxdn_rx.h"

namespace nxdn {
    constexpr double FSK_A_PCT = 5.0, FSK_B_PCT = 10.0;            // table 5.2-3
    constexpr long FSK_MIN_SYMS = 511;
    constexpr double RATE_TOL_PPM = 10.0;                          // 5.2.13
    constexpr double TONE_HIGH_MIN[2] = { 1203.0, 2750.0 }, TONE_HIGH_MAX[2] = { 1471.0, 3362.0 };   // 5.2.10
    constexpr double TONE_LOW_MIN[2] = { 401.0, 917.0 }, TONE_LOW_MAX[2] = { 490.0, 1121.0 };        // 5.2.11
    constexpr double TONE_HIGH_HZ[2] = { 1336.9, 3055.8 }, TONE_LOW_HZ[2] = { 445.6, 1018.6 };
    constexpr double ACPR_IDEAL_DB[2] = { 71.0, 64.2 };            // ideal transmitter (simulated)
    // EN 301 166 table (0.1 of the channel separation; base 300 / 500 Hz), EN 300 113 table 2
    // (137 .. 500 MHz; 0: no value for this frequency)
    inline double freqTolHz(int rate, bool base, double hz) {
        if (hz < 137e6 || hz > 500e6) { return 0.0; }
        if (rate) { return base ? 1000.0 : 1500.0; }
        return base ? (hz > 300e6 ? 500.0 : 300.0) : 625.0;
    }

    enum Kind { K_VOICE = 0, K_DATA = 1, K_CONTROL = 2 };
    struct Transmission {
        uint64_t id = 0;
        bool active = false;
        int rate = 0;                        // 0: 4800 bit/s, 1: 9600 bit/s
        int kind = K_VOICE;
        int ran = -1;                        // radio access number
        bool outbound = false;               // from a repeater
        CallInfo call;                       // valid: received
        int frames = 0, lost = 0, voiceFrames = 0;
        long bitErrors = 0, bitsTotal = 0;   // protected bits before the correction
        double levelSum = 0.0, freqSum = 0.0, devSum = 0.0;
        int nMeas = 0;
        double startT = 0.0, endT = 0.0;     // seconds of input
        int endReason = 0;                   // 1 release message, 2 signal lost, 3 next transmission
        fsk4::MeasResult meas;
        RfResult rf;
        double k() const { return rate ? 1.0 : 0.5; }        // of the frequency axis of meas.filt
        // EFR 7200 bit/s speech; until the call is known: the one of 4800 bit/s
        bool fullRate() const { return rate == 1 && call.mode == 3; }
        // the kind of speech is known
        bool modeKnown() const { return rate == 0 || call.mode >= 0; }
        bool clear() const { return call.cipher == 0; }
        bool encrypted() const { return call.cipher > 0; }
        double ber() const { return bitsTotal ? (double)bitErrors / (double)bitsTotal : 0.0; }
        double levelDbfs() const { return nMeas ? levelSum / nMeas : -200.0; }
        double freqHz() const { return nMeas ? freqSum / nMeas : 0.0; }
        double devHz() const { return nMeas ? 3.0 * devSum / nMeas : 0.0; }
    };

    class Link {
    public:
        enum { EV_START = 0, EV_UPDATE = 1, EV_END = 2, EV_LATE = 3 };   // EV_LATE: switching off analysed after the end
        using EventFn = std::function<void(const Transmission&, int kind)>;
        // speech frames of 20 ms, 72 bits each, with fullRate() 144; bits == nullptr: lost.
        // Returns the bit errors found by the code of the vocoder, or -1
        using VoiceFn = std::function<int(const Transmission&, const uint8_t* bits, int count)>;
        // protected bits of a speech frame: Golay (24,12) and (23,12); four Golay (23,12) and three Hamming (15,11)
        static int voiceProt(bool full) { return full ? 4 * 23 + 3 * 15 : 47; }

        Link() : chan{ Channel(0), Channel(1) } {
            for (int r = 0; r < 2; r++) {
                Receiver& rx = *chan[r].rx;
                rx.setFrame([this, r](const RxFrame& u, bool locked) { return onFrame(r, u, locked); });
                rx.setLost([this, r]() {
                    if (!tx.active || tx.rate != r) { return; }
                    tx.lost++;
                    trail++;
                    if (voice && tx.kind == K_VOICE && tx.voiceFrames > 0) { voice(tx, nullptr, r ? 2 : 4); }
                    if (events) { events(tx, EV_UPDATE); }
                });
                rx.setEnd([this, r]() { if (tx.active && tx.rate == r) { tx.lost -= trail; endTx(2); } });
                rx.setTone([this, r](bool high, const ToneResult& t) { if (tone) { tone(r, high, t); } });
            }
        }
        void setEvents(EventFn f) { events = std::move(f); }
        void setVoice(VoiceFn f) { voice = std::move(f); }
        void setTone(std::function<void(int rate, bool high, const ToneResult&)> f) { tone = std::move(f); }
        void setFrequency(double hz) { rf.setFrequency(hz); }
        void process(const std::complex<float>* x, int n) {
            // small enough for the ring buffers
            for (int i = 0; i < n; i += 4800) {
                const int c = (std::min)(4800, n - i);
                rf.push(x + i, c);
                for (auto& ch : chan) { ch.rx->process(x + i, c); }
                uint64_t tag;
                RfResult r;
                if (rf.poll(tag, r) && done.id == tag) { done.rf = r; if (events) { events(done, EV_LATE); } }
                idleN += c;
                if (idleN >= 36000) {
                    idleN = 0;
                    if (!tx.active && chan[0].rx->quiet() && chan[1].rx->quiet()) { rf.idle(); }
                }
            }
        }
        void reset() {
            endTx(2);
            for (auto& ch : chan) { ch.rx->reset(); }
            rf.reset();
            done = Transmission();
            idleN = 0;
        }
        void restart() {
            for (auto& ch : chan) { ch.meter->reset(); }
            rf.restart();
            tx.meas = fsk4::MeasResult();
            tx.rf = RfResult();
        }
        bool active() const { return tx.active; }
        const Transmission& current() const { return tx; }
        uint64_t eyeSerial() const { return eyeBase + chan[tx.rate].meter->eyeData().serial; }
        // eye diagram and histogram in true frequencies
        void eye(fsk4::EyeData& e) const {
            e = chan[tx.rate].meter->eyeData();
            e.serial = eyeSerial();
            if (tx.rate) { return; }
            for (auto& t : e.tr) { for (float& v : t) { v *= 0.5f; } }
            uint32_t h[fsk4::EyeData::BINS] = {};
            for (int i = 0; i < fsk4::EyeData::BINS; i++) { h[fsk4::EyeData::BINS / 4 + i / 2] += e.hist[i]; }
            memcpy(e.hist, h, sizeof(h));
        }

    private:
        struct Channel {
            explicit Channel(int r) : rx(new Receiver(r)), meter(new Meter(config())) {}
            std::unique_ptr<Receiver> rx;
            std::unique_ptr<Meter> meter;
        };
        static fsk4::MeterCfg config() {
            fsk4::MeterCfg c;
            c.ideal = txFilter;
            c.passHz = 1900.0;                               // flat part of the raised cosine
            c.stopHz = 2900.0;                               // its end (2880 Hz)
            c.first = 0;
            c.last = FRAME_SYMS;
            c.periodSamples = FRAME_SYMS * SPS;
            c.rateMinFrames = 25;                            // 2 s, 1 s
            return c;
        }

        // contents of a frame
        struct Content {
            bool crc = false;                                // a CRC fits that is good enough to begin with
            bool any = false;                                // some CRC fits
            bool all = true;                                 // every control channel decoded
            int known = 0, bits = 0;                         // errors in the bits known, their number
            int ran = -1;
            int sr = -1;                                     // structure of the SACCH
            uint8_t sacch[18];
            int nMsg = 0;
            uint8_t msg[2][80];                              // messages (FACCH1, UDCH / FACCH2)
            int voice = 0;                                   // halves with speech (bits)
            uint8_t sp[2][144];
        };
        // decodes the control channels; their symbols go to ideal[] as sent
        void decodeFrame(const RxFrame& u, Content& c) {
            const auto& scr = scramble();
            float d[FRAME_SYMS];                             // without the scrambling
            for (int i = 0; i < FRAME_SYMS; i++) {
                const int s = i < SYNC_SYMS ? SYNC[i] : slice(u.sym[i]);
                ideal[i] = s;
                d[i] = i >= LICH_AT && scr[i - LICH_AT] ? -u.sym[i] : u.sym[i];
            }
            auto put = [&](int at, int sym) { ideal[at] = scr[at - LICH_AT] ? -sym : sym; };
            auto errors = [&](int at, int sym) { uint8_t a[2], b[2]; bitsOf(slice(d[at]), a); bitsOf(sym, b); return (a[0] != b[0]) + (a[1] != b[1]); };
            for (int i = 0; i < SYNC_SYMS; i++) { c.known += errors(i, SYNC[i]); }
            int l[LICH_SYMS];
            encodeLich(u.lich.v, l);
            for (int i = 0; i < LICH_SYMS; i++) { c.known += errors(LICH_AT + i, l[i]); put(LICH_AT + i, l[i]); }
            c.bits = 2 * BODY_AT;
            uint8_t info[MAX_CODED], sent[MAX_AIR];
            // a channel from symbol 'at' on
            auto channel = [&](const Coding& k, int at) {
                float soft[MAX_AIR];
                for (int i = 0; i < k.air() / 2; i++) {
                    const float v = std::clamp(d[at + i], -4.0f, 4.0f);
                    soft[2 * i] = -v;                        // first bit: sign, second: outer level
                    soft[2 * i + 1] = std::fabs(v) - 2.0f;
                }
                const int e = decode(k, soft, info, sent);
                if (e < 0) { c.all = false; return -1; }
                for (int i = 0; i < k.air() / 2; i++) { put(at + i, symbolOf(sent[2 * i], sent[2 * i + 1])); }
                c.any = true;
                c.known += e;
                c.bits += k.air();
                return e;
            };
            if (u.lich.control()) {
                if (channel(*u.lich.cac(), BODY_AT) >= 0) { c.crc = true; c.ran = (int)getBits(info + 2, 6); }
                if (u.lich.outbound()) { for (int i = 0; i < 12; i++) { ideal[POST_AT + i] = PREAMBLE[i]; } }
                return;
            }
            if (u.lich.fc() == FC_UDCH) {
                if (channel(C_UDCH, BODY_AT) >= 0) { c.crc = true; c.ran = (int)getBits(info + 2, 6); memcpy(c.msg[c.nMsg++], info + 8, 80); }
                return;
            }
            const int e = channel(C_SACCH, BODY_AT);
            if (e >= 0) {
                c.crc = e <= 4;                              // only 6 bits of CRC
                c.sr = (int)getBits(info, 2);
                c.ran = (int)getBits(info + 2, 6);
                memcpy(c.sacch, info + 8, 18);
            }
            for (int h = 0; h < 2; h++) {
                const int at = BODY_AT + 30 + 72 * h;
                if (u.lich.speech(h)) {
                    c.voice |= 1 << h;
                    for (int i = 0; i < 72; i++) { bitsOf(slice(d[at + i]), c.sp[h] + 2 * i); }
                }
                else if (channel(C_FACCH1, at) >= 0) { c.crc = true; memcpy(c.msg[c.nMsg++], info, 80); }
            }
        }

        bool onFrame(int r, const RxFrame& u, bool locked) {
            if (tx.active && tx.rate != r) { return false; }
            if (u.lich.v < 0) { return false; }
            Content c;
            decodeFrame(u, c);
            // not locked: a CRC decides. Locked, without one: frame sync word and LICH nearly right
            if (locked ? !c.any && c.known > 5 : !c.crc) { return false; }
            const int kind = u.lich.control() ? K_CONTROL : u.lich.fc() == FC_UDCH && u.lich.option() == 3 ? K_DATA : K_VOICE;
            CallInfo ci;
            bool release = false;
            for (int i = 0; i < c.nMsg; i++) { message(c.msg[i], ci, release); }
            Receiver& rx = *chan[r].rx;
            // another kind, access number or, not locked, direction: the next transmission
            if (tx.active && c.crc && (kind != tx.kind || (tx.ran >= 0 && c.ran >= 0 && c.ran != tx.ran) || (!locked && u.lich.outbound() != tx.outbound))) { endTx(3); }
            if (!tx.active) {
                // only the end, or a repeater idling
                if (!c.crc || release || (kind == K_VOICE && (u.lich.fc() == FC_IDLE || (!ci.valid && c.voice == 0 && u.lich.fc() != FC_SACCH_SF)))) { return false; }
                beginTx(r, u, kind);
            }
            tx.frames++;
            trail = 0;
            tx.levelSum += u.levelDbfs;
            tx.freqSum += u.freqHz * rx.k();
            tx.devSum += u.unitHz * rx.k();
            tx.nMeas++;
            tx.endT = rx.seconds((double)u.sample) + rx.frameSec();
            lastSym = u.sample + (uint64_t)(FRAME_SYMS - 1) * SPS;
            if (tx.ran < 0 && c.ran >= 0) { tx.ran = c.ran; }
            tx.bitErrors += c.known;
            tx.bitsTotal += c.bits;
            if (ci.valid) { take(ci); }
            // call in 4 parts of the SACCH: structure 3, 2, 1, 0
            if (u.lich.fc() == FC_SACCH_SF && c.sr >= 0) {
                if (c.sr == 3) { parts = 0; }
                if (parts >= 0 && c.sr == 3 - parts) {
                    memcpy(super + 18 * parts, c.sacch, 18);
                    if (++parts == 4) {
                        parts = -1;
                        CallInfo s;
                        bool rel = false;
                        message(super, s, rel);
                        if (s.valid && !rel) { take(s); }
                    }
                }
                else { parts = -1; }
            }
            else if (u.lich.fc() == FC_SACCH_SF) { parts = -1; }
            for (int h = 0; h < 2; h++) {
                if (!(c.voice >> h & 1)) { continue; }
                const bool full = tx.fullRate();
                const int cnt = full ? 1 : 2;
                tx.voiceFrames += cnt;
                if (voice) {
                    const int e = voice(tx, c.sp[h], cnt);
                    if (e >= 0 && tx.modeKnown()) { tx.bitErrors += e; tx.bitsTotal += cnt * voiceProt(full); }
                }
            }
            if (c.all && c.known <= c.bits / 16) { measure(r, u); }
            if (release) { endTx(1); rx.releaseAfterFrame(); return true; }
            if (events) { events(tx, EV_UPDATE); }
            return true;
        }
        void message(const uint8_t* b, CallInfo& ci, bool& release) {
            const int m = (int)getBits(b + 2, 6);
            if (m == M_VCALL || m == M_DCALL) { ci.parse(b); }
            else if (m == M_TX_REL) { ci.parse(b); release = true; }
            else if (m == M_DISC || m == M_TX_REL_EX) { release = true; }
        }
        void take(const CallInfo& c) {
            const CallInfo old = tx.call;
            tx.call = c;
            if (c.cipher < 0 && old.valid) { tx.call.cipher = old.cipher; tx.call.key = old.key; }
            if (c.mode < 0 && old.valid) { tx.call.mode = old.mode; }
        }

        void beginTx(int r, const RxFrame& u, int kind) {
            eyeBase += chan[tx.rate].meter->eyeData().serial + 1;
            tx = Transmission();
            tx.id = ++counter;
            tx.active = true;
            tx.rate = r;
            tx.kind = kind;
            tx.outbound = u.lich.outbound();
            tx.startT = tx.endT = chan[r].rx->seconds((double)u.sample);
            parts = -1;
            trail = 0;
            chan[r].meter->reset();
            rf.beginTx(tx.id, r);
            rf.requestOn(chan[r].rx->trueInput((double)u.sample));
            if (events) { events(tx, EV_START); }
        }
        void endTx(int reason) {
            if (!tx.active) { return; }
            tx.active = false;
            tx.endReason = reason;
            rf.requestOff(chan[tx.rate].rx->trueInput((double)lastSym));
            done = tx;
            if (events) { events(tx, EV_END); }
        }
        void measure(int r, const RxFrame& u) {
            if (u.lich.control() && !u.lich.outbound()) { return; }
            Meter& m = *chan[r].meter;
            const Receiver& rx = *chan[r].rx;
            if (!m.addFrame(u.wave, u.raw, u.sample, ideal)) { return; }
            tx.meas = m.result();
            rescale(tx.meas, rx.k());
            const double s0 = (double)u.sample;
            rf.steady(rx.trueInput(s0), rx.trueInput(s0 + (FRAME_SYMS - 1) * SPS), m.frameCarrier() * rx.k());
            tx.rf = rf.result();
        }

        Channel chan[2];
        RfMeter rf;
        Transmission tx, done;
        uint64_t counter = 0, lastSym = 0, eyeBase = 0;
        int idleN = 0, parts = -1, trail = 0;          // trail: frames lost since the last one received
        int ideal[FRAME_SYMS];
        uint8_t super[80] = {};
        EventFn events;
        VoiceFn voice;
        std::function<void(int, bool, const ToneResult&)> tone;
    };
}
