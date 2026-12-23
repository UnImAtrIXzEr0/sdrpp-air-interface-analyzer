#pragma once
// P25 phase 1 transmissions and transmitter measurements from the data units of p25_rx.h.
// Contents: TIA-102.BAAA-A (header word 5.2, link control 5.5, encryption sync 5.4, low speed
// data 5.6), speech frames to a callback (no vocoder here). Limits: TIA-102.CAAB-D (2013),
// methods of measurement: TIA-102.CAAA-E. A later edition of the limits exists (CAAB-E with
// two addenda) and was not at hand.
// Measured on speech (logical link data units): the ideal symbols are the frame sync, the
// network identifier, the link control or encryption sync word and the low speed data,
// encoded again, and the symbol decisions of the speech frames.
//  - deviation 1620 .. 1980 Hz and rms error magnitude 5 % (class A) or 10 % (class B) of
//    3.2.16, here: outer deviation behind the receive filter, rms deviation of the symbol
//    centres in % of it
//  - operating frequency 3.2.2, symbol rate 3.2.17 (10 ppm), transmit filter (BAAA 9.4)
//  - adjacent channel power ratio, transient frequency: p25_rf.h
// A CQPSK transmitter (9.5) is told by its varying amplitude; not measured.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include "p25_phy.h"
#include "p25_rx.h"

namespace p25 {
    constexpr double DEV_MIN_HZ = 1620.0, DEV_MAX_HZ = 1980.0;     // 3.2.16
    constexpr double FID_A_PCT = 5.0, FID_B_PCT = 10.0;            // table 22
    constexpr double RATE_TOL_PPM = 10.0;                          // 3.2.17
    constexpr double TONE_HIGH_MIN = 2544.0, TONE_HIGH_MAX = 3111.0, TONE_LOW_MIN = 848.0, TONE_LOW_MAX = 1037.0;   // 3.2.15
    constexpr double TONE_HIGH_HZ = 2827.4, TONE_LOW_HZ = 942.5;
    constexpr double ACPR_IDEAL_DB = 68.5;                         // ideal C4FM (simulated)
    constexpr float CQPSK_MID_VAR = -0.27f;                        // below: CQPSK
    // operating frequency accuracy, table 15 (ppm); 0: no value for this frequency
    inline double freqTolPpm(bool base, double hz) {
        if (hz < 100e6) { return base ? 2.5 : 5.0; }
        if (hz >= 138e6 && hz <= 174e6) { return base ? 1.5 : 2.5; }
        if (hz >= 406e6 && hz <= 512e6) { return base ? 0.5 : 2.0; }
        if (hz >= 769e6 && hz < 806e6) { return base ? 0.1 : 1.5; }     // AFC not locked to a base station
        if (hz >= 806e6 && hz <= 869e6) { return base ? 0.15 : 1.5; }
        if (hz >= 896e6 && hz <= 941e6) { return base ? 0.1 : 1.5; }
        return 0.0;
    }

    enum Kind { K_VOICE = 0, K_DATA = 1, K_TRUNK = 2 };
    struct Transmission {
        uint64_t id = 0;
        bool active = false;
        int kind = K_VOICE;
        int nac = -1;
        bool header = false;                 // received from its header on
        LinkControl lc;                      // lcf < 0: not known yet
        int tgid = -1;                       // of the header (0: none)
        int algid = -1, kid = 0;             // -1: not known yet
        int units = 0, lost = 0, voiceFrames = 0;
        int statusRpt = 0, statusAll = 0;    // status symbols 01 / 11 (repeater only), all
        int cqpskUnits = 0;                  // speech data units with the envelope of CQPSK
        long bitErrors = 0, bitsTotal = 0;   // protected bits before the correction
        double levelSum = 0.0, freqSum = 0.0, devSum = 0.0;
        int nMeas = 0;
        double startT = 0.0, endT = 0.0;     // seconds of input
        int endReason = 0;                   // 1 terminator, 2 signal lost, 3 next transmission
        fsk4::MeasResult meas;
        RfResult rf;
        bool repeater() const { return statusAll > 0 && 2 * statusRpt >= statusAll; }   // table 8-2
        bool cqpsk() const { return kind == K_VOICE && units > 0 && 2 * cqpskUnits > units; }
        bool clear() const { return algid == ALG_CLEAR; }
        bool encrypted() const { return algid >= 0 && algid != ALG_CLEAR; }
        // talk group, or -1
        long group() const { return lc.known() ? (lc.group() ? (long)lc.dest : -1) : tgid > 0 ? tgid : -1; }
        double ber() const { return bitsTotal ? (double)bitErrors / (double)bitsTotal : 0.0; }
        double levelDbfs() const { return nMeas ? levelSum / nMeas : -200.0; }
        double freqHz() const { return nMeas ? freqSum / nMeas : 0.0; }
        double devHz() const { return nMeas ? 3.0 * devSum / nMeas : 0.0; }
    };

    class Link {
    public:
        enum { EV_START = 0, EV_UPDATE = 1, EV_END = 2, EV_LATE = 3 };   // EV_LATE: switching off analysed after the end
        using EventFn = std::function<void(const Transmission&, int kind)>;
        // 9 speech frames of 144 bits, 20 ms each; bits == nullptr: lost. Returns the bit errors
        // found by the code of the vocoder, or -1
        using VoiceFn = std::function<int(const Transmission&, const uint8_t* bits, int count)>;
        static constexpr int VOICE_PROT = 4 * 23 + 3 * 15;               // protected bits of a frame

        Link() : meter(config()) {
            rx.setUnit([this](const RxUnit& u) { onUnit(u); });
            rx.setLost([this]() {
                if (!tx.active) { return; }
                tx.lost++;
                if (voice && tx.kind == K_VOICE) { voice(tx, nullptr, 9); }
                if (events) { events(tx, EV_UPDATE); }
            });
            rx.setEnd([this]() { endTx(2); });
            rx.setRf([this](uint64_t id, const RfResult& r) {
                if (done.id == id) { done.rf = r; if (events) { events(done, EV_LATE); } }
            });
        }
        void setEvents(EventFn f) { events = std::move(f); }
        void setVoice(VoiceFn f) { voice = std::move(f); }
        void setTone(std::function<void(bool high, const ToneResult&)> f) { rx.setTone(std::move(f)); }
        void setFrequency(double hz) { rx.rf().setFrequency(hz); }
        void process(const std::complex<float>* x, int n) { rx.process(x, n); }
        void reset() {
            endTx(2);
            rx.reset();
            done = Transmission();
        }
        void restart() {
            meter.reset();
            rx.rf().restart();
            tx.meas = fsk4::MeasResult();
            tx.rf = RfResult();
        }
        bool active() const { return tx.active; }
        const Transmission& current() const { return tx; }
        const fsk4::EyeData& eye() const { return meter.eyeData(); }

    private:
        static constexpr int MEAS_MAX_ERRORS = 24;           // of the 384 known bits of a data unit
        static fsk4::MeterCfg config() {
            fsk4::MeterCfg c;
            c.ideal = txFilter;
            c.passHz = 1900.0;                               // flat part of the raised cosine
            c.stopHz = 2900.0;                               // its end (2880 Hz)
            c.first = 0;
            c.last = LDU_SYMS;
            c.periodSamples = LDU_SYMS * SPS;
            c.rateMinFrames = 8;                             // 1.4 s
            return c;
        }

        void onUnit(const RxUnit& u) {
            const double t = (double)u.sample / Receiver::FS;
            const int kind = u.duid == DU_PDU ? K_DATA : u.duid == DU_TSBK ? K_TRUNK : K_VOICE;
            const bool term = u.duid == DU_TERM || u.duid == DU_TERMLC;
            // a header, another network or kind: the next transmission
            if (tx.active && u.nidOk && (u.duid == DU_HDR || u.nac != tx.nac || (!term && kind != tx.kind))) { endTx(3); }
            if (!tx.active) {
                if (term) { return; }                        // only the end, or a repeater idling
                beginTx(t, u, kind);
            }
            uint8_t air[2 * LDU_SYMS], b[2 * LDU_SYMS];
            int nb = 0;
            for (int i = 0; i < u.syms; i++) {
                bitsOf(slice(u.sym[i]), air + 2 * i);
                if (i % STATUS_EVERY == STATUS_EVERY - 1) { tx.statusAll++; tx.statusRpt += air[2 * i + 1]; }
                else { b[nb++] = air[2 * i]; b[nb++] = air[2 * i + 1]; }
            }
            tx.units++;
            tx.levelSum += u.levelDbfs;
            tx.freqSum += u.freqHz;
            tx.devSum += u.unitHz;
            tx.nMeas++;
            tx.endT = t + u.syms / 4800.0;
            lastSym = u.sample + (uint64_t)(u.syms - 1) * SPS;

            int known = 0;                                   // errors in the bits known
            for (int i = 0; i < 48; i++) { const uint8_t s = SYNC_WORD >> (47 - i) & 1; known += s != b[i]; b[i] = s; }
            tx.bitsTotal += 48;
            if (u.nidOk) {
                const uint64_t w = encodeNid(u.nac, u.duid);
                for (int i = 0; i < 64; i++) { const uint8_t s = w >> (63 - i) & 1; known += s != b[NID_AT + i]; b[NID_AT + i] = s; }
                tx.bitsTotal += 64;
            }
            uint8_t info[120];
            bool full = u.nidOk;
            auto word = [&](WordKind k) {
                const int e = decodeWord(k, b, info);
                if (e < 0) { full = false; return false; }
                known += e;
                tx.bitsTotal += wordBits(k);
                return true;
            };
            if (u.duid == DU_HDR) {
                if (word(W_HEADER)) { Header h; h.parse(info); tx.algid = h.algid; tx.kid = h.kid; tx.tgid = h.tgid; }
            }
            else if (u.duid == DU_TERMLC) { if (word(W_TERMLC)) { takeLc(info); } }
            else if (u.duid == DU_LDU1) { if (word(W_LC)) { takeLc(info); } }
            else if (u.duid == DU_LDU2) { if (word(W_ES)) { tx.algid = (int)getBits(info + 72, 8); tx.kid = (int)getBits(info + 80, 16); } }
            if (u.duid == DU_LDU1 || u.duid == DU_LDU2) {
                for (int k = 0; k < 2; k++) {
                    uint32_t v = getBits(b + LSD_AT + 16 * k, 16);
                    const int e = CYC16.nearest(v);
                    if (e > 2) { full = false; continue; }
                    known += e;
                    tx.bitsTotal += 16;
                    putBits(b + LSD_AT + 16 * k, 16, v);
                }
                uint8_t v[9 * 144];
                for (int f = 0; f < 9; f++) { memcpy(v + 144 * f, b + voiceAt(f), 144); }
                tx.voiceFrames += 9;
                if (u.midVar < CQPSK_MID_VAR) { tx.cqpskUnits++; }
                if (voice) {
                    const int e = voice(tx, v, 9);
                    if (e >= 0) { tx.bitErrors += e; tx.bitsTotal += 9 * VOICE_PROT; }
                }
                if (full && known <= MEAS_MAX_ERRORS && u.midVar >= CQPSK_MID_VAR) { measure(u, b, air); }
            }
            tx.bitErrors += known;
            if (term) { endTx(1); return; }
            if (events) { events(tx, EV_UPDATE); }
        }
        void takeLc(const uint8_t* info) {
            LinkControl l;
            l.parse(info);
            if (l.known()) { tx.lc = l; }                    // other formats: the last one stays
        }

        void beginTx(double t, const RxUnit& u, int kind) {
            tx = Transmission();
            tx.id = ++counter;
            tx.active = true;
            tx.kind = kind;
            tx.nac = u.nac;
            tx.startT = tx.endT = t;
            tx.header = u.duid == DU_HDR;
            meter.reset();
            rx.rf().beginTx(tx.id);
            if (tx.header) { rx.rf().requestOn(rx.inputIndexOf((double)u.sample)); }
            if (events) { events(tx, EV_START); }
        }
        void endTx(int reason) {
            if (!tx.active) { return; }
            tx.active = false;
            tx.endReason = reason;
            rx.rf().requestOff(rx.inputIndexOf((double)lastSym));
            done = tx;
            if (events) { events(tx, EV_END); }
        }
        // b: bits of the data unit as sent, air: with the status symbols as received
        void measure(const RxUnit& u, const uint8_t* b, const uint8_t* air) {
            for (int i = 0, k = 0; i < LDU_SYMS; i++) {
                if (i % STATUS_EVERY == STATUS_EVERY - 1) { ideal[i] = symbolOf(air[2 * i], air[2 * i + 1]); }
                else { ideal[i] = symbolOf(b[k], b[k + 1]); k += 2; }
            }
            if (!meter.addFrame(u.wave, u.raw, u.sample, ideal)) { return; }
            tx.meas = meter.result();
            const double s0 = (double)u.sample;
            rx.rf().steady(rx.inputIndexOf(s0), rx.inputIndexOf(s0 + (LDU_SYMS - 1) * SPS), meter.frameCarrier());
            tx.rf = rx.rf().result();
        }

        Receiver rx;
        LduMeter meter;
        Transmission tx, done;
        uint64_t counter = 0, lastSym = 0;
        int ideal[LDU_SYMS];
        EventFn events;
        VoiceFn voice;
    };
}
