#pragma once
// C4FM (System Fusion) transmissions and transmitter measurements from the frames of
// ysf_rx.h, Yaesu Amateur Radio Digital Standards 1.02: header, communication and terminator
// channel, FICH (table 4-1), call sign data (table 4-2) in all four data types, speech
// frames to a callback (no vocoder here). Measured on frames with a correct FICH: the ideal
// symbols are the frame sync, the re-encoded FICH and data channels and, for speech and
// data without a check, the symbol decisions.
//  - deviation of the symbol levels (table 3-1: 2700 / 900 Hz wide, 1350 / 450 Hz narrow)
//  - modulation accuracy (3.3 (9): 10 % or less): the standard does not say how it is
//    measured; here the rms deviation of the symbol centres in % of the outer deviation
//  - largest deviation (3.3 (8): less than +-4950 Hz): not judged, an ideal transmitter with
//    the filter of 3.2 (3) reaches about 5080 Hz
//  - symbol rate (3.3 (7): +-5 ppm), carrier, transmit filter, adjacent channel, transients
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include "ysf_phy.h"
#include "ysf_rx.h"

namespace ysf {
    constexpr double RATE_TOL_PPM = 5.0;                 // 3.3 (7)
    constexpr double DEV_MAX_HZ = 4950.0;                // 3.3 (8)
    constexpr double DEV_IDEAL_PEAK = 5080.0 / 2700.0;   // peak of ideal C4FM / outer deviation (simulated, random data)
    constexpr double MOD_ACC_PCT = 10.0;                 // 3.3 (9)
    constexpr double ACP_IDEAL_WIDE = -49.0, ACP_IDEAL_NARROW = -74.0;   // dBc at 12.5 kHz (simulated)
    // frequency error, EN 300 113 V3.1.1 table 2 for 12.5 kHz (Hz); 0: no value there
    inline double freqTolHz(bool base, double hz) {
        if (hz < 47e6) { return 600.0; }
        if (hz <= 137e6) { return 1000.0; }
        if (hz <= 500e6) { return base ? 1000.0 : 1500.0; }
        return 0.0;
    }

    enum VoiceKind { V_AMBE72 = 0, V_AMBE49 = 1, V_IMBE144 = 2 };
    inline int voiceBits(VoiceKind k) { return k == V_AMBE72 ? 72 : k == V_AMBE49 ? 49 : 144; }

    struct Transmission {
        uint64_t id = 0;
        bool active = false;
        bool header = false;          // received from its header channel on
        Fich fich;                    // of the last frame
        Csd csd;
        int frames = 0, lost = 0, voiceFrames = 0, dataBytes = 0;
        long bitErrors = 0, bitsTotal = 0;   // protected bits before the correction
        double levelSum = 0.0, freqSum = 0.0, devSum = 0.0;
        int nMeas = 0;
        double startT = 0.0, endT = 0.0;     // seconds of input
        int endReason = 0;            // 1 terminator, 2 signal lost, 3 next transmission
        fsk4::MeasResult meas;
        fsk4::RfResult rf;
        double peakPos = 0.0, peakNeg = 0.0, peakNoise = 0.0;   // largest over the transmission (Hz)
        int peakFrames = 0, peakOver = 0;    // frames, those above 4950 Hz
        double peak() const { return (std::max)(peakPos, peakNeg); }
        double ber() const { return bitsTotal ? (double)bitErrors / (double)bitsTotal : 0.0; }
        double levelDbfs() const { return nMeas ? levelSum / nMeas : -200.0; }
        double freqHz() const { return nMeas ? freqSum / nMeas : 0.0; }
        double devHz() const { return nMeas ? 3.0 * devSum / nMeas : 0.0; }
        // source: call sign, in the radio ID mode the ID; empty: not known yet
        std::string source() const {
            if (fich.cm() == 1 && csd.have[0]) { return csd.dest.size() > 5 ? csd.dest.substr(5) : csd.src; }
            return csd.src;
        }
        // destination; "*": group / CQ
        std::string destination() const {
            if (!csd.have[0]) { return ""; }
            if (fich.cm() == 0 || csd.dest.empty() || csd.dest[0] == '*') { return "*"; }
            return fich.cm() == 1 ? csd.dest.substr(0, 5) : csd.dest;
        }
    };

    class Link {
    public:
        enum { EV_START = 0, EV_UPDATE = 1, EV_END = 2, EV_LATE = 3 };   // EV_LATE: switching off analysed after the end
        using EventFn = std::function<void(const Transmission&, int kind)>;
        // count vocoder frames of voiceBits(kind) bits, 20 ms each; bits == nullptr: lost. Returns
        // the bit errors found by the code of the vocoder, or -1
        using VoiceFn = std::function<int(const Transmission&, VoiceKind kind, const uint8_t* bits, int count)>;

        Link() : meter(config()) {
            rx.setCallback([this](const RxFrame& f) { onFrame(f); });
            rx.setRfCallback([this](uint64_t id, const fsk4::RfResult& r) {
                if (done.id == id) { done.rf = r; if (events) { events(done, EV_LATE); } }
            });
        }
        void setEvents(EventFn f) { events = std::move(f); }
        void setVoice(VoiceFn f) { voice = std::move(f); }
        void process(const std::complex<float>* x, int n) { rx.process(x, n); }
        void reset() {
            endTx(2);
            rx.reset();
            done = Transmission();
        }
        // the values start anew
        void restart() {
            meter.reset();
            tx.meas = fsk4::MeasResult();
            tx.peakPos = tx.peakNeg = tx.peakNoise = 0.0;
            tx.peakFrames = tx.peakOver = 0;
        }
        bool active() const { return tx.active; }
        const Transmission& current() const { return tx; }
        const fsk4::EyeData& eye() const { return meter.eyeData(); }

        // vocoder bits protected per frame: Golay (24,12) and (23,12); four Golay (23,12) and
        // three Hamming (15,11)
        static int protBits(VoiceKind k) { return k == V_AMBE72 ? 47 : k == V_IMBE144 ? 4 * 23 + 3 * 15 : 0; }

    private:
        static constexpr int MEAS_MAX_ERRORS = 12;       // of the 200 bits of the FICH
        static fsk4::MeterCfg config() {
            fsk4::MeterCfg c;
            c.alpha = 0.2;
            c.passHz = 1900.0;                           // flat part of the RRC
            c.stopHz = 2900.0;                           // its end (2.88 kHz)
            c.first = 0;
            c.last = FRAME_SYMS;
            c.periodSamples = FRAME_LEN;
            c.rateMinFrames = 10;                        // 1 s
            return c;
        }

        void onFrame(const RxFrame& f) {
            if (!f.valid) {
                if (!tx.active) { return; }
                lostFrame();
                if (!rx.isLocked()) { endTx(2); }
                return;
            }
            float soft[FRAME_BITS];
            uint8_t hard[FRAME_BITS];
            for (int i = 0; i < FRAME_SYMS; i++) { softOf(f.sym[i], soft + 2 * i); bitsOf(slice(f.sym[i]), hard + 2 * i); }
            Fich fi;
            if (!decodeFich(soft + 40, fi)) {
                if (!tx.active) { return; }
                // the FICH not readable: speech goes on with the data type of the frame before;
                // the end is told by the terminator or by missing frame syncs
                badFich++;
                if (badFich >= 10) { rx.finish(); endTx(2); return; }
                rx.confirm(f);
                addErrors(tx.fich, hard, nullptr);
                payload(tx.fich, soft, hard, false);
                tx.lost++;
                if (events) { events(tx, EV_UPDATE); }
                return;
            }
            badFich = 0;
            const double t = (double)f.sample / Receiver::FS;
            // a header after other frames belongs to the next transmission
            if (tx.active && fi.fi() == FI_HEADER && tx.fich.fi() != FI_HEADER) { endTx(3); }
            if (!tx.active) {
                if (fi.fi() == FI_TERM) { rx.finish(); return; }   // only the end was received
                beginTx(t, fi, f);
            }
            tx.fich = fi;
            tx.frames++;
            tx.levelSum += f.levelDbfs;
            tx.freqSum += f.freqHz;
            tx.devSum += f.unitHz;
            tx.nMeas++;
            tx.endT = t + 0.1;
            lastSym = f.sample + (uint64_t)(FRAME_SYMS - 1) * SPS;
            const int e = addErrors(fi, hard, hard);
            payload(fi, soft, hard, true);
            if (e <= MEAS_MAX_ERRORS) { measure(f, hard); }
            if (fi.fi() == FI_TERM) { rx.finish(); endTx(1); return; }
            rx.confirm(f);
            if (events) { events(tx, EV_UPDATE); }
        }

        void beginTx(double t, const Fich& fi, const RxFrame& f) {
            tx = Transmission();
            tx.id = ++counter;
            tx.active = true;
            tx.startT = tx.endT = t;
            tx.fich = fi;
            tx.header = fi.fi() == FI_HEADER;
            meter.reset();
            rx.rf().beginTx(tx.id);
            // switching on: searched backwards from the frame sync of the header
            if (tx.header) { rx.rf().requestOn(rx.inputIndexOf((double)f.sample)); }
            if (events) { events(tx, EV_START); }
        }
        void endTx(int reason) {
            if (!tx.active) { return; }
            tx.active = false;
            tx.endReason = reason;
            if (tx.nMeas > 0) { rx.rf().requestOff(rx.inputIndexOf((double)lastSym)); }
            done = tx;
            badFich = 0;
            if (events) { events(tx, EV_END); }
        }
        void lostFrame() {
            tx.lost++;
            if (voice && tx.fich.fi() == FI_COMM && tx.fich.dt() != DT_DATA) { voice(tx, V_AMBE49, nullptr, 5); }
            if (events) { events(tx, EV_UPDATE); }
        }

        // errors in the frame sync and the FICH; fix: these bits are replaced by the sent ones.
        // Returns the errors of the FICH
        int addErrors(const Fich& fi, const uint8_t* hard, uint8_t* fix) {
            int es = 0, ef = 0;
            uint8_t s[40], c[200];
            for (int i = 0; i < 40; i++) { s[i] = SYNC_WORD >> (39 - i) & 1; es += s[i] != hard[i]; }
            tx.bitErrors += es;
            tx.bitsTotal += 40;
            if (!fix) { return 0; }
            encodeFich(fi, c);
            for (int i = 0; i < 200; i++) { ef += c[i] != hard[40 + i]; }
            tx.bitErrors += ef;
            tx.bitsTotal += 200;
            memcpy(fix, s, 40);
            memcpy(fix + 40, c, 200);
            return ef;
        }

        // data channel unit in pieces of 'piece' bits every 'step' bits from payload bit 'at'
        bool unit(const float* soft, uint8_t* hard, int at, int piece, int step, int bytes, uint8_t* out) {
            const int total = 2 * (bytes * 8 + 20), base = PAYLOAD_AT + at;
            float s[360];
            uint8_t a[360];
            auto pos = [&](int i) { return base + i / piece * step + i % piece; };
            for (int i = 0; i < total; i++) { s[i] = soft[pos(i)]; }
            if (!decodeDch(s, bytes, out)) { return false; }
            encodeDch(out, bytes, a);
            for (int i = 0; i < total; i++) {
                const int p = pos(i);
                tx.bitErrors += a[i] != hard[p];
                hard[p] = a[i];
            }
            tx.bitsTotal += total;
            return true;
        }
        void csd20(int k, const uint8_t* d) { tx.csd.unit(2 * k, d); tx.csd.unit(2 * k + 1, d + 10); }

        // payload of 720 bits; hard bits of data channels with a correct CRC are replaced by the
        // sent ones. known: the FICH is that of this frame
        void payload(const Fich& fi, const float* soft, uint8_t* hard, bool known) {
            uint8_t d[20];
            if (fi.fi() == FI_HEADER || fi.fi() == FI_TERM) {
                if (!known) { return; }
                for (int k = 0; k < 2; k++) { if (unit(soft, hard, 72 * k, 72, 144, 20, d)) { csd20(k, d); } }
                return;
            }
            if (fi.fi() != FI_COMM) { return; }          // test channel: contents not defined
            const uint8_t* p = hard + PAYLOAD_AT;
            const int fn = fi.fn();
            switch (fi.dt()) {
            case DT_VD1: {
                if (known && unit(soft, hard, 0, 72, 144, 20, d)) { if (fn < 3) { csd20(fn, d); } else { tx.dataBytes += 20; } }
                uint8_t v[5 * 72];
                for (int i = 0; i < 5; i++) { memcpy(v + 72 * i, p + 144 * i + 72, 72); }
                speech(V_AMBE72, v, 5);
                break;
            }
            case DT_VD2: {
                if (known && unit(soft, hard, 0, 40, 144, 10, d)) { if (fn < 6) { tx.csd.unit(fn, d); } else { tx.dataBytes += 10; } }
                uint8_t v[5 * 49];
                for (int i = 0; i < 5; i++) {
                    tx.bitErrors += decodeVch2(p + 144 * i + 40, v + 49 * i);
                    tx.bitsTotal += VCH2_PROT_BITS;
                }
                speech(V_AMBE49, v, 5);
                break;
            }
            case DT_VOICE:
                if (fi.ft() == 1 && fn == 0) {
                    // sub header: call sign data 3, 72 reserved bits, 2 speech frames
                    if (known && unit(soft, hard, 0, 360, 360, 20, d)) { csd20(2, d); }
                    // seen from a FTM-400D: these two frames hold no valid speech, so their
                    // errors do not count
                    speech(V_IMBE144, p + 432, 2, false);
                }
                else { speech(V_IMBE144, p, 5); }
                break;
            default:                                     // data FR mode
                if (!known) { break; }
                for (int k = 0; k < 2; k++) {
                    const int nr = 2 * fn + k;
                    if (unit(soft, hard, 72 * k, 72, 144, 20, d)) { if (nr < 3) { csd20(nr, d); } else { tx.dataBytes += 20; } }
                }
                break;
            }
        }
        void speech(VoiceKind k, const uint8_t* bits, int count, bool countErrors = true) {
            tx.voiceFrames += count;
            if (!voice) { return; }
            const int e = voice(tx, k, bits, count);
            if (countErrors && e >= 0 && protBits(k) > 0) { tx.bitErrors += e; tx.bitsTotal += (long)count * protBits(k); }
        }

        void measure(const RxFrame& f, const uint8_t* bits) {
            int ideal[FRAME_SYMS];
            for (int i = 0; i < FRAME_SYMS; i++) { ideal[i] = symbolOf(bits[2 * i], bits[2 * i + 1]); }
            if (!meter.addFrame(f.wave, f.raw, f.sample, ideal)) { return; }
            tx.meas = meter.result();
            const double s0 = (double)f.sample;
            rx.rf().steady(rx.inputIndexOf(s0), rx.inputIndexOf(s0 + (FRAME_SYMS - 1) * SPS), f.freqHz);
            tx.rf = rx.rf().result();
            tx.peakPos = (std::max)(tx.peakPos, (double)f.peakPos);
            tx.peakNeg = (std::max)(tx.peakNeg, (double)f.peakNeg);
            tx.peakNoise = (std::max)(tx.peakNoise, (double)f.peakNoise);
            tx.peakFrames++;
            if ((std::max)(f.peakPos, f.peakNeg) >= DEV_MAX_HZ) { tx.peakOver++; }
        }

        Receiver rx;
        Meter480 meter;
        Transmission tx, done;
        uint64_t counter = 0, lastSym = 0;
        int badFich = 0;
        EventFn events;
        VoiceFn voice;
    };
}
