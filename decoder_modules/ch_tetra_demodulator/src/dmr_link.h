#pragma once
// DMR transmissions from the bursts of dmr_rx.h (ETSI TS 102 361-1 V2.7.1 and TS 102 361-2
// V2.5.1): link control of voice calls (header, terminator, embedded in the bursts B to E),
// talker alias, control blocks and data headers, bit errors before the correction, and the
// measurements of the transmitter. A base station is one transmitter for both time slots
// and is measured as such, also while idle; mobile stations are measured per transmission.
// No SDR++ dependencies, no vocoder: the voice frames go to a callback. Unit-testable.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "dmr_phy.h"
#include "dmr_rf.h"
#include "dmr_rx.h"
#include "fsk4_meas.h"

namespace dmr {
    constexpr double DEV_OUTER_HZ = 1944.0, DEV_INNER_HZ = 648.0;    // 10.2.2.1
    // transmit frequency error, tables 10.1 and 10.2 (ppm)
    inline double freqTolPpm(bool bs, double hz) {
        if (bs) { return hz < 300e6 ? 2.0 : hz < 600e6 ? 1.0 : hz < 800e6 ? 0.75 : 0.3; }
        return hz < 600e6 ? 2.0 : 1.5;
    }
    // time base clock drift, 10.1.4 (ppm); mobile stations only
    inline double clockTolPpm(int src) { return src == SRC_DM1 || src == SRC_DM2 ? 1.0 : 2.0; }

    enum Kind { K_CONTROL = 0, K_VOICE = 1, K_DATA = 2 };

    struct Transmission {
        uint64_t id = 0;
        bool active = false;
        int src = SRC_BS;
        int slot = 0;                 // 1, 2; 0: cannot be told (mobile station)
        int kind = K_CONTROL;
        int cc = -1;                  // colour code
        bool lcValid = false;
        Lc lc;                        // voice: the last correct link control
        bool encrypted = false;       // privacy bit or PI header
        std::string alias;            // talker alias
        // control and data
        int csbko = -1, csbkFid = 0;  // last control block with a correct CRC
        int dpf = -1;                 // data header: data packet format
        bool addrValid = false, addrGroup = false;
        uint32_t dst = 0, srcId = 0;  // of the control block / data header
        int bursts = 0, lost = 0, voiceBursts = 0;
        long bitErrors = 0, bitsTotal = 0;   // protected bits before the correction
        double levelSum = 0.0, freqSum = 0.0, devSum = 0.0;
        double startT = 0.0, endT = 0.0;     // seconds of input
        int endReason = 0;            // 1 terminator, 2 signal lost, 3 next call
        fsk4::MeasResult meas;
        BurstRf rf;
        double ber() const { return bitsTotal ? (double)bitErrors / (double)bitsTotal : 0.0; }
        double levelDbfs() const { return bursts ? levelSum / bursts : -200.0; }
        double freqHz() const { return bursts ? freqSum / bursts : 0.0; }
        double devHz() const { return bursts ? 3.0 * devSum / bursts : 0.0; }
        // addresses, whatever the kind; false: not known yet
        bool addresses(uint32_t& s, uint32_t& d, bool& group) const {
            if (kind == K_VOICE) { if (!lcValid || !lc.voice()) { return false; } s = lc.src(); d = lc.dst(); group = lc.group(); return true; }
            if (!addrValid) { return false; }
            s = srcId; d = dst; group = addrGroup;
            return true;
        }
    };

    // the transmitter measured last: the base station, or the mobile station
    struct TxMeas {
        bool valid = false;
        int src = SRC_BS, cc = -1;
        uint32_t srcId = 0;           // radio ID, 0: not known (or base station)
        fsk4::MeasResult meas;
        BurstRf rf;
    };

    class Link {
    public:
        enum { EV_START = 0, EV_UPDATE = 1, EV_END = 2 };
        using EventFn = std::function<void(const Transmission&, int kind)>;
        // voice burst: 3 vocoder frames of 72 bits; play: unencrypted with known link
        // control. Returns the bit errors found by the vocoder's own code in the 141
        // protected bits, or -1
        using VoiceFn = std::function<int(const Transmission&, const uint8_t* bits216, bool play)>;
        static constexpr int VOICE_PROT_BITS = 3 * 47;          // Golay (24,12) and (23,12)
        static constexpr double EYE_MAX = 0.40;                 // rms, symbol units
        static constexpr int BS_WINDOW = 2000;                  // bursts, 60 s: then the values of a base station start again

        Link() {
            rx.setBurst([this](const Burst& b) { return onBurst(b); });
            rx.setTrackEnd([this](int id) { endTrack(id); });
            rx.setIdle([this]() { bench.noise(); });
        }
        void setEvents(EventFn f) { events = std::move(f); }
        void setVoice(VoiceFn f) { voice = std::move(f); }
        void setTone(std::function<void(const ToneResult&)> f) { rx.setTone(std::move(f)); }
        void process(const std::complex<float>* x, int n) { bench.push(x, n); rx.process(x, n); }
        void reset() {
            rx.reset();
            bench.resetAll();
            bs.reset();
            last = TxMeas();
        }
        // the values start anew, the transmissions and the receiver noise stay
        void restart() {
            for (auto& t : tracks) { if (t.second.car) { t.second.car->meter.reset(); t.second.car->acc = RfBench::Acc(); } }
            last = TxMeas();
        }
        const TxMeas& measured() const { return last; }
        // eye diagram of the transmitter measured last (nullptr: none on the air)
        const fsk4::EyeData* eye() const { return eyeOf ? &eyeOf->meter.eyeData() : nullptr; }
        bool active() const { return rx.active(); }
        int badBursts = 0;

    private:
        struct Carrier {
            BurstMeter meter;
            RfBench::Acc acc;
            Carrier() : meter(config()) {}
            static fsk4::MeterCfg config() {
                fsk4::MeterCfg c;
                c.alpha = 0.2;
                c.passHz = 2400.0;    // half amplitude of the RRC and more
                c.stopHz = 3400.0;
                c.stopDb = -40.0;
                c.first = 10;         // the first and last symbols lie next to the ramps
                c.last = BURST_SYMS - 10;
                c.periodSamples = SLOT_SYMS * RX_SPS;
                c.rateMinFrames = 34; // 1 s of one slot (2 s of a mobile station)
                return c;
            }
        };
        struct Track {
            std::shared_ptr<Carrier> car;
            Transmission tx;
            Alias alias;
            int slotVote = 0;         // > 0 channel 1, < 0 channel 2
            uint8_t emb[128] = {};
            int embHave = 0;
            bool lcHeader = false;    // link control from the header (not only embedded)
            int cc = -1;
        };

        bool onBurst(const Burst& b) {
            if (b.lost) {
                auto it = tracks.find(b.track);
                if (it != tracks.end() && it->second.tx.active) { it->second.tx.lost++; }
                return false;
            }
            const double t = b.pos / Receiver::FS;
            // ---- what kind of burst, and is it one? ----
            SlotType st;
            Emb em;
            int err = 0, bits = 0;
            if (b.voiceIdx < 0) {
                st = slotType(b.bits);
                if (st.errors > 3) { badBursts++; return false; }
                err += st.errors; bits += 20;
            }
            else if (b.voiceIdx > 0 && b.sync == 0) {
                em = emb(b.bits);
                if (em.errors > 2 || b.eyeErr > 0.55f) { return false; }
                err += em.errors; bits += 16;
            }
            else if (b.eyeErr > 0.55f) { return false; }
            Track& k = tracks[b.track];
            if (!k.car) {
                if (b.src == SRC_BS) {
                    if (!bs) { bs = std::make_shared<Carrier>(); }
                    k.car = bs;
                }
                else { k.car = std::make_shared<Carrier>(); }
            }
            if (b.sync) {
                const uint64_t w = b.sync == 1 ? SYNC_VOICE[b.src] : SYNC_DATA[b.src];
                for (int i = 0; i < 48; i++) { err += b.bits[108 + i] != (w >> (47 - i) & 1); }
                bits += 48;
            }
            if (b.voiceIdx < 0) { k.cc = st.cc; } else if (b.sync == 0) { k.cc = em.cc; }
            int slot = b.src == SRC_DM1 ? 1 : b.src == SRC_DM2 ? 2 : 0;
            if (b.src == SRC_BS) {
                // CACH in front of the burst: TDMA channel (9.1.4)
                const Tact ta = tact(b.cach);
                if (ta.ok) { k.slotVote = std::clamp(k.slotVote + (ta.errors ? 1 : 2) * (ta.tc ? -1 : 1), -20, 20); }
                slot = k.slotVote > 0 ? 1 : k.slotVote < 0 ? 2 : 0;
            }

            // ---- contents ----
            if (b.voiceIdx >= 0) {
                if (!k.tx.active || k.tx.kind != K_VOICE) { begin(k, b, t, K_VOICE); }
                k.tx.slot = slot;
                embedded(k, b);
                uint8_t v[216];
                memcpy(v, b.bits, 108);
                memcpy(v + 108, b.bits + 156, 108);
                k.tx.voiceBursts++;
                if (voice) {
                    const int e = voice(k.tx, v, k.tx.lcValid && !k.tx.encrypted);
                    if (e >= 0) { err += e; bits += VOICE_PROT_BITS; }
                }
                account(k, b, t, err, bits);
                measure(k, b, err, bits);
                if (events) { events(k.tx, EV_UPDATE); }
                return true;
            }
            uint8_t coded[196], info[96];
            memcpy(coded, b.bits, 98);
            memcpy(coded + 98, b.bits + 166, 98);
            bool ok = true;
            if (st.dt != DT_R34 && st.dt != DT_R1 && st.dt < 12) {   // the other types are coded in BPTC(196,96)
                int e = 0;
                ok = bptcDecode(coded, info, e);
                if (ok) { err += e; bits += 195; }
            }
            bool end = false;
            switch (st.dt) {
            case DT_VLC: {
                Lc lc;
                if (!ok || !fullLc(info, MASK_VLC, lc)) { break; }
                if (k.tx.active && (k.tx.kind != K_VOICE || k.tx.voiceBursts > 0)) { finish(k, 3); }
                if (!k.tx.active) { begin(k, b, t, K_VOICE); }
                setLc(k, lc);
                break;
            }
            case DT_PI:
                if (!ok || !crcOk(info, MASK_PI)) { break; }
                if (!k.tx.active || k.tx.kind != K_VOICE) { begin(k, b, t, K_VOICE); }
                k.tx.encrypted = true;
                break;
            case DT_TLC: {
                Lc lc;
                if (!ok || !fullLc(info, MASK_TLC, lc)) { break; }
                if (k.tx.active) { setLc(k, lc); end = true; }
                break;
            }
            case DT_CSBK:
                if (!ok || !crcOk(info, MASK_CSBK)) { break; }
                // control blocks of a base station (beacon, activation) are no transmission
                if (b.src == SRC_BS) { if (k.tx.active) { finish(k, 2); } break; }
                if (!k.tx.active || k.tx.kind == K_VOICE) { finish(k, 3); begin(k, b, t, K_CONTROL); }
                k.tx.csbko = (int)takeBits(info + 2, 6);
                k.tx.csbkFid = (int)takeBits(info + 8, 8);
                if (k.tx.csbkFid == 0 || k.tx.csbkFid == 0x10) {
                    k.tx.dst = takeBits(info + 32, 24);
                    k.tx.srcId = takeBits(info + 56, 24);
                    k.tx.addrGroup = k.tx.csbko == 0x3D && info[17];
                    k.tx.addrValid = k.tx.csbkFid == 0 && k.tx.csbko != 0x07;
                }
                break;
            case DT_DATAH:
                if (!ok || !crcOk(info, MASK_DATAH)) { break; }
                if (!k.tx.active || k.tx.kind == K_VOICE) { finish(k, 3); begin(k, b, t, K_DATA); }
                k.tx.kind = K_DATA;
                if (takeBits(info + 4, 4) == 15) { break; }     // proprietary header: no addresses
                k.tx.dpf = (int)takeBits(info + 4, 4);
                k.tx.addrGroup = info[0];
                k.tx.dst = takeBits(info + 16, 24);
                k.tx.srcId = takeBits(info + 40, 24);
                k.tx.addrValid = true;
                break;
            case DT_IDLE:
                if (k.tx.active) { finish(k, 2); }
                break;
            default: break;
            }
            k.tx.slot = slot;
            if (k.tx.active) { account(k, b, t, err, bits); }
            measure(k, b, err, ok ? bits : 0);
            if (k.tx.active) {
                if (events) { events(k.tx, EV_UPDATE); }
                if (end) { finish(k, 1); }
            }
            return true;
        }
        static bool crcOk(const uint8_t* info, uint16_t mask) { return (uint16_t)(takeBits(info + 80, 16) ^ mask) == crcCcitt(info, 80); }

        void begin(Track& k, const Burst& b, double t, int kind) {
            if (k.tx.active) { finish(k, 3); }
            k.tx = Transmission();
            k.tx.id = ++txCount;
            k.tx.active = true;
            k.tx.src = b.src;
            k.tx.kind = kind;
            k.tx.cc = k.cc;
            k.tx.startT = k.tx.endT = t;
            k.alias.reset();
            k.embHave = 0;
            if (events) { events(k.tx, EV_START); }
        }
        void finish(Track& k, int reason) {
            if (!k.tx.active) { return; }
            k.tx.active = false;
            k.tx.endReason = reason;
            if (events) { events(k.tx, EV_END); }
        }
        void endTrack(int id) {
            auto it = tracks.find(id);
            if (it == tracks.end()) { return; }
            finish(it->second, 2);
            if (eyeOf == it->second.car) { eyeOf.reset(); }
            tracks.erase(it);
            // the last slot of the base station gone
            if (bs && bs.use_count() == 1) { bs.reset(); }
        }
        void account(Track& k, const Burst& b, double t, int err, int bits) {
            Transmission& x = k.tx;
            if (k.cc >= 0) { x.cc = k.cc; }
            x.bursts++;
            x.bitErrors += err;
            x.bitsTotal += bits;
            x.levelSum += b.levelDbfs;
            x.freqSum += b.carrierHz;
            x.devSum += b.unitHz;
            x.endT = t;
        }
        void setLc(Track& k, const Lc& lc) {
            if (lc.voice()) {
                k.tx.lc = lc;
                k.tx.lcValid = true;
                // manufacturers use the privacy bit of the standard service options as well
                if (lc.privacy()) { k.tx.encrypted = true; }
            }
            else if (k.alias.add(lc)) { k.tx.alias = k.alias.text(); }
        }
        // link control in the bursts B to E
        void embedded(Track& k, const Burst& b) {
            if (b.voiceIdx < 1 || b.voiceIdx > 4 || b.sync != 0) { if (b.voiceIdx == 0) { k.embHave = 0; } return; }
            memcpy(k.emb + 32 * (b.voiceIdx - 1), b.bits + 116, 32);
            k.embHave |= 1 << (b.voiceIdx - 1);
            if (b.voiceIdx != 4 || k.embHave != 15) { return; }
            k.embHave = 0;
            uint8_t l[72];
            int e = 0;
            if (!embLcDecode(k.emb, l, e)) { return; }
            Lc lc;
            lc.fromBits(l);
            setLc(k, lc);
        }
        // the decided symbols serve as the ideal ones: only bursts almost without errors
        void measure(Track& k, const Burst& b, int err, int bits) {
            if (bits < 16 || err * 50 > bits || b.eyeErr > EYE_MAX) { return; }
            Carrier& c = *k.car;
            if (b.src == SRC_BS && c.meter.result().nFrames >= BS_WINDOW) { c.meter.reset(); c.acc = RfBench::Acc(); }
            if (!c.meter.addFrame(b.wave, b.raw, (uint64_t)std::llround(b.pos), b.ideal)) { return; }
            bench.add(c.acc, 3.0 * (b.pos - rx.rrcDelay()) + 2.0 - 72.0, b.carrierHz, b.src != SRC_BS);
            RfBench::addCourse(c.acc, b.symErrHz);
            eyeOf = k.car;
            last.valid = true;
            last.src = b.src;
            last.cc = k.cc;
            uint32_t s = 0, d = 0;
            bool g;
            last.srcId = b.src != SRC_BS && k.tx.addresses(s, d, g) ? s : 0;
            last.meas = c.meter.result();
            last.rf = c.acc.r;
            if (b.src != SRC_BS) { k.tx.meas = last.meas; k.tx.rf = last.rf; }
        }

        Receiver rx;
        RfBench bench;
        std::map<int, Track> tracks;
        std::shared_ptr<Carrier> bs, eyeOf;
        TxMeas last;
        uint64_t txCount = 0;
        EventFn events;
        VoiceFn voice;
    };
}
