#pragma once
// M17 link layer state (M17 Protocol Specification 2.2.0): frames from m17_rx.h
// -> transmissions. Stream end (2.8: end bit of the frame number, new LSF, or 6
// frame periods without a stream sync burst), late joining from the LICH (2.8.2),
// which streams may be played (3.1.2: data type Voice or Voice+Data and a
// supported encryption, here only "none"; Voice+Data: only the first 64 bits are
// Codec 2 at 1600 bit/s), lost frames (3.2.4: substitute audio is never passed
// on as a received frame, a stream never starts from an undecodable frame) and
// META text / GNSS, packet mode (2.9: single packet from up to 33 frames, CRC;
// 3.3.2: data type specifier, SMS text) and BERT mode (2.10, Appendix G). No SDR++ dependencies, no codec: speech payloads go to a
// callback. Unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>
#include "m17_phy.h"
#include "m17_rx.h"
#include "m17_meas.h"

namespace m17 {
    // per-stream statistics and contents shown by the GUI
    struct Transmission {
        uint64_t id = 0;              // running number
        bool active = false;
        bool lsfFromLich = false;     // LSF only from the LICH (late join, no LSF frame received)
        bool lsfValid = false;
        Lsf lsf;
        bool packet = false;          // packet mode (2.9)
        bool pktComplete = false;     // last packet frame (EOF) received
        bool pktGap = false;          // a packet frame missing or not decodable
        bool pktCrcOk = false;        // CRC of the single packet correct (2.9)
        bool pktDiscarded = false;    // encryption type set: contents not shown (3.1.2)
        bool pktTypeValid = false;
        uint32_t pktType = 0;         // data type specifier / protocol (3.3.2, Table 3.20)
        int pktBytes = 0;             // application packet data incl. the data type specifier
        std::string pktData;          // payload after the data type specifier
        std::string pktText;          // SMS (0x05): text up to the terminating null byte
        int frames = 0;               // stream frames decoded
        int lost = 0;                 // stream frames missing or not decodable (by frame number / timeout)
        int fecFail = 0;              // frames with a sync burst whose contents could not be decoded
        long bitErrors = 0, bitsTotal = 0;   // channel bit errors before FEC (re-encoded decisions)
        int lichErr = 0;              // LICH words not decodable
        int metaTypeChanges = 0;      // META type changes during the stream (round robin, 3.2.2)
        int lsdMismatch = 0;          // LSD from the LICH with other DST / SRC / TYPE (ignored)
        uint16_t lastFn = 0;
        bool endSeen = false;         // last frame (end bit) received
        bool eotSeen = false;         // end of transmission marker
        int endReason = 0;            // 0 running, 1 end bit, 2 EoT, 3 timeout, 4 new LSF
        bool playable = false;        // 3.1.2
        int codecRate = 0;            // 3200 or 1600
        std::string text;             // META text (complete or partial)
        bool textComplete = false;
        bool gnssValid = false;
        Gnss gnss;
        bool extCallValid = false;
        std::string extCall1, extCall2;
        double devSum = 0.0, freqSum = 0.0, levelSum = 0.0;
        int nMeas = 0;
        double startT = 0.0, endT = 0.0;   // seconds of input
        MeasResult meas;              // transmitter measurements (m17_meas.h)
        // preamble (1.4.1, 2.4): only for a transmission received from its start
        bool preValid = false;
        int preSyms = 0;              // alternating outer symbols (at least 192 = 40 ms)
        bool preLastOk = false;       // last symbol opposite to the first sync symbol (Table 2.3)
        double preDevHz = 0.0;        // peak deviation of the preamble symbols (2400 Hz +-5 %)
        // end of transmission marker (1.4.5): looked for after the last frame
        bool eotChecked = false;
        int eotSyms = 0;              // symbols found in a row (192 complete, 0 missing)
        RfResult rf;                  // adjacent channel power and transients (fsk4_rf.h)
        bool bert = false;            // BERT mode (2.10)
        bool bertSynced = false;      // PRBS9 receiver synchronised (G.2.1)
        long bertBits = 0, bertErrors = 0;   // counted after the FEC (G.2.2)
        int bertResyncs = 0;          // synchronisation lost and started anew (G.2.3)
        double bertBer() const { return bertBits ? (double)bertErrors / (double)bertBits : 0.0; }
        double devPerUnit() const { return nMeas ? devSum / nMeas : 0.0; }
        double freqHz() const { return nMeas ? freqSum / nMeas : 0.0; }
        double levelDbfs() const { return nMeas ? levelSum / nMeas : -200.0; }
        double ber() const { return bitsTotal ? (double)bitErrors / (double)bitsTotal : 0.0; }
    };

    class Link {
    public:
        // speech payload: 16 bytes of a stream frame, rate 3200 (2 x 8 bytes) or 1600 (first 8 bytes);
        // payload == nullptr: a lost frame (substitute audio for 40 ms)
        using VoiceFn = std::function<void(const uint8_t* payload, int rate)>;
        using EventFn = std::function<void(const Transmission&, int kind)>;   // 0 start, 1 update, 2 end
        // EV_LATE: a finished transmission got results afterwards (end of transmission
        // marker, switching off); identified by its id
        enum { EV_START = 0, EV_UPDATE = 1, EV_END = 2, EV_LATE = 3 };

        void setVoice(VoiceFn f) { voice = std::move(f); }
        void setEvents(EventFn f) { events = std::move(f); }
        void reset() {
            if (tx.active) { endTx(3); }
            lich.fill(LichSlot());
        }
        const Transmission& current() const { return tx; }
        const EyeData& eye() const { return meter.eyeData(); }
        // last LSF frame seen (also packet mode / not followed by a stream)
        int lsfOk = 0, lsfBad = 0, streamFrames = 0, eots = 0;

        // one frame from the receiver; returns the frame type that is expected next
        // (for Receiver::confirm) or FT_NONE if the frame is not accepted
        FrameType onFrame(const RxFrame& f, Receiver& rx) {
            rxp = &rx;
            double t = (double)f.sample / Receiver::FS;
            switch (f.type) {
            case FT_LSF: {
                LsfResult r = decodeLsfFrame(f.soft);
                if (!r.ok) { lsfBad++; return FT_NONE; }
                lsfOk++;
                if (tx.active) { endTx(4); }   // a new LSF ends the stream (2.8)
                beginTx(r.lsf, false, t);
                startedBy(f);
                addMeas(f);
                tx.bitErrors += r.bitErrors;
                tx.bitsTotal += 368;
                if (r.bitErrors <= MEAS_MAX_ERRORS) { measure(f, SYNC_LSF, encodeLsfFrame(r.lsf.raw)); }
                if (events) { events(tx, EV_UPDATE); }
                FrameType next = r.lsf.stream ? FT_STREAM : FT_PACKET;
                if (!r.lsf.stream) { tx.packet = true; }
                rx.confirm(f, next);
                return next;
            }
            case FT_STREAM: {
                StreamResult s = decodeStreamFrame(f.soft);
                // a frame counts as received when its sync burst is detected (2.8)
                bool good = s.fec && s.bitErrors < 60;
                if (!tx.active) {
                    // late join: only from a frame that decodes (3.2.4) with few channel errors
                    // (random noise passes the Viterbi decoder too), LSF from the LICH later
                    if (!clean(s)) { return FT_NONE; }
                    joinTx(s, t);
                }
                lastStreamT = t;
                if (!good) {
                    tx.fecFail++;
                    tx.lost++;
                    lostSince++;
                    if (voice && tx.playable) { voice(nullptr, tx.codecRate); }
                    rx.confirm(f, FT_STREAM, false);
                    if (events) { events(tx, EV_UPDATE); }
                    if (!rx.isLocked()) { endTx(3); return FT_NONE; }   // 240 ms without a burst
                    return FT_STREAM;
                }
                // frame number (15 bits) against the last one: Codec 2 data has no check
                // of its own, so a frame whose number does not fit (residual errors after
                // the Viterbi decoder) counts as not decodable
                uint16_t fn = s.fn & 0x7FFF;
                int gap = (int)((fn - tx.lastFn) & 0x7FFF) - 1;
                // signed stream: the authentication frame and the signature (frame numbers 7FFB
                // to 7FFF) follow the last frame with contents, whatever its number was
                const bool sig = tx.lsfValid && tx.lsf.signedStream && fn >= SIG_FN;
                if (sig && tx.lastFn < SIG_FN && s.bitErrors <= MEAS_MAX_ERRORS) {
                    gap = (std::min)(fn - SIG_FN, rx.missedFrames() + lostSince);
                }
                // fits the frame before the last one: the number of the last one was wrong
                if (tx.frames > 1 && gap > rx.missedFrames() + lostSince && !sig && clean(s)
                    && fn == ((prevFn + (int)std::llround((double)(f.sample - prevSample) / (FRAME_SYMS * RX_SPS))) & 0x7FFF)) { gap = lostSince; }
                // frames that do not fit but follow each other: another stream, its LSF was not received
                if (tx.frames > 0 && gap > rx.missedFrames() + lostSince && !sig && fn < SIG_FN && clean(s)) {
                    otherRun = otherRun > 0 && fn == ((otherFn + 1) & 0x7FFF) ? otherRun + 1 : 1;
                    otherFn = fn;
                    if (otherRun >= OTHER_FRAMES) {
                        tx.lost -= otherRun - 1;
                        tx.fecFail -= otherRun - 1;
                        endTx(4);
                        joinTx(s, t);
                        gap = 0;
                    }
                }
                if (tx.frames > 0 && (gap < 0 || gap > 63 || gap > rx.missedFrames() + lostSince)) {
                    tx.fecFail++;
                    tx.lost++;
                    lostSince++;
                    if (voice && tx.playable) { voice(nullptr, tx.codecRate); }
                    rx.confirm(f, FT_STREAM, false);
                    if (events) { events(tx, EV_UPDATE); }
                    if (!rx.isLocked()) { endTx(3); return FT_NONE; }   // 240 ms without a burst
                    return FT_STREAM;
                }
                streamFrames++;
                addMeas(f);
                tx.bitErrors += s.bitErrors;
                tx.bitsTotal += 272;
                if (!s.lichOk) { tx.lichErr++; }
                else {
                    addLich(s);
                    if (s.bitErrors <= MEAS_MAX_ERRORS) { measure(f, SYNC_STREAM, encodeStreamFrame(s.lich, s.fn, s.payload)); }
                }
                if (tx.frames > 0 && gap > lostSince) {
                    // frames neither received nor counted yet (no sync burst found)
                    int add = gap - lostSince;
                    tx.lost += add;
                    if (voice && tx.playable) { for (int i = 0; i < add; i++) { voice(nullptr, tx.codecRate); } }
                }
                lostSince = 0;
                otherRun = 0;
                prevFn = tx.lastFn;
                prevSample = lastSample;
                lastSample = f.sample;
                tx.lastFn = fn;
                tx.frames++;
                if (voice && tx.playable && !sig) {
                    if (tx.codecRate == 1600) { voice(s.payload, 1600); }   // Voice+Data: first 64 bits only
                    else { voice(s.payload, 3200); }
                }
                if (s.fn & 0x8000) {   // last frame (2.8)
                    tx.endSeen = true;
                    endTx(1);
                    rx.unlock();
                    return FT_NONE;
                }
                if (events) { events(tx, EV_UPDATE); }
                rx.confirm(f, FT_STREAM);
                return FT_STREAM;
            }
            case FT_BERT: {
                BertResult b = decodeBertFrame(f.soft);
                if (!tx.active || !tx.bert) {
                    // BERT mode starts with a BERT frame (2.10); only from a frame with few errors
                    if (!b.fec || b.bitErrors > JOIN_MAX_ERRORS) { return FT_NONE; }
                    if (tx.active) { endTx(4); }
                    Lsf none;
                    beginTx(none, false, t);
                    startedBy(f);
                    tx.bert = true;
                }
                lastStreamT = t;
                if (!b.fec || b.bitErrors >= 60) {
                    tx.fecFail++;
                    tx.lost++;
                    prbs.skip(BERT_BITS);
                    rx.confirm(f, FT_BERT, false);
                    if (events) { events(tx, EV_UPDATE); }
                    if (!rx.isLocked()) { endTx(3); return FT_NONE; }   // 240 ms without a burst
                    return FT_BERT;
                }
                tx.frames++;
                addMeas(f);
                tx.bitErrors += b.bitErrors;
                tx.bitsTotal += 368;
                for (int i = 0; i < BERT_BITS; i++) { prbs.validate(b.bits[i] != 0); }
                tx.bertSynced = prbs.synced;
                tx.bertBits = prbs.bits;
                tx.bertErrors = prbs.errors;
                tx.bertResyncs = prbs.resyncs;
                if (b.bitErrors <= MEAS_MAX_ERRORS) { measure(f, SYNC_BERT, encodeBertFrame(b.bits)); }
                if (events) { events(tx, EV_UPDATE); }
                rx.confirm(f, FT_BERT);
                return FT_BERT;
            }
            case FT_PACKET: {
                // packet mode starts with an LSF (2.9): frames without one are not taken
                if (!tx.active || !tx.packet || tx.pktComplete) { return FT_NONE; }
                PacketFrameResult pr = decodePacketFrame(f.soft);
                lastStreamT = t;
                if (!pr.fec || pr.bitErrors >= 60) {
                    tx.fecFail++;
                    tx.lost++;
                    tx.pktGap = true;
                    pktNext++;
                    rx.confirm(f, FT_PACKET, false);
                    if (events) { events(tx, EV_UPDATE); }
                    if (!rx.isLocked()) { endTx(3); return FT_NONE; }   // 240 ms without a burst
                    return FT_PACKET;
                }
                tx.frames++;
                addMeas(f);
                tx.bitErrors += pr.bitErrors;
                tx.bitsTotal += 368;
                if (pr.bitErrors <= MEAS_MAX_ERRORS) { measure(f, SYNC_PACKET, encodePacketFrame(pr.data, pr.eof, pr.counter)); }
                if (!pr.eof) {
                    if (pr.counter != pktNext) { tx.pktGap = true; }
                    size_t at = (size_t)pr.counter * 25;
                    if (pktBuf.size() < at + 25) { pktBuf.resize(at + 25, 0); }
                    memcpy(pktBuf.data() + at, pr.data, 25);
                    pktNext = pr.counter + 1;
                    if (events) { events(tx, EV_UPDATE); }
                    rx.confirm(f, FT_PACKET);
                    return FT_PACKET;
                }
                // last frame: counter = valid bytes in it (1..25); complete with a correct CRC,
                // with or without the end of transmission marker (2.9.1)
                int nb = std::clamp(pr.counter, 1, 25);
                size_t at = (size_t)pktNext * 25;
                pktBuf.resize(at + 25, 0);
                memcpy(pktBuf.data() + at, pr.data, 25);
                pktBuf.resize(at + (size_t)nb);
                tx.pktComplete = true;
                finishPacket();
                endTx(1);
                rx.unlock();
                return FT_NONE;
            }
            case FT_EOT:
                if (f.eotSyms > 0) { eots++; }
                if (tx.active) {
                    tx.eotChecked = true;
                    tx.eotSyms = f.eotSyms;
                    tx.eotSeen = f.eotSyms > 0;
                    endTx(2);
                }
                else if (done.id != 0 && !done.eotChecked && t - done.endT < 0.2) {
                    // after the last frame (end bit / last packet frame)
                    done.eotChecked = true;
                    done.eotSyms = f.eotSyms;
                    done.eotSeen = f.eotSyms > 0;
                    if (events) { events(done, EV_LATE); }
                }
                return FT_NONE;
            case FT_NONE:
            default:
                // a frame period without a sync burst while locked (Receiver counts 6)
                if (tx.active) {
                    tx.lost++;
                    lostSince++;
                    if (tx.bert) { prbs.skip(BERT_BITS); }
                    if (tx.packet) { tx.pktGap = true; pktNext++; }
                    if (tx.playable && voice) { voice(nullptr, tx.codecRate); }
                    if (rx.missedFrames() >= 6 || !rx.isLocked()) { endTx(3); }   // 240 ms without a stream burst
                }
                return FT_NONE;
            }
        }

        // switching off of a finished transmission analysed (Receiver::setRfCallback)
        void onRf(uint64_t id, const RfResult& res) {
            if (done.id == id) { done.rf = res; if (events) { events(done, EV_LATE); } }
        }

    private:
        static constexpr int JOIN_MAX_ERRORS = 20;   // of 272 coded bits (7 %)
        // frames measured (ideal symbols rebuilt from the decoded contents): with more
        // channel errors the decoded contents may be wrong
        static constexpr int MEAS_MAX_ERRORS = 30;
        static constexpr int SIG_FN = 0x7FFB;        // authentication frame, then 4 frames of the signature
        static constexpr int OTHER_FRAMES = 3;
        // few channel errors: good enough to begin with
        static bool clean(const StreamResult& s) { return s.fec && s.lichOk && s.bitErrors <= JOIN_MAX_ERRORS && s.lichErrors <= 4; }
        // stream without its LSF frame
        void joinTx(const StreamResult& s, double t) {
            Lsf none;
            beginTx(none, true, t);
            tx.lastFn = (uint16_t)((s.fn - 1) & 0x7FFF);
            lostSince = 0;
        }
        struct LichSlot { bool ok = false; uint8_t d[5] = {}; };
        std::array<LichSlot, 6> lich;

        void beginTx(const Lsf& l, bool fromLich, double t) {
            tx = Transmission();
            tx.id = ++txCounter;
            tx.active = true;
            tx.startT = tx.endT = t;
            tx.lsfFromLich = fromLich;
            text.reset();
            lich.fill(LichSlot());
            meter.reset();
            prbs = Prbs9();
            pktBuf.clear();
            pktNext = 0;
            lastSym = 0;
            otherRun = 0;
            if (!fromLich) { setLsf(l); }
            if (rxp) { rxp->rf().beginTx(tx.id); }
            if (events) { events(tx, EV_START); }
        }
        // a transmission received from its start (LSF or BERT frame after the preamble)
        void startedBy(const RxFrame& f) {
            if (f.preSyms < 0) { return; }
            tx.preValid = true;
            tx.preSyms = f.preSyms;
            tx.preLastOk = f.preLastOk;
            tx.preDevHz = f.preDevHz;
            if (rxp) { rxp->rf().requestOn(Receiver::inputIndex((double)f.sample - 7.0 * RX_SPS - (double)f.preSyms * RX_SPS)); }
        }
        void setLsf(const Lsf& l) {
            bool first = !tx.lsfValid;
            tx.lsf = l;
            tx.lsfValid = true;
            // 3.1.2: play only Voice / Voice+Data with a supported encryption (none)
            tx.playable = l.stream && (l.dataType == 2 || l.dataType == 3) && l.encType == 0;
            tx.codecRate = l.dataType == 3 ? 1600 : 3200;
            if (first && !l.stream) { tx.packet = true; }
            parseMeta(l);
        }
        void parseMeta(const Lsf& l) {
            if (l.encType != 0) { return; }   // META carries crypto data (3.1.2)
            const uint8_t* m = l.meta();
            switch (l.encSub) {
            case 0:
                if (text.add(m)) {}
                if (text.ctrl) { tx.text = text.text(); tx.textComplete = text.complete(); }
                break;
            case 1: {
                Gnss g = parseGnss(m);
                if (g.posValid || g.altValid || g.velValid) { tx.gnss = g; tx.gnssValid = true; }
                break;
            }
            case 2:
                tx.extCall1 = decodeAddress(addrAt(m));
                tx.extCall2 = addrAt(m + 6) ? decodeAddress(addrAt(m + 6)) : std::string();
                tx.extCallValid = addrAt(m) != 0;
                break;
            default: break;   // reserved: ignored
            }
        }
        // collect the 6 LICH chunks of a superframe; a complete set with a correct CRC
        // is the LSF (META may change at superframe boundaries)
        void addLich(const StreamResult& s) {
            int c = s.lichCnt;
            if (c < 0 || c > 5) { return; }
            lich[c].ok = true;
            memcpy(lich[c].d, s.lich, 5);
            for (int i = 0; i < 6; i++) { if (!lich[i].ok) { return; } }
            uint8_t b[30];
            for (int i = 0; i < 6; i++) { memcpy(b + 5 * i, lich[i].d, 5); }
            if (crc16(b, 30) != 0) { return; }
            Lsf l;
            l.parse(b);
            if (!l.stream) { return; }
            // DST, SRC and TYPE stay constant during a stream, only META may change (2.8.1);
            // with encryption "none" the META type (encryption subtype) changes with the
            // META contents (round robin of the extended data, 3.2.2): taken
            if (tx.lsfValid) {
                uint16_t mask = tx.lsf.encType != 0 ? (uint16_t)0xFFFF : tx.lsf.draft3 ? (uint16_t)~0x00F0 : (uint16_t)~0x0060;
                if (l.dst != tx.lsf.dst || l.src != tx.lsf.src || (l.type & mask) != (tx.lsf.type & mask)) {
                    if (!tx.lsfFromLich) { tx.lsdMismatch++; return; }
                }
                else if (l.type != tx.lsf.type) { tx.metaTypeChanges++; }
            }
            bool chg = !tx.lsfValid || memcmp(l.raw, tx.lsf.raw, 30) != 0;
            if (chg) {
                bool wasPlayable = tx.playable;
                setLsf(l);
                (void)wasPlayable;
            }
        }
        // data-aided measurement: the 192 symbols of the frame from the sync word and the
        // re-encoded contents (type-4 bits)
        void measure(const RxFrame& f, uint16_t sync, const std::vector<uint8_t>& t4) {
            int ideal[FRAME_SYMS];
            std::array<int, 8> sw = wordSymbols(sync);
            for (int i = 0; i < 8; i++) { ideal[i] = sw[i]; }
            std::vector<int> ps = payloadSymbols(t4);
            for (int i = 0; i < PAYLOAD_SYMS; i++) { ideal[8 + i] = ps[i]; }
            meter.addFrame(f, ideal);
            tx.meas = meter.result();
            // adjacent channel power over the frame (input samples of its 192 symbols)
            if (rxp) {
                double s0 = (double)f.sample - 7.0 * RX_SPS;
                rxp->rf().steady(Receiver::inputIndex(s0), Receiver::inputIndex(s0 + (FRAME_SYMS - 1) * RX_SPS), f.freqHz);
                tx.rf = rxp->rf().result();
            }
        }
        void finishPacket() {
            const int n = (int)pktBuf.size();
            tx.pktCrcOk = !tx.pktGap && n >= 3 && crc16(pktBuf.data(), (size_t)n) == 0;
            tx.pktBytes = n >= 2 ? n - 2 : 0;
            if (!tx.pktCrcOk) { return; }
            // packet mode has no encryption: another encryption type is discarded (3.1.2)
            if (tx.lsf.encType != 0) { tx.pktDiscarded = true; return; }
            uint32_t v = 0;
            int k = decodeDataType(pktBuf.data(), tx.pktBytes, v);
            if (k == 0) { return; }
            tx.pktTypeValid = true;
            tx.pktType = v;
            tx.pktData.assign((const char*)pktBuf.data() + k, (size_t)(tx.pktBytes - k));
            if (v == 0x05) { tx.pktText = std::string(tx.pktData.c_str()); }   // up to the null byte
        }
        void addMeas(const RxFrame& f) {
            tx.devSum += f.devPerUnit;
            tx.freqSum += f.freqHz;
            tx.levelSum += f.levelDbfs;
            tx.nMeas++;
            tx.endT = (double)f.sample / Receiver::FS;
            lastSym = f.sample + (uint64_t)PAYLOAD_SYMS * RX_SPS;
        }
        void endTx(int reason) {
            if (!tx.active) { return; }
            tx.active = false;
            tx.endReason = reason;
            if (rxp && lastSym > 0) { rxp->rf().requestOff(Receiver::inputIndex((double)lastSym)); }
            done = tx;
            if (events) { events(tx, EV_END); }
        }

        Transmission tx;
        Transmission done;            // the last finished one (results that come later)
        Receiver* rxp = nullptr;
        uint64_t lastSym = 0;         // last symbol of the last frame measured (48 kS/s)
        TextAssembler text;
        Meter meter;
        Prbs9 prbs;
        std::vector<uint8_t> pktBuf;  // single packet being assembled (2.9)
        int pktNext = 0;              // next packet frame number
        int otherRun = 0, otherFn = 0;   // frames of another stream in a row
        int prevFn = 0;                  // frame before the last one
        uint64_t prevSample = 0, lastSample = 0;
        int lostSince = 0;            // frames counted as lost since the last decoded one
        uint64_t txCounter = 0;
        double lastStreamT = 0.0;
        VoiceFn voice;
        EventFn events;
    };
}
