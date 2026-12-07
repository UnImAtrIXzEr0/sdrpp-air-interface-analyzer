#pragma once
// DM-MAC for TETRA direct mode operation, MS-MS (communication type 00):
//   - lower MAC: coding of the logical channels as in EN 300 396-2 V1.4.1,
//     clause 8 (same codes as TMO): SCH/S (120 bits, interleaver a = 11) and
//     SCH/H (216, a = 101) of the DSB scrambled with the all-zero colour code
//     (8.2.5.2), SCH/F (432, a = 103) and STCH (216, a = 101) of the DNB
//     scrambled with the DM colour code (EN 300 396-3 V1.4.1, 8.2.4): the
//     6 least significant bits of the MNI followed by the 24 bit source
//     address of the DMAC-SYNC PDU that carried DM-SETUP, DM-CONNECT ACK or
//     DM-OCCUPIED (traffic), or that started the fragmentation (SCH/F).
//   - upper MAC (EN 300 396-3, clause 9): DMAC-SYNC (tables 21, 22),
//     DMAC-DATA, DMAC-FRAG, DMAC-END, DMAC-U-SIGNAL, the message type
//     (9.3.19), stealing (P2 / training sequence 2, 9.4.3.3.3 of part 2),
//     fragment reassembly and DM-SDS UDATA / DM-SDS DATA (9.5.15, 9.5.16).
//   - speech: TCH/S full slot (432 bits) and half slot (216 bits of block 2)
//     are handed over de-scrambled (type-4 bits, 8.3.2.4 / 8.3.2.5 of part 2)
//     for the EN 300 395-2 decoder, like the TMO traffic slots.
// Air interface encryption (security class DM-2-A/B/C) and end-to-end
// encryption are recognised and reported; such speech is not played.
// No SDR++ dependencies: unit-testable (e2e/gen/test_dmo.cpp).

#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#include "dmo_rx.h"
#include "etsi_vem.h"
#include "sds_msg.h"

namespace dmo {
    // EN 300 396-3 V1.4.1, 9.3.19
    enum MsgType {
        MSG_RESERVED = 0, MSG_SDS_OCCUPIED = 1, MSG_TIMING_REQUEST = 2, MSG_TIMING_ACK = 3,
        MSG_SETUP = 8, MSG_SETUP_PRES = 9, MSG_CONNECT = 10, MSG_DISCONNECT = 11, MSG_CONNECT_ACK = 12,
        MSG_OCCUPIED = 13, MSG_RELEASE = 14, MSG_TX_CEASED = 15, MSG_TX_REQUEST = 16, MSG_TX_ACCEPT = 17,
        MSG_PREEMPT = 18, MSG_PRE_ACCEPT = 19, MSG_REJECT = 20, MSG_INFO = 21,
        MSG_SDS_UDATA = 22, MSG_SDS_DATA = 23, MSG_SDS_ACK = 24
    };

    inline const char* msgName(int t) {
        switch (t) {
        case MSG_RESERVED: return "DM-RESERVED";
        case MSG_SDS_OCCUPIED: return "DM-SDS OCCUPIED";
        case MSG_TIMING_REQUEST: return "DM-TIMING REQUEST";
        case MSG_TIMING_ACK: return "DM-TIMING ACK";
        case MSG_SETUP: return "DM-SETUP";
        case MSG_SETUP_PRES: return "DM-SETUP PRES";
        case MSG_CONNECT: return "DM-CONNECT";
        case MSG_DISCONNECT: return "DM-DISCONNECT";
        case MSG_CONNECT_ACK: return "DM-CONNECT ACK";
        case MSG_OCCUPIED: return "DM-OCCUPIED";
        case MSG_RELEASE: return "DM-RELEASE";
        case MSG_TX_CEASED: return "DM-TX CEASED";
        case MSG_TX_REQUEST: return "DM-TX REQUEST";
        case MSG_TX_ACCEPT: return "DM-TX ACCEPT";
        case MSG_PREEMPT: return "DM-PREEMPT";
        case MSG_PRE_ACCEPT: return "DM-PRE ACCEPT";
        case MSG_REJECT: return "DM-REJECT";
        case MSG_INFO: return "DM-INFO";
        case MSG_SDS_UDATA: return "DM-SDS UDATA";
        case MSG_SDS_DATA: return "DM-SDS DATA";
        case MSG_SDS_ACK: return "DM-SDS ACK";
        case 25: return "Gateway message";
        case 30: case 31: return "Proprietary";
        default: return "Reserved";
        }
    }

    // DM colour code as LFSR start value of tetra_scramb_bits(): e(1) .. e(30)
    // in bits 31..2, the two ones of p(-31), p(-30) in bits 1..0
    inline uint32_t colourCode(uint32_t mni, uint32_t ssi) {
        return ((((mni & 0x3f) << 24) | (ssi & 0xffffff)) << 2) | 3u;
    }
    static constexpr uint32_t SCRAMB_ZERO = 3;   // all-zero colour code (SCH/S, SCH/H of the DSB)

    // de-scramble, de-interleave, de-puncture (rate 2/3), Viterbi, CRC; true with a valid CRC
    inline bool decodeBlock(const uint8_t* rx, int K, int a, int t2, int t1, uint32_t scr, uint8_t* type1) {
        uint8_t t4[432], t3[432], t2b[288], t3dp[288 * 4];
        memcpy(t4, rx, K);
        tetra_scramb_bits(scr, t4, K);
        block_deinterleave(K, a, t4, t3);
        memset(t3dp, 0xff, sizeof(t3dp));
        tetra_rcpc_depunct(etsi_vem::PUNCT_2_3, t3, K, t3dp);
        viterbi_dec_sb1_wrapper(t3dp, t2b, t2);
        if (crc16_ccitt_bits(t2b, t1 + 16) != etsi_vem::CRC_OK) { return false; }
        memcpy(type1, t2b, t1);
        return true;
    }

    inline uint32_t getBits(const uint8_t* b, int& p, int n, int len) {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) { v = (v << 1) | (p < len ? (b[p] & 1) : 0); p++; }
        return v;
    }

    // removes the fill bits (a 1 followed by zeros at the end, EN 300 396-3 9.3.8)
    inline int stripFill(const uint8_t* b, int len) {
        int n = len;
        while (n > 0 && !b[n - 1]) { n--; }
        return n > 0 ? n - 1 : len;
    }

    // common part of DMAC-SYNC (SCH/H) and DMAC-DATA after their first elements
    struct Header {
        bool ok = false;
        int fill = 0, frag = 0, nSchf = 0, countdown = 0, enc = 0, nullPdu = 0, secondStolen = 0;
        int dstType = 0, srcType = 0;
        uint32_t dst = 0, src = 0, mni = 0;
        int msgType = -1;
        std::vector<uint8_t> rest;   // message dependent elements and DM-SDU (fill bits removed)
    };

    struct SyncPdu {
        int systemCode = 0, syncType = 0, commType = 0, abUsage = 0, slot = 0, frame = 0, enc = 0;
        Header h;
    };

    struct Event {
        enum Kind { MESSAGE, CALL_START, CALL_END, SDS } kind = MESSAGE;
        uint64_t sample = 0;          // input sample index (SN1 of the burst)
        int msgType = -1;
        bool stch = false;            // message came in a stolen half slot / SCH/F, not in a DSB
        uint32_t src = 0, dst = 0, mni = 0;
        int dstType = 0;
        int enc = 0;                  // air interface encryption state (9.3.2)
        bool e2e = false;             // end-to-end encryption flag of DM-SETUP / DM-OCCUPIED
        bool group = false;           // call type flag
        int circuitMode = 0;          // circuit mode type (9.6.3), 0 = TETRA encoded speech
        // SDS
        sds::Rx sds;
        int sdti = -1;
        uint32_t userData = 0;        // user defined data 1..2 / precoded status
        int sdsBits = 0;
    };

    struct Status {
        bool call = false;            // call in progress (traffic DCC known)
        bool speech = false;          // traffic transmission running (between DM-SETUP/OCCUPIED and DM-TX CEASED)
        uint32_t src = 0, dst = 0, mni = 0;
        int dstType = 0, enc = 0, systemCode = -1, abUsage = 0, frame = 0, slot = 0, lastMsg = -1;
        bool e2e = false, group = false;
        int circuitMode = 0;
        uint64_t dsbOk = 0, dsbBad = 0, dnb1 = 0, dnb2 = 0, tch = 0, stchOk = 0, stchBad = 0, schfOk = 0;
        uint64_t lastSample = 0;
        double freqHz = 0.0, levelDb = -200.0;
        uint32_t burstSrc = 0;        // sender of the last burst (DSB header, talker of the call, DM-SDS sender), 0 = not known
        uint64_t msgCount = 0;        // MAC messages decoded so far (a new one in a burst: lastMsg belongs to it)
    };

    class Mac {
    public:
        // speech of one slot: stolen 0 = 432 type-4 bits, 1 = 216 bits of block 2 (first half stolen),
        // 2 = both halves stolen (no bits)
        using VoiceCb = std::function<void(const uint8_t* type4, int stolen)>;
        using EventCb = std::function<void(const Event&)>;
        void setVoiceCallback(VoiceCb cb) { onVoice = cb; }
        void setEventCallback(EventCb cb) { onEvent = cb; }

        void reset() { st = Status(); traffic = false; trafScr = 0; fragActive = false; frag.clear(); lastSds.clear(); }
        const Status& status() const { return st; }
        // DM colour codes a DNB can be scrambled with (EN 300 396-3 8.2.4): that of
        // the call (traffic, STCH, SCH/F) and that of a fragmented DM-SDS; 0 = none
        uint32_t trafficColourCode() const { return st.call ? trafScr : 0; }
        uint32_t fragmentColourCode() const { return fragActive ? fragScr : 0; }

        void burst(const Burst& b) {
            st.lastSample = b.sn1;
            st.burstSrc = 0;
            st.freqHz = b.freqHz;
            st.levelDb = b.levelDb;
            // a call without bursts for 5 s is over (missed DM-RELEASE / DM-TX CEASED)
            if (st.call && b.sn1 > lastTraffic + (uint64_t)(5.0 * FS)) { endCall(b.sn1); }
            if (b.type == BURST_DSB) { dsb(b); }
            else if (b.type == BURST_DNB1) { dnb1(b); }
            else { dnb2(b); }
        }

    private:
        void dsb(const Burst& b) {
            uint8_t s[60], h[124];
            if (!decodeBlock(b.bits + 94, 120, 11, 80, 60, SCRAMB_ZERO, s) || !decodeBlock(b.bits + 252, 216, 101, 144, 124, SCRAMB_ZERO, h)) {
                st.dsbBad++;
                return;
            }
            st.dsbOk++;
            SyncPdu p;
            int i = 0;
            p.systemCode = (int)getBits(s, i, 4, 60);
            p.syncType = (int)getBits(s, i, 2, 60);
            p.commType = (int)getBits(s, i, 2, 60);
            i += 2;   // master/slave link flag or reserved, gateway generated message flag or reserved
            p.abUsage = (int)getBits(s, i, 2, 60);
            p.slot = (int)getBits(s, i, 2, 60) + 1;
            p.frame = (int)getBits(s, i, 5, 60);
            p.enc = (int)getBits(s, i, 2, 60);
            st.systemCode = p.systemCode;
            st.abUsage = p.abUsage;
            st.frame = p.frame;
            st.slot = p.slot;
            if (p.syncType != 0) { return; }   // only DMAC-SYNC (00) is defined
            // SCH/H, table 22: repeater / gateway address or reserved (10 bits)
            int q = 10;
            parseHeader(h, 124, q, p.h, true, p.commType);
            p.h.enc = p.enc;
            if (!p.h.ok) { return; }
            st.burstSrc = p.h.src;
            message(b, p.h, false);
        }

        // header after the address/reserved bits of SCH/H (sync = true) or after the
        // MAC PDU type of DMAC-DATA (sync = false), EN 300 396-3 tables 22 and 23
        static void parseHeader(const uint8_t* d, int len, int& q, Header& h, bool sync, int commType) {
            h.fill = (int)getBits(d, q, 1, len);
            if (!sync) { h.secondStolen = (int)getBits(d, q, 1, len); }
            h.frag = (int)getBits(d, q, 1, len);
            if (!sync) {
                h.nullPdu = (int)getBits(d, q, 1, len);
                if (h.nullPdu) { h.ok = true; return; }
            }
            if (sync && h.frag) { h.nSchf = (int)getBits(d, q, 4, len); }
            h.countdown = (int)getBits(d, q, 2, len);
            if (!sync) { h.enc = (int)getBits(d, q, 2, len); }
            h.dstType = (int)getBits(d, q, 2, len);
            if (h.dstType != 2) { h.dst = getBits(d, q, 24, len); }
            h.srcType = (int)getBits(d, q, 2, len);
            if (h.srcType != 2) { h.src = getBits(d, q, 24, len); }
            if (commType == 0 || commType == 1) { h.mni = getBits(d, q, 24, len); }
            h.msgType = (int)getBits(d, q, 5, len);
            if (q > len) { return; }
            int end = h.fill ? stripFill(d, len) : len;
            if (end > q) { h.rest.assign(d + q, d + end); }
            h.ok = true;
        }

        void message(const Burst& b, const Header& h, bool stch) {
            Event e;
            e.kind = Event::MESSAGE;
            e.sample = b.sn1;
            e.msgType = h.msgType;
            e.stch = stch;
            e.src = h.src;
            e.dst = h.dst;
            e.dstType = h.dstType;
            e.mni = h.mni;
            e.enc = h.enc;
            st.lastMsg = h.msgType;
            st.msgCount++;
            const int n = (int)h.rest.size();
            const uint8_t* r = h.rest.data();
            switch (h.msgType) {
            case MSG_SETUP: case MSG_SETUP_PRES: case MSG_CONNECT_ACK: case MSG_OCCUPIED: {
                // message dependent elements (9.5.1, 9.5.2, 9.5.6): circuit mode type at bit 11
                // (DM-SETUP PRES: 6), end-to-end encryption and call type flags after the priority
                int cm = h.msgType == MSG_SETUP_PRES ? 6 : 11;
                if (h.msgType == MSG_CONNECT_ACK) { cm = -1; }
                if (cm >= 0 && n >= cm + 13) {
                    int q = cm;
                    e.circuitMode = (int)getBits(r, q, 4, n);
                    q += 4 + 2;
                    e.e2e = getBits(r, q, 1, n) != 0;
                    e.group = getBits(r, q, 1, n) != 0;
                    st.circuitMode = e.circuitMode;
                    st.e2e = e.e2e;
                    st.group = e.group;
                }
                bool start = !st.call || st.src != h.src || st.dst != h.dst || !traffic;
                traffic = true;
                trafScr = colourCode(h.mni, h.src);
                lastTraffic = b.sn1;
                st.call = true;
                st.speech = true;
                st.src = h.src;
                st.dst = h.dst;
                st.dstType = h.dstType;
                st.mni = h.mni;
                st.enc = h.enc;
                if (start) {
                    Event c = e;
                    c.kind = Event::CALL_START;
                    c.e2e = st.e2e;
                    c.group = st.group;
                    c.circuitMode = st.circuitMode;
                    emit(c);
                }
                break;
            }
            case MSG_TX_CEASED: case MSG_RESERVED:
                traffic = false;
                st.speech = false;
                lastTraffic = b.sn1;
                break;
            case MSG_RELEASE: case MSG_DISCONNECT:
                endCall(b.sn1);
                break;
            case MSG_SDS_UDATA: case MSG_SDS_DATA:
                if (h.frag) {
                    // the DM-SDU continues in DMAC-FRAG / DMAC-END on SCH/F
                    if (!fragActive || fragSrc != h.src || fragMsg != h.msgType) {
                        fragActive = true;
                        fragSrc = h.src;
                        fragDst = h.dst;
                        fragDstType = h.dstType;
                        fragMni = h.mni;
                        fragEnc = h.enc;
                        fragMsg = h.msgType;
                        fragScr = colourCode(h.mni, h.src);
                        frag = h.rest;
                        fragStart = b.sn1;
                    }
                }
                else { sdsComplete(b.sn1, h.msgType, h.src, h.dst, h.dstType, h.mni, h.enc, h.rest); }
                break;
            default:
                break;
            }
            emit(e);
        }

        void endCall(uint64_t sample) {
            if (!st.call) { return; }
            Event c;
            c.kind = Event::CALL_END;
            c.sample = sample;
            c.src = st.src;
            c.dst = st.dst;
            c.dstType = st.dstType;
            c.mni = st.mni;
            emit(c);
            st.call = false;
            st.speech = false;
            traffic = false;
        }

        // SCH/F: DMAC-DATA, DMAC-FRAG, DMAC-END (tables 23 to 25); true with a valid CRC
        bool schf(const Burst& b, uint32_t scr) {
            uint8_t bl[432], t1[268];
            memcpy(bl, b.bits + 14, 216);
            memcpy(bl + 216, b.bits + 252, 216);
            if (!decodeBlock(bl, 432, 103, 288, 268, scr, t1)) { return false; }
            st.schfOk++;
            macPdu(b, t1, 268);
            return true;
        }

        // a MAC PDU of SCH/F or STCH
        void macPdu(const Burst& b, const uint8_t* d, int len) {
            int q = 0;
            int type = (int)getBits(d, q, 2, len);
            if (type == 0) {   // DMAC-DATA
                Header h;
                parseHeader(d, len, q, h, false, 0);
                if (!h.ok || h.nullPdu) { return; }
                if (h.frag && (h.msgType == MSG_SDS_UDATA || h.msgType == MSG_SDS_DATA)) {
                    Header hh = h;
                    hh.frag = 1;
                    message(b, hh, true);
                    return;
                }
                message(b, h, true);
            }
            else if (type == 1) {   // DMAC-FRAG (subtype 0) / DMAC-END (subtype 1)
                int sub = (int)getBits(d, q, 1, len);
                int fill = (int)getBits(d, q, 1, len);
                if (!fragActive) { return; }
                int end = fill ? stripFill(d, len) : len;
                if (end > q) { frag.insert(frag.end(), d + q, d + end); }
                if (sub == 1) {
                    fragActive = false;
                    sdsComplete(b.sn1, fragMsg, fragSrc, fragDst, fragDstType, fragMni, fragEnc, frag);
                }
            }
            // 11: DMAC-U-SIGNAL (U-plane signalling, application defined): ignored
        }

        void dnb1(const Burst& b) {
            st.dnb1++;
            if (fragActive && schf(b, fragScr)) { st.burstSrc = fragSrc; return; }
            if (st.call) { st.burstSrc = st.src; }
            if (traffic) {
                lastTraffic = b.sn1;
                if (schf(b, trafScr)) { return; }
                st.tch++;
                if (playable()) {
                    uint8_t t4[432];
                    memcpy(t4, b.bits + 14, 216);
                    memcpy(t4 + 216, b.bits + 252, 216);
                    tetra_scramb_bits(trafScr, t4, 432);
                    if (onVoice) { onVoice(t4, 0); }
                }
                return;
            }
            if (st.call) { schf(b, trafScr); }
        }

        // STCH in block 1, block 2 stolen as well or half slot speech (EN 300 396-3 9.2.1, 9.2.4)
        void dnb2(const Burst& b) {
            st.dnb2++;
            if (!st.call) { return; }
            st.burstSrc = st.src;
            lastTraffic = b.sn1;
            uint8_t t1[124];
            bool second = true;
            if (decodeBlock(b.bits + 14, 216, 101, 144, 124, trafScr, t1)) {
                st.stchOk++;
                int q = 0;
                int type = (int)getBits(t1, q, 2, 124);
                if (type == 0) { second = (t1[3] & 1) != 0; }
                else if (type == 3) { second = (t1[2] & 1) != 0; }
                macPdu(b, t1, 124);
            }
            else { st.stchBad++; }
            if (second) {
                if (decodeBlock(b.bits + 252, 216, 101, 144, 124, trafScr, t1)) { st.stchOk++; macPdu(b, t1, 124); }
                if (traffic && playable() && onVoice) { onVoice(nullptr, 2); }
            }
            else if (traffic && playable()) {
                uint8_t t4[216];
                memcpy(t4, b.bits + 252, 216);
                tetra_scramb_bits(trafScr, t4, 216);
                if (onVoice) { onVoice(t4, 1); }
            }
        }

        bool playable() const { return st.enc == 0 && !st.e2e && st.circuitMode == 0; }

        // DM-SDS UDATA / DM-SDS DATA (9.5.15, 9.5.16): message dependent elements, DM-SDU
        void sdsComplete(uint64_t sample, int msgType, uint32_t src, uint32_t dst, int dstType, uint32_t mni, int enc, const std::vector<uint8_t>& d) {
            // the DSBs repeat the same message: report it once
            // without the SDS time remaining, which counts down from repetition to repetition
            std::vector<uint8_t> key(d.size() > 4 ? d.begin() + 4 : d.end(), d.end());
            for (int i = 0; i < 24; i++) { key.push_back((uint8_t)((src >> i) & 1)); }
            if (key == lastSds && sample < lastSdsSample + (uint64_t)(3.0 * FS)) { lastSdsSample = sample; return; }
            lastSds = key;
            lastSdsSample = sample;
            Event e;
            e.kind = Event::SDS;
            e.sample = sample;
            e.msgType = msgType;
            e.src = src;
            e.dst = dst;
            e.dstType = dstType;
            e.mni = mni;
            e.enc = enc;
            const int n = (int)d.size();
            const uint8_t* r = d.data();
            int q = 0;
            q += 4 + 1 + 2;   // SDS time remaining, SDS transaction type, priority level
            int fcs = (int)getBits(r, q, 1, n);
            if (enc >= 2) { emit(e); return; }   // DM-SDU air interface encrypted
            if (getBits(r, q, 1, n)) {   // additional addressing
                int at = (int)getBits(r, q, 4, n);
                if (at == 1) { q += 48; }
            }
            e.sdti = (int)getBits(r, q, 4, n);
            std::vector<uint8_t> bytes;
            switch (e.sdti) {
            case 0: e.userData = getBits(r, q, 16, n); e.sdsBits = 16; break;
            case 1: e.userData = getBits(r, q, 32, n); e.sdsBits = 32; break;
            case 2: e.sdsBits = 64; q += 64; break;
            case 3: {
                int li = (int)getBits(r, q, 11, n);
                e.sdsBits = li;
                for (int i = 0; i + 8 <= li; i += 8) { bytes.push_back((uint8_t)getBits(r, q, 8, n)); }
                if (li % 8) { bytes.push_back((uint8_t)(getBits(r, q, li % 8, n) << (8 - li % 8))); }
                break;
            }
            case 4: e.userData = getBits(r, q, 16, n); e.sdsBits = 16; break;
            default: break;
            }
            (void)fcs;
            if (q > n) { e.sdti = -1; }
            else if (e.sdti == 3) { e.sds = sds::parse(12, bytes); }
            else if (e.sdti == 4) { e.sds = sds::parse(13, { (uint8_t)(e.userData >> 8), (uint8_t)(e.userData & 0xff) }); }
            emit(e);
        }

        void emit(const Event& e) { if (onEvent) { onEvent(e); } }

        Status st;
        VoiceCb onVoice;
        EventCb onEvent;
        bool traffic = false;
        uint32_t trafScr = 0;
        uint64_t lastTraffic = 0;
        bool fragActive = false;
        uint32_t fragSrc = 0, fragDst = 0, fragMni = 0, fragScr = 0;
        int fragDstType = 0, fragEnc = 0, fragMsg = 0;
        uint64_t fragStart = 0;
        std::vector<uint8_t> frag;
        std::vector<uint8_t> lastSds;
        uint64_t lastSdsSample = 0;
    };
}
