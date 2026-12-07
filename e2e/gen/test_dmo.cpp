// Unit test of the TETRA direct mode receiver (decoder_modules/ch_tetra_demodulator/src
// dmo_rx.h and dmo_mac.h, EN 300 396-2 / -3 V1.4.1): a synthetic DM channel at
// 144 kS/s with pi/4-DQPSK bursts (TETRA filter, carrier offset, noise, gaps):
//   - a TMO normal uplink burst (no DM preamble): must be rejected,
//   - DSB with DM-SETUP (group call), DNB with TCH/S full slots, DNB with STCH +
//     half slot speech, DNB with both halves stolen, DNB with STCH (DM-TX CEASED),
//   - DSB with DM-RELEASE,
//   - DSB with DM-SDS UDATA (fragmented) and DNB with SCH/F DMAC-END,
//   - DSB with DM-OCCUPIED, end-to-end encrypted, and a TCH/S slot: not played.
// Checks burst types, timing and carrier offset, CRCs, messages, call start and
// end, the type-4 speech bits handed to the codec and the SDS text; the
// transmitter measurement (dmo_vem.h): vector error, frequency, residual carrier
// and SNR as generated; the time mask, adjacent power and switching transients
// (dmo_mask.h) on a train of DSBs at 288 kS/s with known faults added.
//
// Build and run (from the repository root):
//   D=decoder_modules/ch_tetra_demodulator/src
//   gcc -c -O2 -I$D/decoder/src $D/decoder/src/lower_mac/{tetra_scramb,tetra_interleave,tetra_conv_enc,crc_simple,tetra_rm3014,viterbi,viterbi_cch,osmo_conv}.c
//   g++ -O2 -std=c++17 -I$D -I$D/decoder/src e2e/gen/test_dmo.cpp *.o -o test_dmo
//   ./test_dmo

#include <cstdio>
#include <cmath>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "dmo_mac.h"
#include "dmo_vem.h"
#include "dmo_mask.h"
#include "analysis_tap_dsp.h"

using cf = std::complex<float>;

static int failures = 0;
#define CHECK(cond, what)                                                   \
    do {                                                                    \
        if (!(cond)) { printf("FAIL: %s (line %d)\n", what, __LINE__); failures++; } \
        else { printf("ok:   %s\n", what); }                               \
    } while (0)

static const uint32_t MNI = (901u << 14) | 16383u;   // MCC 901, MNC 16383
static const uint32_t MS_A = 2620598, MS_B = 2632609, GROUP = 1;
static const double FREQ = 350.0;                     // carrier offset (Hz)

// type-1 bits -> CRC, tail, RCPC 2/3, interleaver, scrambling (as test_ul_vem.cpp)
static void codeBlock(const uint8_t* t1, int n1, int K, int a, uint32_t scr, uint8_t* out) {
    uint8_t t2[288 + 4] = {}, mother[(288 + 4) * 4], t3[432];
    memcpy(t2, t1, n1);
    uint16_t crc = (uint16_t)~crc16_ccitt_bits(t2, n1);
    for (int i = 0; i < 16; i++) { t2[n1 + i] = (crc >> (15 - i)) & 1; }
    int n2 = n1 + 16 + 4;
    struct conv_enc_state { uint8_t d[4]; } ces;
    conv_enc_init((struct ::conv_enc_state*)&ces);
    conv_enc_input((struct ::conv_enc_state*)&ces, t2, n2, mother);
    get_punctured_rate(etsi_vem::PUNCT_2_3, mother, K, t3);
    block_interleave(K, a, t3, out);
    tetra_scramb_bits(scr, out, K);
}

// bit writer for the type-1 blocks
struct Bits {
    std::vector<uint8_t> b;
    void put(uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) { b.push_back((uint8_t)((v >> i) & 1)); } }
    void add(const std::vector<uint8_t>& v) { b.insert(b.end(), v.begin(), v.end()); }
    // fill bits (EN 300 396-3 9.3.8): a 1, then zeros up to the block size
    void fill(int len) { if ((int)b.size() < len) { b.push_back(1); } while ((int)b.size() < len) { b.push_back(0); } }
};

// DSB: P3, phase adjustment (EN 300 396-2 9.4.3.3.5), frequency correction, SCH/S, y, SCH/H, tail
static std::vector<uint8_t> dsb(const Bits& schs, const Bits& schh) {
    std::vector<uint8_t> v(470, 0);
    memcpy(&v[0], dmo::PRE_P3, 12);
    for (int i = 0; i < 80; i++) { v[14 + i] = (i < 8 || i >= 72) ? 1 : 0; }
    codeBlock(schs.b.data(), 60, 120, 11, dmo::SCRAMB_ZERO, &v[94]);
    memcpy(&v[214], dmo::TRAIN_Y, 38);
    codeBlock(schh.b.data(), 124, 216, 101, dmo::SCRAMB_ZERO, &v[252]);
    etsi_vem::phaseAdjust(v.data(), 8, 126, &v[12]);
    return v;
}

// DNB: P1 + training 1 (blk1, blk2 = 432 bits) or P2 + training 2 (STCH + 216 bits)
static std::vector<uint8_t> dnb(bool stch, const uint8_t* blk1, const uint8_t* blk2) {
    std::vector<uint8_t> v(470, 0);
    memcpy(&v[0], stch ? dmo::PRE_P2 : dmo::PRE_P1, 12);
    memcpy(&v[14], blk1, 216);
    memcpy(&v[230], stch ? dmo::TRAIN_P : dmo::TRAIN_N, 22);
    memcpy(&v[252], blk2, 216);
    etsi_vem::phaseAdjust(v.data(), 8, 126, &v[12]);
    return v;
}

static Bits schS(int slot, int frame, int enc) {
    Bits s;
    s.put(13, 4);         // system code
    s.put(0, 2);          // DMAC-SYNC
    s.put(0, 2);          // communication type MS-MS
    s.put(0, 2);          // master/slave link flag, gateway generated message flag
    s.put(0, 2);          // A/B channel usage
    s.put(slot - 1, 2);
    s.put(frame, 5);
    s.put(enc, 2);        // air interface encryption state
    while (s.b.size() < 60) { s.b.push_back(0); }
    return s;
}

// SCH/H up to the message type (10 bits repeater/gateway address or reserved)
static Bits schH(bool frag, uint32_t dst, uint32_t src, int msg) {
    Bits h;
    h.put(0, 10);
    h.put(1, 1);          // fill bit indication
    h.put(frag, 1);
    if (frag) { h.put(1, 4); }   // number of SCH/F slots
    h.put(0, 2);          // frame countdown
    h.put(0, 2); h.put(dst, 24);
    h.put(0, 2); h.put(src, 24);
    h.put(MNI, 24);
    h.put(msg, 5);
    return h;
}

// message dependent elements of DM-SETUP / DM-OCCUPIED (EN 300 396-3 9.5.1, 9.5.6):
// circuit mode type at bit 11, then reserved, priority level, end-to-end
// encryption flag, call type flag, external source flag, reserved
static void callElems(Bits& h, bool e2e, bool group) {
    h.put(0, 11);
    h.put(0, 4);          // circuit mode type: TETRA encoded speech
    h.put(0, 4);          // reserved
    h.put(0, 2);          // priority level
    h.put(e2e, 1);
    h.put(group, 1);
    h.put(0, 1);          // external source flag
    h.put(0, 2);          // reserved
}

// DMAC-DATA up to the message type (SCH/F or STCH)
static Bits dmacData(bool secondStolen, uint32_t dst, uint32_t src, int msg) {
    Bits d;
    d.put(0, 2);          // DMAC-DATA
    d.put(1, 1);          // fill bit indication
    d.put(secondStolen, 1);
    d.put(0, 1);          // fragmentation
    d.put(0, 1);          // null PDU
    d.put(0, 2);          // frame countdown
    d.put(0, 2);          // air interface encryption state
    d.put(0, 2); d.put(dst, 24);
    d.put(0, 2); d.put(src, 24);
    d.put(MNI, 24);
    d.put(msg, 5);
    return d;
}

static Bits nullPdu(bool secondStolen) {
    Bits d;
    d.put(0, 2); d.put(1, 1); d.put(secondStolen, 1); d.put(0, 1); d.put(1, 1);
    return d;
}

struct Tx {
    std::vector<uint8_t> bits;   // BN 1..n
    uint64_t sn1 = 0;            // sample index of SN1 in the stream
    int type = -1;               // expected burst type, -1 = must be rejected
    uint32_t scr = 0;            // DM colour code of a DNB (for the measurement)
};

int main() {
    tetra_rm3014_init();
    std::mt19937 rng(20261206);
    std::uniform_int_distribution<int> bit(0, 1);
    auto randomBits = [&](uint8_t* p, int n) { for (int i = 0; i < n; i++) { p[i] = (uint8_t)bit(rng); } };

    const uint32_t scrA = dmo::colourCode(MNI, MS_A), scrB = dmo::colourCode(MNI, MS_B);
    std::vector<Tx> txs;
    std::vector<std::vector<uint8_t>> speechFull, speechHalf;
    auto add = [&](std::vector<uint8_t> v, int type, uint32_t scr = 0) { Tx t; t.bits = std::move(v); t.type = type; t.scr = scr; txs.push_back(t); };

    // TMO normal uplink burst: tail 1100, training sequence 1 at BN 221 (no DM preamble)
    {
        std::vector<uint8_t> v(462, 0);
        v[0] = 1; v[1] = 1;
        randomBits(&v[4], 216);
        memcpy(&v[220], dmo::TRAIN_N, 22);
        randomBits(&v[242], 216);
        v[458] = 1; v[459] = 1;
        add(v, -1);
    }
    // DM-SETUP, group call MS_A -> GROUP, twice (slots 1 and 3)
    for (int s : { 1, 3 }) {
        Bits h = schH(false, GROUP, MS_A, dmo::MSG_SETUP);
        callElems(h, false, true);
        h.fill(124);
        add(dsb(schS(s, 1, 0), h), dmo::BURST_DSB);
    }
    // TCH/S full slots
    for (int i = 0; i < 6; i++) {
        std::vector<uint8_t> t4(432);
        randomBits(t4.data(), 432);
        speechFull.push_back(t4);
        std::vector<uint8_t> t5 = t4;
        tetra_scramb_bits(scrA, t5.data(), 432);
        add(dnb(false, t5.data(), t5.data() + 216), dmo::BURST_DNB1, scrA);
    }
    // STCH (null PDU) + half slot speech
    {
        Bits n = nullPdu(false);
        n.fill(124);
        uint8_t b1[216];
        codeBlock(n.b.data(), 124, 216, 101, scrA, b1);
        std::vector<uint8_t> t4(216);
        randomBits(t4.data(), 216);
        speechHalf.push_back(t4);
        std::vector<uint8_t> t5 = t4;
        tetra_scramb_bits(scrA, t5.data(), 216);
        add(dnb(true, b1, t5.data()), dmo::BURST_DNB2, scrA);
    }
    // STCH: null PDU, second half stolen as well (null PDU): no speech in this slot
    {
        Bits n1 = nullPdu(true), n2 = nullPdu(false);
        n1.fill(124);
        n2.fill(124);
        uint8_t b1[216], b2[216];
        codeBlock(n1.b.data(), 124, 216, 101, scrA, b1);
        codeBlock(n2.b.data(), 124, 216, 101, scrA, b2);
        add(dnb(true, b1, b2), dmo::BURST_DNB2, scrA);
    }
    // STCH: DM-TX CEASED, second half stolen as well (null PDU): end of the speech
    {
        Bits d = dmacData(true, GROUP, MS_A, dmo::MSG_TX_CEASED);
        d.fill(124);
        Bits n = nullPdu(false);
        n.fill(124);
        uint8_t b1[216], b2[216];
        codeBlock(d.b.data(), 124, 216, 101, scrA, b1);
        codeBlock(n.b.data(), 124, 216, 101, scrA, b2);
        add(dnb(true, b1, b2), dmo::BURST_DNB2, scrA);
    }
    // DM-RELEASE
    {
        Bits h = schH(false, GROUP, MS_A, dmo::MSG_RELEASE);
        h.fill(124);
        add(dsb(schS(1, 2, 0), h), dmo::BURST_DSB);
    }
    // DM-SDS UDATA MS_B -> MS_A, simple text (PID 2, ISO 8859-1): DSB + DMAC-END on SCH/F
    const std::string text = "Hallo DMO";
    {
        Bits sdu;
        sdu.put(7, 4);    // SDS time remaining
        sdu.put(0, 1);    // SDS transaction type
        sdu.put(0, 2);    // priority
        sdu.put(0, 1);    // FCS flag
        sdu.put(0, 1);    // additional addressing
        sdu.put(3, 4);    // SDTI: length indicator + user defined data 4
        sdu.put((uint32_t)(8 * (2 + text.size())), 11);
        sdu.put(2, 8);
        sdu.put(1, 8);    // reserved, text coding scheme 1
        for (char c : text) { sdu.put((uint8_t)c, 8); }
        Bits h = schH(true, MS_A, MS_B, dmo::MSG_SDS_UDATA);
        const int first = 124 - 1 - (int)h.b.size();
        h.b.insert(h.b.end(), sdu.b.begin(), sdu.b.begin() + first);
        h.fill(124);
        add(dsb(schS(1, 3, 0), h), dmo::BURST_DSB);
        Bits e;
        e.put(1, 2);      // DMAC-FRAG / DMAC-END
        e.put(1, 1);      // DMAC-END
        e.put(1, 1);      // fill bit indication
        e.b.insert(e.b.end(), sdu.b.begin() + first, sdu.b.end());
        e.fill(268);
        uint8_t blk[432];
        codeBlock(e.b.data(), 268, 432, 103, scrB, blk);
        add(dnb(false, blk, blk + 216), dmo::BURST_DNB1, scrB);
    }
    // DM-OCCUPIED, end-to-end encrypted, MS_B -> GROUP, and one TCH/S slot
    {
        Bits h = schH(false, GROUP, MS_B, dmo::MSG_OCCUPIED);
        callElems(h, true, true);
        h.fill(124);
        add(dsb(schS(1, 4, 0), h), dmo::BURST_DSB);
        uint8_t t5[432];
        randomBits(t5, 432);
        add(dnb(false, t5, t5 + 216), dmo::BURST_DNB1, scrB);
    }

    // modulation at 144 kS/s: SN0 (reference) .. SNn, TETRA filter, every
    // 1020 symbols (two DM timeslots), carrier offset, noise
    const int SPS = dmo::SPS;
    const std::vector<float> h = etsi_vem::tetraFilter();
    const int lead = (int)(0.1 * dmo::FS), period = 1020 * SPS;
    std::vector<cf> x((size_t)(lead + period * (txs.size() + 1)), cf(0.0f, 0.0f));
    for (size_t t = 0; t < txs.size(); t++) {
        const std::vector<uint8_t>& b = txs[t].bits;
        const int n = (int)b.size() / 2;
        std::vector<cf> imp((size_t)(n + 1 + 48) * SPS, cf(0.0f, 0.0f));
        int ph = (int)(t * 3) % 8;
        for (int k = 0; k <= n; k++) {
            if (k > 0) { ph = (ph + etsi_vem::dibitPhase(b[2 * k - 2], b[2 * k - 1]) + 8) % 8; }
            imp[(size_t)(24 + k) * SPS] = std::polar((float)SPS, (float)(ph * etsi_vem::PI_D / 4.0));
        }
        std::vector<cf> y = etsi_vem::filterCentred(imp, h);
        const size_t p0 = (size_t)lead + t * period;
        for (size_t i = 0; i < y.size(); i++) { x[p0 + i] += y[i]; }
        txs[t].sn1 = p0 + (uint64_t)(24 + 1) * SPS;
    }
    for (size_t i = 0; i < x.size(); i++) {
        x[i] *= std::polar(0.5f, (float)(2.0 * etsi_vem::PI_D * FREQ * (double)i / dmo::FS + 0.4));
    }
    // noise: 25 dB SNR in the symbol bandwidth
    double p = 0.0;
    int np = 0;
    for (int i = 0; i < 200 * SPS; i++) { p += std::norm(x[(size_t)lead + 20 * SPS + i]); np++; }
    p /= np;
    std::normal_distribution<double> nd(0.0, 1.0);
    const double sigma = std::sqrt(p * std::pow(10.0, -25.0 / 10.0) * SPS / 2.0);
    for (auto& v : x) { v += cf((float)(sigma * nd(rng)), (float)(sigma * nd(rng))); }

    // receiver, fed in pieces of 20 ms like the worker thread
    dmo::BurstReceiver rx;
    dmo::Mac mac;
    std::vector<dmo::Burst> got;
    std::vector<dmo::Event> ev;
    std::vector<std::vector<uint8_t>> vFull, vHalf;
    int vStolen = 0;
    rx.setCallback([&](const dmo::Burst& b) { got.push_back(b); mac.burst(b); });
    mac.setEventCallback([&](const dmo::Event& e) { ev.push_back(e); });
    mac.setVoiceCallback([&](const uint8_t* t4, int stolen) {
        if (stolen == 0) { vFull.emplace_back(t4, t4 + 432); }
        else if (stolen == 1) { vHalf.emplace_back(t4, t4 + 216); }
        else { vStolen++; }
    });
    for (size_t i = 0; i < x.size(); i += 2880) { rx.process(&x[i], (int)std::min<size_t>(2880, x.size() - i)); }

    // bursts
    std::vector<const Tx*> want;
    for (const Tx& t : txs) { if (t.type >= 0) { want.push_back(&t); } }
    char msg[160];
    snprintf(msg, sizeof(msg), "%zu DM bursts found (%zu sent, TMO burst rejected)", got.size(), want.size());
    CHECK(got.size() == want.size(), msg);
    bool typeOk = true, timeOk = true, bitsOk = true, freqOk = true;
    double fMin = 1e9, fMax = -1e9;
    for (size_t i = 0; i < got.size() && i < want.size(); i++) {
        if ((int)got[i].type != want[i]->type) { typeOk = false; }
        if (std::llabs((long long)got[i].sn1 - (long long)want[i]->sn1) > 1) { timeOk = false; }
        if (memcmp(got[i].bits, want[i]->bits.data(), 470) != 0) { bitsOk = false; }
        if (std::fabs(got[i].freqHz - FREQ) > 30.0) { freqOk = false; }
        fMin = std::min(fMin, got[i].freqHz);
        fMax = std::max(fMax, got[i].freqHz);
    }
    CHECK(typeOk, "burst types DSB / DNB P1 / DNB P2");
    CHECK(timeOk, "SN1 sample index within 1 sample");
    CHECK(bitsOk, "all 470 modulation bits of every burst");
    snprintf(msg, sizeof(msg), "carrier offset %.1f .. %.1f Hz (sent %.0f Hz, +-30 Hz)", fMin, fMax, FREQ);
    CHECK(freqOk, msg);

    // modulation accuracy and carrier frequency (dmo_vem.h): ideal symbols from the
    // CRC-checked blocks (DSB, STCH, SCH/F) or from the decisions (speech); the
    // vector error is the noise (25 dB SNR in the symbol bandwidth: about 0.056)
    {
        int nMeas = 0, nCrc = 0, nDec = 0, bitErr = 0, paDev = 0;
        double fLo = 1e9, fHi = -1e9, rLo = 1e9, rHi = -1e9, pkHi = 0.0, c0Hi = 0.0, snrLo = 1e9, snrHi = -1e9;
        for (const dmo::Burst& b : got) {
            uint32_t scr = 0;
            // the colour code is that of the sender of the transmission the burst belongs to
            for (size_t i = 0; i < want.size(); i++) { if (want[i]->sn1 + 2 > b.sn1 && want[i]->sn1 < b.sn1 + 2) { scr = want[i]->scr; } }
            dmo_vem::Meas m = dmo_vem::measure(b, scr);
            if (!m.ok) { continue; }
            nMeas++;
            if (m.src == dmo_vem::SRC_CRC) { nCrc++; }
            if (m.src == dmo_vem::SRC_DECISION) { nDec++; }
            bitErr += m.bitErrors;
            paDev += m.paDeviations;
            fLo = std::min(fLo, m.freqHz); fHi = std::max(fHi, m.freqHz);
            rLo = std::min(rLo, m.fit.rmsVe); rHi = std::max(rHi, m.fit.rmsVe);
            pkHi = std::max(pkHi, m.fit.peakVe);
            c0Hi = std::max(c0Hi, m.fit.residualCarrier);
            snrLo = std::min(snrLo, m.snrDb); snrHi = std::max(snrHi, m.snrDb);
        }
        snprintf(msg, sizeof(msg), "measured %d of %zu bursts: %d with CRC-checked ideal symbols, %d from decisions (8 / 7, one STCH + half slot speech)",
                 nMeas, got.size(), nCrc, nDec);
        CHECK(nMeas == (int)got.size() && nCrc == 8 && nDec == 7, msg);
        snprintf(msg, sizeof(msg), "decisions vs. rebuilt bursts: %d bit errors, %d phase adjustment pairs unlike the standard (0, 0)", bitErr, paDev);
        CHECK(bitErr == 0 && paDev == 0, msg);
        snprintf(msg, sizeof(msg), "frequency %.1f .. %.1f Hz (sent %.0f Hz, +-5 Hz)", fLo, fHi, FREQ);
        CHECK(fLo > FREQ - 5.0 && fHi < FREQ + 5.0, msg);
        snprintf(msg, sizeof(msg), "RMS vector error %.4f .. %.4f (noise 0.056 +-25 %%), peak max %.3f, residual carrier max %.4f",
                 rLo, rHi, pkHi, c0Hi);
        CHECK(rLo > 0.042 && rHi < 0.070 && pkHi < 0.3 && c0Hi < 0.02, msg);
        snprintf(msg, sizeof(msg), "SNR %.1f .. %.1f dB (sent 25 dB, +-1.5 dB)", snrLo, snrHi);
        CHECK(snrLo > 23.5 && snrHi < 26.5, msg);
    }

    // a burst with known distortion: carrier 900 Hz, residual carrier 8 %, no noise
    {
        Bits hh = schH(false, GROUP, MS_A, dmo::MSG_SETUP);
        callElems(hh, false, true);
        hh.fill(124);
        std::vector<uint8_t> b = dsb(schS(1, 2, 0), hh);
        const int n = 235, pre = 40;
        std::vector<cf> imp((size_t)(n + 1 + 2 * pre) * SPS, cf(0.0f, 0.0f));
        int ph = 0;
        for (int k = 0; k <= n; k++) {
            if (k > 0) { ph = (ph + etsi_vem::dibitPhase(b[2 * k - 2], b[2 * k - 1]) + 8) % 8; }
            imp[(size_t)(pre + k) * SPS] = std::polar((float)SPS, (float)(ph * etsi_vem::PI_D / 4.0));
        }
        std::vector<cf> y0 = etsi_vem::filterCentred(imp, h);
        // in the transmitter: residual carrier C0 = 0.08, then the receive filter
        for (size_t i = (size_t)pre * SPS; i <= (size_t)(pre + n) * SPS; i++) { y0[i] += cf(0.08f, 0.0f); }
        for (size_t i = 0; i < y0.size(); i++) { y0[i] *= std::polar(1.0f, (float)(2.0 * etsi_vem::PI_D * 900.0 * (double)i / dmo::FS)); }
        dmo::Burst bu;
        bu.type = dmo::BURST_DSB;
        memcpy(bu.bits, b.data(), 470);
        bu.y = etsi_vem::filterCentred(y0, h);
        bu.t1 = (double)(pre + 1) * SPS;
        dmo_vem::Meas m = dmo_vem::measure(bu, 0);
        snprintf(msg, sizeof(msg), "DSB 900 Hz, C0 8 %%: frequency %.2f Hz, residual carrier %.4f, RMS %.4f (CRC-checked: %d)",
                 m.freqHz, m.fit.residualCarrier, m.fit.rmsVe, m.src == dmo_vem::SRC_CRC);
        CHECK(m.ok && m.src == dmo_vem::SRC_CRC && std::fabs(m.freqHz - 900.0) < 1.0 && std::fabs(m.fit.residualCarrier - 0.08) < 0.01, msg);
    }


    // time mask, adjacent power, switching transients (dmo_mask.h): 230 DSBs at
    // 288 kS/s every 4 timeslots (TETRA filter: the ramps are the filter tails), the
    // first two in consecutive slots; the receiver path of the program (decimation
    // to 144 kS/s, burst receiver, fit, tracker). Faults added in a second run: a
    // carrier pulse +10 dB in t1, a tone at +50 kHz -40 dB during the bursts, a
    // tone at -25 kHz -30 dB over t3; powers before the filter, relative to the burst.
    {
        Bits hh = schH(false, GROUP, MS_A, dmo::MSG_SETUP);
        callElems(hh, false, true);
        hh.fill(124);
        const std::vector<uint8_t> b = dsb(schS(1, 2, 0), hh);
        const int S2 = 2 * SPS, n = 235, NB = 230, gap = 4 * 255;
        const std::vector<float> h2 = etsi_vem::tetraFilter(etsi_vem::FILTER_SYM, S2);
        auto run = [&](int faults, dmo_mask::Result& res, int& nMeas) {
            const size_t lead = 2000 * S2;
            std::vector<uint64_t> sn0s;
            uint64_t t0 = lead;
            for (int k = 0; k < NB; k++) { sn0s.push_back(t0); t0 += (uint64_t)(k == 0 ? 255 : gap) * S2; }
            std::vector<cf> imp((size_t)(t0 + 2000 * S2), cf(0.0f, 0.0f));
            for (int k = 0; k < NB; k++) {
                int ph = (k * 3) % 8;
                for (int j = 0; j <= n; j++) {
                    if (j > 0) { ph = (ph + etsi_vem::dibitPhase(b[2 * j - 2], b[2 * j - 1]) + 8) % 8; }
                    imp[(size_t)sn0s[(size_t)k] + (size_t)j * S2] = std::polar((float)S2, (float)(ph * etsi_vem::PI_D / 4.0));
                }
            }
            std::vector<cf> x = etsi_vem::filterCentred(imp, h2);
            double pb = 0.0;
            for (int i = 0; i < n * S2; i++) { pb += std::norm(x[(size_t)sn0s[5] + (size_t)i]); }
            pb /= n * S2;
            if (faults) {
                const float aPulse = (float)std::sqrt(pb * 10.0), aAcp = (float)std::sqrt(pb * 1e-4), aTr = (float)std::sqrt(pb * 1e-3);
                for (int k = 2; k < NB; k++) {
                    const size_t s0 = (size_t)sn0s[(size_t)k], sm = s0 + (size_t)n * S2;
                    if (faults == 1) { for (size_t i = s0 - 12 * S2; i < s0 - 8 * S2; i++) { x[i] += cf(aPulse, 0.0f); } }
                    if (faults == 2) { for (size_t i = s0; i <= sm; i++) { x[i] += std::polar(aAcp, (float)(2.0 * etsi_vem::PI_D * 50000.0 * (double)i / 288000.0)); } }
                    if (faults == 3) { for (size_t i = sm + 2 * S2; i < sm + 12 * S2; i++) { x[i] += std::polar(aTr, (float)(-2.0 * etsi_vem::PI_D * 25000.0 * (double)i / 288000.0)); } }
                }
            }
            // receiver noise about 60 dB below the burst
            std::normal_distribution<double> g(0.0, std::sqrt(pb * 1e-6 / 2.0));
            for (auto& v : x) { v += cf((float)g(rng), (float)g(rng)); }
            dmo::BurstReceiver r;
            tetra_tap::Decim2 dec;
            dmo_mask::Tracker tr;
            nMeas = 0;
            r.setCallback([&](const dmo::Burst& bu) {
                dmo_vem::Meas m = dmo_vem::measure(bu, 0);
                double nrel = std::isfinite(bu.snrDb) ? std::pow(10.0, -bu.snrDb / 10.0) : NAN;
                if (m.ok) { nMeas++; }
                tr.burst(bu.sn1, bu.y, m.ok ? m.t1 : bu.t1, nrel, m.ok ? m.freqHz : bu.freqHz, m.ok, MS_A);
            });
            std::vector<cf> half;
            for (size_t i = 0; i < x.size(); i += 5760) {
                const int c = (int)std::min<size_t>(5760, x.size() - i);
                tr.feed288(&x[i], c);
                half.clear();
                dec.process(&x[i], c, half);
                r.process(half.data(), (int)half.size());
                tr.poll(r.samples());
            }
            tr.poll(~0ull >> 1);
            res = tr.result(MS_A);
        };
        dmo_mask::Result a, f1, f2, f3;
        int na = 0, nf = 0;
        run(0, a, na);
        run(1, f1, nf);
        run(2, f2, nf);
        run(3, f3, nf);
        // 18 mW (12.55 dBm): Lmin -48.6 dBc (-36 dBm); without the power: -70 dBc, then the
        // receiver floor (noise 60 dB below the burst) is too close to judge it
        dmo_mask::Verdict va = dmo_mask::judge(a, 433.45e6, true, false, true, 12.55);
        dmo_mask::Verdict va0 = dmo_mask::judge(a, 433.45e6, true, false, false, 0.0);
        dmo_mask::Verdict v1 = dmo_mask::judge(f1, 433.45e6, true, false, true, 12.55);
        dmo_mask::Verdict v2 = dmo_mask::judge(f2, 433.45e6, true, false, true, 12.55);
        dmo_mask::Verdict v3 = dmo_mask::judge(f3, 433.45e6, true, false, true, 12.55);
        snprintf(msg, sizeof(msg), "time mask: %d bursts measured, ramp-up %d / ramp-down %d averaged (the 200 newest; the consecutive pair once each)", na, a.nUp, a.nDn);
        CHECK(na == NB && a.nUp == 200 && a.nDn == 200, msg);
        snprintf(msg, sizeof(msg), "clean: t1 %.1f, t3 %.1f, before %.1f, after %.1f dBc, floor %.1f dBc: within the mask (Lmin %.1f dBc at 18 mW)",
                 a.t1, a.t3, a.before, a.after, a.floorDbc, va.lmin);
        CHECK(va.mask == 1 && a.t1 < 1.0 && a.t3 < 1.0 && a.before < -60.0 && a.after < -60.0 && std::fabs(va.lmin + 48.55) < 0.1, msg);
        CHECK(va0.mask == -1 && va0.maskLimitedByRx, "clean, transmit power not known: Lmin -70 dBc not judged (receiver floor within 10 dB)");
        snprintf(msg, sizeof(msg), "clean: ACP %.1f %.1f %.1f | %.1f %.1f %.1f dBc, transients %.1f dBc: within the limits",
                 a.acp[0], a.acp[1], a.acp[2], a.acp[3], a.acp[4], a.acp[5], a.transient);
        CHECK(va.acp == 1 && va.transient == 1 && a.acp[2] < -55.0 && a.acp[3] < -55.0, msg);
        snprintf(msg, sizeof(msg), "pulse +10 dB in t1: t1 %.1f dBc (9 .. 11.5), outside the mask", f1.t1);
        CHECK(v1.mask == 0 && f1.t1 > 9.0 && f1.t1 < 11.5, msg);
        snprintf(msg, sizeof(msg), "tone +50 kHz -40 dB: ACP +50 kHz %.1f dBc (-41 .. -39), -25 / +25 kHz %.1f / %.1f dBc; outside the limit",
                 f2.acp[4], f2.acp[2], f2.acp[3]);
        CHECK(v2.acp == 0 && f2.acp[4] > -41.0 && f2.acp[4] < -39.0 && f2.acp[2] < -55.0, msg);
        snprintf(msg, sizeof(msg), "tone -25 kHz -30 dB over t3: transient peak %.1f dBc (-31 .. -29), outside -45 dBc", f3.transient);
        CHECK(v3.transient == 0 && f3.transient > -31.0 && f3.transient < -29.0, msg);
    }

    // MAC counters
    const dmo::Status& st = mac.status();
    snprintf(msg, sizeof(msg), "DSB CRC ok %llu / bad %llu (5 / 0)", (unsigned long long)st.dsbOk, (unsigned long long)st.dsbBad);
    CHECK(st.dsbOk == 5 && st.dsbBad == 0, msg);
    snprintf(msg, sizeof(msg), "DNB P1 %llu, P2 %llu, TCH %llu, SCH/F %llu, STCH ok %llu / bad %llu (8, 3, 7, 1, 5, 0)",
             (unsigned long long)st.dnb1, (unsigned long long)st.dnb2, (unsigned long long)st.tch,
             (unsigned long long)st.schfOk, (unsigned long long)st.stchOk, (unsigned long long)st.stchBad);
    CHECK(st.dnb1 == 8 && st.dnb2 == 3 && st.tch == 7 && st.schfOk == 1 && st.stchOk == 5 && st.stchBad == 0, msg);
    CHECK(st.systemCode == 13, "system code 13");

    // events
    auto count = [&](dmo::Event::Kind k, int m) { int c = 0; for (auto& e : ev) { if (e.kind == k && (m < 0 || e.msgType == m)) { c++; } } return c; };
    const dmo::Event* start = nullptr;
    const dmo::Event* sdsEv = nullptr;
    const dmo::Event* ceased = nullptr;
    for (auto& e : ev) {
        if (e.kind == dmo::Event::CALL_START && !start) { start = &e; }
        if (e.kind == dmo::Event::SDS && !sdsEv) { sdsEv = &e; }
        if (e.kind == dmo::Event::MESSAGE && e.msgType == dmo::MSG_TX_CEASED) { ceased = &e; }
    }
    CHECK(start && start->src == MS_A && start->dst == GROUP && start->mni == MNI && start->group && !start->e2e && start->enc == 0,
          "call start: source, destination, MNI, group call, no encryption");
    CHECK(count(dmo::Event::MESSAGE, dmo::MSG_SETUP) == 2, "2 x DM-SETUP");
    CHECK(ceased && ceased->stch && ceased->src == MS_A, "DM-TX CEASED in the STCH");
    CHECK(count(dmo::Event::MESSAGE, dmo::MSG_RELEASE) == 1, "DM-RELEASE");
    CHECK(count(dmo::Event::CALL_START, -1) == 2 && count(dmo::Event::CALL_END, -1) == 1, "2 call starts, 1 call end (DM-RELEASE)");
    CHECK(count(dmo::Event::MESSAGE, dmo::MSG_SDS_UDATA) == 1, "DM-SDS UDATA");
    CHECK(sdsEv && sdsEv->src == MS_B && sdsEv->dst == MS_A && sdsEv->sdti == 3 && sdsEv->sds.pid == 2,
          "DM-SDS: source, destination, SDTI 3, PID 2");
    snprintf(msg, sizeof(msg), "DM-SDS text \"%s\" (fragment from DSB + DMAC-END)", sdsEv ? sdsEv->sds.text.c_str() : "");
    CHECK(sdsEv && sdsEv->sds.text == text, msg);

    // speech
    CHECK(vFull == speechFull, "6 TCH/S full slots: type-4 bits as sent");
    CHECK(vHalf == speechHalf, "half slot after STCH: type-4 bits as sent");
    CHECK(vStolen == 1, "slot with both halves stolen reported once (not the one ending the speech)");
    CHECK(st.e2e && st.src == MS_B, "end-to-end encrypted call recognised, its speech not played");

    // nothing at all on noise only
    {
        dmo::BurstReceiver r2;
        int n2 = 0;
        r2.setCallback([&](const dmo::Burst&) { n2++; });
        std::vector<cf> z((size_t)dmo::FS * 2);
        for (auto& v : z) { v = cf((float)(sigma * nd(rng)), (float)(sigma * nd(rng))); }
        r2.process(z.data(), (int)z.size());
        CHECK(n2 == 0, "no burst in 2 s of noise");
    }

    // slave synchronisation (EN 300 396-2 7.5): master bursts at +20 Hz on its slot raster,
    // then slave requests with given frequency and timing errors
    {
        const double slot = 255.0 * dmo::SPS;
        const uint64_t t0 = 1000000;
        auto run = [&](double masterSec, double df, double dtSym, dmo_vem::SyncResult& out) {
            dmo_vem::SlaveSync ss;
            int nm = (int)(masterSec * dmo::FS / (4 * slot)) + 1;
            for (int i = 0; i < nm; i++) {
                uint64_t p = t0 + (uint64_t)(i * 4 * slot) + 37;
                ss.burst(1001, i == 0 ? dmo::MSG_SETUP : -1, p, (double)p + 0.25, 20.0 + (i % 2 ? 3.0 : -3.0));
            }
            uint64_t p = t0 + (uint64_t)(nm * 4 * slot + 2 * slot) + 37;
            out = ss.burst(2002, dmo::MSG_TX_REQUEST, p, (double)p + 0.25 + dtSym * dmo::SPS, 20.0 + df);
        };
        dmo_vem::SyncResult r;
        run(3.0, 60.0, 0.1, r);
        CHECK(r.master == 1001 && r.fine && r.pass && std::fabs(r.df - 60.0) < 1.0 && std::fabs(r.dt - 0.1) < 0.01, "slave sync: +60 Hz, +0.1 symbol passes (fine limits)");
        run(3.0, 150.0, 0.1, r);
        CHECK(r.fine && !r.pass, "slave sync: +150 Hz fails after a multiframe (+-100 Hz)");
        run(3.0, 0.0, -0.3, r);
        CHECK(r.fine && !r.pass && std::fabs(r.dt + 0.3) < 0.01, "slave sync: -0.3 symbol fails after a multiframe (1/4 symbol)");
        run(0.5, 150.0, -0.3, r);
        CHECK(r.master == 1001 && !r.fine && r.pass, "slave sync: +150 Hz, -0.3 symbol pass in the first multiframe (+-250 Hz, 1/2 symbol)");
        run(0.5, 300.0, 0.0, r);
        CHECK(!r.fine && !r.pass, "slave sync: +300 Hz fails in the first multiframe");
    }

    printf(failures ? "%d FAILED\n" : "all ok\n", failures);
    return failures ? 1 : 0;
}
