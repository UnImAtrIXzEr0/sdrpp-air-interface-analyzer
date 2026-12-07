#pragma once
// Modulation accuracy and carrier frequency of TETRA direct mode (DMO) bursts,
// ETSI EN 300 396-2 V1.4.1:
//   - vector error at symbol time, 6.6.1.2 (PDF p.25/26): the same model as for
//     the uplink (etsi_ul_vem.h): symbol time, Theta, C0, C1 estimated,
//     amplitude changes stay in the vector error; RMS vector error below 0.1,
//     peak vector error below 0.3 in any burst.
//   - carrier frequency: 7.4 (PDF p.34): better than +-1.0 kHz; from Theta of
//     the same fit (relative to the tuned frequency of the tap).
//   - ideal symbols S(k), burst structure 9.4.3 (tables 15 and 16, PDF p.50/51):
//     preamble, training sequence, frequency correction field (9.4.3.3.1,
//     PDF p.51) and tail bits (9.4.3.3.6, (0, 0), PDF p.53) as the standard
//     fixes them; blocks with a CRC (SCH/S + SCH/H of the DSB, SCH/F, STCH)
//     decoded and coded again bit by bit; blocks without a complete check
//     (speech) from the coherent symbol decisions; phase adjustment bits from
//     equation 9.4.3.3.5 / table 18 (n1 = 8, n2 = 126, PDF p.52), a pair sent
//     otherwise is kept as sent and counted.
// No SDR++ dependencies: unit-testable (e2e/gen/test_dmo.cpp).

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include <algorithm>
#include <complex>
#include "dmo_rx.h"
#include "dmo_mac.h"
#include "etsi_ul_vem.h"

namespace dmo_vem {
    static constexpr int NSYM = dmo::BURST_BITS / 2;   // SN1..SN235
    static constexpr double FREQ_LIMIT_HZ = 1000.0;     // EN 300 396-2 7.4
    static constexpr double RMS_LIMIT = 0.1, PEAK_LIMIT = 0.3;   // EN 300 396-2 6.6.1.2
    // a burst is measured only if its decisions agree with the rebuilt burst (CRC
    // blocks and the fields the standard fixes) up to this many bits; more means
    // noise, a false match or an overdriven receiver, not the transmitter
    static constexpr int MAX_BIT_ERRORS = 3;
    // ideal symbols from decisions are only sure while every vector error stays
    // below half the distance of neighbouring points (sqrt(2) / 2); above that a
    // burst without CRC-checked blocks is not measured (e.g. a gap in the I/Q stream)
    static constexpr double MAX_DECISION_PEAK = 0.7;
    // receiver noise share of the RMS vector error 10^(-SNR/20) above which the
    // result is marked as limited by the receiver (SNR below about 30 dB)
    static constexpr double NOISE_VE_HINT = 0.03;
    // input peak above which the burst counts as overdriving the receiver (same
    // limit as the ADC overload notice of the program): measured, but not judged
    static constexpr double OVERLOAD_DBFS = -3.0;

    // frequency correction field f1..f80 (9.4.3.3.1)
    inline void freqCorrection(uint8_t* f) {
        for (int i = 0; i < 80; i++) { f[i] = (i < 8 || i >= 72) ? 1 : 0; }
    }

    enum Source { SRC_NONE = 0, SRC_CRC, SRC_PARTIAL, SRC_DECISION };

    struct Ideal {
        bool ok = false;
        Source src = SRC_NONE;
        uint8_t bits[dmo::BURST_BITS] = {};
        int bitErrors = 0;      // decided bits vs. the rebuilt burst
        int paDeviations = 0;   // phase adjustment pair sent unlike 9.4.3.3.5
    };

    // rx: decided bits BN 1..470; scr, scrAlt: DM colour codes a DNB may be
    // scrambled with (dmo::colourCode; call and DM-SDS fragment, 0 = not known)
    inline Ideal idealBits(dmo::BurstType type, const uint8_t* rx, uint32_t scr, uint32_t scrAlt = 0) {
        Ideal r;
        auto recode = [&](const uint8_t* in, int K, int a, int t2, int t1, uint8_t* out) {
            if (scr && etsi_vem::recodeBlock(in, K, a, t2, t1, scr, out)) { return true; }
            return scrAlt && scrAlt != scr && etsi_vem::recodeBlock(in, K, a, t2, t1, scrAlt, out);
        };
        memcpy(r.bits, rx, dmo::BURST_BITS);
        int blocks = 0, okBlocks = 0;
        if (type == dmo::BURST_DSB) {
            memcpy(r.bits, dmo::PRE_P3, 12);
            freqCorrection(r.bits + 14);
            memcpy(r.bits + 214, dmo::TRAIN_Y, 38);
            blocks = 2;
            uint8_t out[216];
            // SCH/S (120, a = 11) and SCH/H (216, a = 101), all-zero colour code
            if (etsi_vem::recodeBlock(rx + 94, 120, 11, 80, 60, dmo::SCRAMB_ZERO, out)) { memcpy(r.bits + 94, out, 120); okBlocks++; }
            if (etsi_vem::recodeBlock(rx + 252, 216, 101, 144, 124, dmo::SCRAMB_ZERO, out)) { memcpy(r.bits + 252, out, 216); okBlocks++; }
        }
        else if (type == dmo::BURST_DNB1) {
            memcpy(r.bits, dmo::PRE_P1, 12);
            memcpy(r.bits + 230, dmo::TRAIN_N, 22);
            // SCH/F (432, a = 103) or speech (no CRC)
            blocks = 1;
            {
                uint8_t blk[432], out[432];
                memcpy(blk, rx + 14, 216);
                memcpy(blk + 216, rx + 252, 216);
                if (recode(blk, 432, 103, 288, 268, out)) {
                    memcpy(r.bits + 14, out, 216);
                    memcpy(r.bits + 252, out + 216, 216);
                    okBlocks = 1;
                }
            }
        }
        else {
            memcpy(r.bits, dmo::PRE_P2, 12);
            memcpy(r.bits + 230, dmo::TRAIN_P, 22);
            // STCH in block 1; block 2 STCH (stolen as well) or half a slot of speech
            blocks = 2;
            {
                uint8_t out[216];
                if (recode(rx + 14, 216, 101, 144, 124, out)) { memcpy(r.bits + 14, out, 216); okBlocks++; }
                if (recode(rx + 252, 216, 101, 144, 124, out)) { memcpy(r.bits + 252, out, 216); okBlocks++; }
            }
        }
        r.bits[468] = 0;
        r.bits[469] = 0;
        // phase adjustment pair (BN 13, 14): table 18, n1 = 8, n2 = 126
        uint8_t pa[2];
        etsi_vem::phaseAdjust(r.bits, 8, 126, pa);
        if (pa[0] != rx[12] || pa[1] != rx[13]) { r.paDeviations = 1; }
        r.bits[12] = rx[12];
        r.bits[13] = rx[13];
        if (!r.paDeviations) { r.bits[12] = pa[0]; r.bits[13] = pa[1]; }
        r.src = okBlocks == blocks ? SRC_CRC : (okBlocks > 0 ? SRC_PARTIAL : SRC_DECISION);
        r.bitErrors = etsi_vem::hamming(rx, r.bits, dmo::BURST_BITS);
        r.ok = true;
        return r;
    }

    struct Meas {
        bool ok = false;
        dmo::BurstType type = dmo::BURST_DNB1;
        Source src = SRC_NONE;
        int bitErrors = 0;
        int paDeviations = 0;
        etsi_vem::Fit fit;     // rmsVe, peakVe (peakSym: 0 = SN1), residualCarrier
        double freqHz = NAN;   // carrier vs. the tuned frequency of the tap
        double t1 = NAN;       // fitted symbol time of SN1 in dmo::Burst::y (samples)
        double snrDb = NAN;    // symbol power vs. the receiver noise (dmo::Burst)
        double noiseVe = NAN;  // share of the receiver noise in the vector error, 10^(-SNR/20)
        bool overload = false; // input peak above OVERLOAD_DBFS: the receiver, not the transmitter, may cause the errors
        const char* why = "";
    };

    // b: burst from dmo::BurstReceiver (with its filtered samples); scr, scrAlt: DM
    // colour codes for DNBs (0: not known)
    inline Meas measure(const dmo::Burst& b, uint32_t scr, uint32_t scrAlt = 0) {
        Meas m;
        m.type = b.type;
        const std::vector<std::complex<float>>& y = b.y;
        if (y.size() < (size_t)(NSYM + 8) * dmo::SPS || b.t1 < 4 * dmo::SPS) { m.why = "too short"; return m; }
        // symbol timing: whole samples within +-half a symbol around the timing of
        // the receiver, then fractional (smallest decision error of the phase changes)
        double t1 = b.t1;
        {
            double bc = INFINITY, bt = t1;
            for (int j = -dmo::SPS / 2; j <= dmo::SPS / 2; j++) {
                double c = etsi_ul_vem::stepCost(y, t1 + j, NSYM);
                if (c < bc) { bc = c; bt = t1 + j; }
            }
            t1 = etsi_vem::golden([&](double t) { return etsi_ul_vem::stepCost(y, t, NSYM); }, bt - 0.6, bt + 0.6, 16);
        }
        m.t1 = t1;
        uint8_t rx[dmo::BURST_BITS];
        etsi_ul_vem::decideBits(y, t1, NSYM, false, rx);
        Ideal id = idealBits(b.type, rx, scr, scrAlt);
        std::vector<std::complex<double>> S = etsi_ul_vem::idealSymbols(id.bits, NSYM, false);
        m.fit = etsi_ul_vem::fitBurst(y, t1, S);
        if (!m.fit.ok) { m.why = "fit"; return m; }
        m.src = id.src;
        m.bitErrors = id.bitErrors;
        m.paDeviations = id.paDeviations;
        m.freqHz = m.fit.freqHz;
        m.snrDb = b.snrDb;
        m.noiseVe = std::pow(10.0, -b.snrDb / 20.0);
        m.overload = b.peakDbfs > OVERLOAD_DBFS;
        if (id.bitErrors > MAX_BIT_ERRORS) { m.why = "decisions unlike the burst"; return m; }
        if (id.src != SRC_CRC && m.fit.peakVe > MAX_DECISION_PEAK) { m.why = "decisions not sure"; return m; }
        m.ok = true;
        return m;
    }

    // synchronisation of a slave or idle DM-MS to the master (EN 300 396-2 7.5, PDF p.34):
    // within +-250 Hz and 1/2 symbol of the signals received from the master during the
    // first multiframe after its initial synchronisation, +-100 Hz and 1/4 symbol afterwards.
    // The master is the sender of the bursts that are not slave messages; its frequency and
    // slot phase are averaged over its measured bursts. Both are measured with the same
    // receiver, so the reference of the SDR drops out.
    static constexpr double SYNC_DF_COARSE = 250.0, SYNC_DT_COARSE = 0.5, SYNC_DF_FINE = 100.0, SYNC_DT_FINE = 0.25;
    static constexpr double MULTIFRAME_S = 18.0 * 4.0 * 255.0 / 18000.0;   // 1.02 s

    // messages a DM-MS sends as slave or idle MS (EN 300 396-3): answers and requests to the master
    inline bool slaveMessage(int t) {
        return t == dmo::MSG_CONNECT || t == dmo::MSG_TX_REQUEST || t == dmo::MSG_PREEMPT || t == dmo::MSG_SDS_ACK ||
               t == dmo::MSG_TIMING_REQUEST;
    }

    struct SyncResult {
        uint32_t master = 0;      // 0: not a slave burst compared with a master
        double df = NAN;          // Hz, slave minus master
        double dt = NAN;          // symbols, slave minus master (within +-half a slot)
        bool fine = false;        // the master has sent for more than a multiframe: +-100 Hz / 1/4 symbol
        bool pass = false;
    };

    class SlaveSync {
    public:
        void reset() { ms = Master(); }
        // a measured burst (not overdriven) of sender ssi; msg: MAC message decoded in the
        // burst, -1 = none; sn1: sample of SN1 at dmo::FS (receiver timing); pos: fitted
        // position of SN1 in samples; freqHz: fitted carrier
        SyncResult burst(uint32_t ssi, int msg, uint64_t sn1, double pos, double freqHz) {
            SyncResult r;
            if (ssi == 0) { return r; }
            const double w = TWO_PI * std::fmod(pos, SLOT) / SLOT;
            if (slaveMessage(msg)) {
                if (ms.ssi != 0 && ms.ssi != ssi && ms.n >= 4 && sn1 < ms.last + (uint64_t)(2.0 * dmo::FS)) {
                    std::complex<double> u = std::polar(1.0, w) * std::conj(ms.ph);
                    r.master = ms.ssi;
                    r.df = freqHz - ms.f;
                    r.dt = std::arg(u) / TWO_PI * SLOT / dmo::SPS;
                    r.fine = sn1 > ms.since + (uint64_t)(MULTIFRAME_S * dmo::FS);
                    r.pass = std::fabs(r.df) <= (r.fine ? SYNC_DF_FINE : SYNC_DF_COARSE) && std::fabs(r.dt) <= (r.fine ? SYNC_DT_FINE : SYNC_DT_COARSE);
                }
                return r;
            }
            // a new master, a pause of 5 s or a jump of its timing (gap in the samples): start again
            bool jump = ms.n > 0 && std::fabs(std::arg(std::polar(1.0, w) * std::conj(ms.ph)) / TWO_PI * SLOT) > JUMP_SYM * dmo::SPS;
            if (ssi != ms.ssi || sn1 > ms.last + (uint64_t)(5.0 * dmo::FS) || jump) { ms = Master(); ms.ssi = ssi; ms.since = sn1; }
            const double a = ms.n == 0 ? 1.0 : (std::max)(0.05, 1.0 / (ms.n + 1));
            ms.f += a * (freqHz - ms.f);
            ms.ph = ms.n == 0 ? std::polar(1.0, w) : ms.ph * (1.0 - a) + std::polar(a, w);
            ms.ph /= (std::max)(std::abs(ms.ph), 1e-9);
            ms.n++;
            ms.last = sn1;
            return r;
        }

    private:
        static constexpr double SLOT = 255.0 * dmo::SPS;   // samples per slot
        static constexpr double TWO_PI = 6.283185307179586;
        static constexpr double JUMP_SYM = 2.0;           // master timing jump that restarts the average (symbols)
        struct Master {
            uint32_t ssi = 0;
            uint64_t since = 0, last = 0;   // first / last burst of this master
            int n = 0;
            double f = 0.0;
            std::complex<double> ph{ 0.0, 0.0 };   // slot phase as a phasor (one slot = one turn)
        } ms;
    };
}
