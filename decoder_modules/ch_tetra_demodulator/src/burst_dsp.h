#pragma once
// Signal processing of the burst analysis (no GUI / SDR++ dependencies, so it
// can be tested on its own): burst detection on the power envelope, averaged
// burst profile, and the figures derived from the averaged profile (the
// modulation of the single bursts averages out).

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>
#include "tx_analysis_math.h"
#include "etsi_ul_vem.h"

struct TetraBurstResult {
    int state = 0;                 // 0 no data, 1 no bursts (no transmission or continuous), 2 bursts
    bool continuous = false;
    float floorDbfs = -200.0f, topDbfs = -200.0f;
    uint64_t nFull = 0, nHalf = 0;
    float burstsPerSec = 0.0f;
    // figures of the averaged full-slot profile (half-slot if no full-slot bursts yet)
    bool fromHalf = false;
    int averaged = 0;
    float powerDbfs = -200.0f;
    float riseSym = NAN, fallSym = NAN;    // -20 dBc -> -1 dBc / -1 dBc -> -20 dBc
    float lengthSym = NAN;                 // between the -3 dB points
    float ripplePosDb = NAN, rippleNegDb = NAN;
    float offBeforeDbc = NAN, offAfterDbc = NAN;
    float floorDbc = NAN;                  // measurement floor relative to the burst
    std::vector<float> profileDbc;         // averaged profile, 1 point per sample, from -PRE
    double fs = 144000.0;
    double preS = 0.004;
    // symbol time of SN0 in the averaged profile, seconds from its start (from the
    // training sequences of the averaged bursts); NaN: no burst decoded
    double sn0S = NAN;
    // power between the bursts (uplink noise / interference), NaN = not measurable
    float gapDbfs = NAN;
    // switching transients: channel power at -50, -25, 0, +25, +50 kHz in
    // 1.8 ms windows at the ramp-up, in the middle and at the ramp-down,
    // relative to the channel power in the middle (dBc); [window][offset]
    bool transValid = false;
    int transN = 0;
    float transDbc[3][5] = {};
    float transFloorDbc[5] = {};
    // adjacent channel power due to modulation (TS 100 394-1 V4.1.1 7.1.3 / 8.3):
    // average power through the TETRA filter at -50, -25, +25, +50 kHz from the
    // nominal frequency, sampled at twice the symbol rate over the useful part
    // (SN0 .. SNmax) of the normal uplink bursts, relative to the power of the
    // same bursts at the symbol times (8.1); mean of the last acpN bursts.
    // +-75 kHz is outside the 144 kS/s tap.
    static constexpr int ACP_TARGET = 200;     // 8.3: 200 bursts
    int acpN = 0;
    float acpDbc[4] = { NAN, NAN, NAN, NAN };
    // switching transients (TS 100 394-1 V4.1.1 7.1.4 and 8.4, TS 100 392-2
    // V3.10.1 6.4.2.2.2): peak power through the TETRA filter at -25 / +25 kHz
    // over the ramp-up [0] and ramp-down [1] period, in dBc relative to the
    // mean channel power of the useful part.
    //  transPeakAvgDbc: peak of each burst, averaged over the bursts (8.4:
    //    200 bursts, results averaged) - the value judged against the limit
    //  transPeakDbc: maximum hold since the last reset (6.4.2.2.2)
    bool transPeakValid = false;
    float transPeakDbc[2][2] = { { NAN, NAN }, { NAN, NAN } };
    float transPeakAvgDbc[2][2] = { { NAN, NAN }, { NAN, NAN } };
    float transPeakFloorDbc = NAN;   // the same detector on a quiet stretch
    // receiver overload check (option, needs the DL tap): downlink power during
    // the bursts relative to just before / after them. A continuous downlink must
    // not change; a drop means the strong burst compresses the receiver.
    bool desenseValid = false;
    int desenseN = 0;
    float desenseDb = NAN;   // > 0: downlink weaker during the bursts
    // modulation accuracy and frequency error of the uplink bursts (ETSI
    // TS 100 394-1 V4.1.1, 10.1.3 and 10.2.1, see etsi_ul_vem.h), statistics
    // over the last TARGET measured bursts; limits "in any burst" apply to
    // the worst burst (the maxima)
    struct UlVem {
        static constexpr int TARGET = 200;   // TS 100 394-1 10.1.3 b), 10.2.1 b)
        bool on = false;
        bool cellKnown = false;    // scrambling code known: CRC-checked ideal symbols possible
        int n = 0;                 // bursts in the statistics
        uint64_t measured = 0, rejected = 0;
        int nNub1 = 0, nNub2 = 0, nCb = 0;
        int nCrc = 0, nPartial = 0, nDecision = 0;   // where S(k) came from
        double rmsMean = NAN, rmsMax = NAN;
        double peakMax = NAN;
        int peakMaxSym = -1;       // SN of the largest peak vector error
        int decisionOver = 0;      // bursts with S(k) from decisions and a peak > 0.3 (decisions less certain)
        double c0Mean = NAN, c0Max = NAN;
        double freqMean = NAN, freqStd = NAN, freqMaxAbs = NAN;   // Hz vs. the tap frequency
        double freqLo = NAN, freqHi = NAN;   // smallest and largest df of a burst (signed), for the error against the base station
        // shown separately: normal uplink bursts with training sequence 1 (TS 100
        // 394-1 10.1.1) with S(k) of every block CRC-checked (chk) or S(k) at least
        // partly from symbol decisions, e.g. speech (dec); other burst types (oth:
        // training sequence 2, control uplink bursts), which 10.1.1 does not measure
        struct Part {
            int n = 0;
            double rmsMean = NAN, rmsMax = NAN, peakMax = NAN;
            int peakMaxSym = -1;
            double c0Max = NAN;
        } chk, dec, oth;
    } ulVem;
};

class TetraBurstDsp {
public:
    static constexpr double FS = 144000.0;
    static constexpr double SYM = 18000.0;
    static constexpr double PRE = 0.004, POST = 0.017;

    static constexpr int TRANS_N = 256;                 // 1.78 ms windows
    static constexpr double TRANS_OFF[5] = { -50000.0, -25000.0, 0.0, 25000.0, 50000.0 };

    void reset() {
        for (int c = 0; c < 2; c++) { prof[c].clear(); pbAvg[c] = 0.0; nAvg[c] = 0; sn0Off[c] = 0.0; sn0N[c] = 0; }
        for (auto& w : transAcc) { for (auto& v : w) { v = 0.0; } }
        for (auto& v : transFloorAcc) { v = 0.0; }
        transCount = 0;
        transFloorCount = 0;
        for (auto& w : peakHold) { for (auto& v : w) { v = 0.0; } }
        for (auto& w : peakAvg) { for (auto& v : w) { v = 0.0; } }
        peakFloor = 0.0;
        peakRef = 0.0;
        peakN = 0;
        acpHist.clear();
        desenseDbAvg = 0.0;
        desenseCount = 0;
        acc = TetraBurstResult();
        recent.clear();
        processedValid = false;
        vemHist.clear();
        vemMeasured = 0;
        vemRejected = 0;
    }

    // modulation accuracy of the bursts: on/off, scrambling code of the cell
    // (0: not known) and samples per symbol of the SDR (sample clock)
    void setUlVem(bool on, uint32_t scr, double sps) {
        if (scr != vemScr) { vemHist.clear(); }
        vemOn = on;
        vemScr = scr;
        vemSps = sps > 0.0 ? sps : (double)etsi_vem::SPS;
    }

    const TetraBurstResult& result() const { return acc; }

    // x: the newest channel-filtered samples (x[0] has the absolute index
    // 'base'), nowS: a monotonic time in seconds. Windows may overlap; every
    // burst is taken once. raw: the same samples before the channel filter
    // (wide, for the switching transients; raw[k] belongs to x[k + rawDelay]),
    // dl: the downlink on the same time line as x, for the overload check (or null).
    void process(const std::vector<std::complex<float>>& x, uint64_t base, double nowS, int avgN,
                 const std::vector<std::complex<float>>* raw = nullptr, int rawDelay = 0,
                 const std::vector<std::complex<float>>* dl = nullptr) {
        curRaw = raw;
        curX = &x;
        curDl = (dl && dl->size() == x.size()) ? dl : nullptr;
        curRawDelay = rawDelay;
        const size_t W = x.size();
        const size_t SMOOTH = (size_t)(FS / SYM);           // one symbol
        const size_t preN = (size_t)(FS * PRE), postN = (size_t)(FS * POST);
        if (W < preN + postN + 4 * SMOOTH) { return; }
        if (!processedValid) { processed = base; processedValid = true; }
        std::vector<double> p(W), ps(W);
        for (size_t i = 0; i < W; i++) { p[i] = (double)std::norm(x[i]); }
        double run = 0.0;
        for (size_t i = 0; i < W; i++) {
            run += p[i];
            if (i >= SMOOTH) { run -= p[i - SMOOTH]; }
            ps[i] = run / (double)(std::min)(SMOOTH, i + 1);
        }
        // floor (10th percentile) and top (99.5th percentile)
        std::vector<double> srt(ps.begin() + SMOOTH, ps.end());
        size_t k10 = srt.size() / 10, k995 = (size_t)(srt.size() * 0.995);
        std::nth_element(srt.begin(), srt.begin() + k10, srt.end());
        double fl = srt[k10];
        std::nth_element(srt.begin(), srt.begin() + k995, srt.end());
        double top = srt[k995];
        double flDb = 10.0 * std::log10((std::max)(fl, 1e-30)), topDb = 10.0 * std::log10((std::max)(top, 1e-30));
        acc.floorDbfs = (float)flDb;
        acc.topDbfs = (float)topDb;
        if (acc.state == 0) { acc.state = 1; }
        acc.continuous = (topDb - flDb) < 10.0;
        // power between the bursts: everything more than 1 ms away from the
        // bursts (above the half-way level between floor and peak, in dB)
        {
            const size_t ms1g = (size_t)(FS * 0.001);
            double on = (topDb - flDb >= 12.0) ? std::pow(10.0, 0.1 * (flDb + 0.5 * (topDb - flDb))) : INFINITY;
            std::vector<char> busy(W, 0);
            size_t last = (size_t)-1;
            for (size_t k = 0; k < W; k++) { if (ps[k] >= on) { last = k; } if (last != (size_t)-1 && k - last <= ms1g) { busy[k] = 1; } }
            last = (size_t)-1;
            for (size_t k = W; k-- > 0;) { if (ps[k] >= on) { last = k; } if (last != (size_t)-1 && last - k <= ms1g) { busy[k] = 1; } }
            double sum = 0.0;
            size_t cnt = 0;
            for (size_t k = SMOOTH; k < W; k++) { if (!busy[k]) { sum += p[k]; cnt++; } }
            if (cnt > (size_t)(FS * 0.02)) { acc.gapDbfs = (float)(10.0 * std::log10((std::max)(sum / cnt, 1e-30))); }
            else if (topDb - flDb < 10.0) { acc.gapDbfs = NAN; }   // continuous signal, no gaps
            // floor of the transient windows: a quiet stretch
            if (curRaw && cnt > (size_t)(FS * 0.02)) {
                for (size_t k = SMOOTH; k + TRANS_N < W; k += TRANS_N) {
                    bool quiet = true;
                    for (size_t q = k; q < k + TRANS_N; q++) { if (busy[q]) { quiet = false; break; } }
                    if (!quiet) { continue; }
                    double cp[5];
                    if (!chanPowers(k, cp)) { break; }
                    for (int o = 0; o < 5; o++) { transFloorAcc[o] += cp[o]; }
                    transFloorCount++;
                    {
                        double pf = (std::max)(peakPower(k, k + TRANS_N, -25000.0), peakPower(k, k + TRANS_N, 25000.0));
                        peakFloor = (std::max)(peakFloor, pf);
                    }
                    break;
                }
            }
        }
        if (topDb - flDb >= 12.0) {
            double thr = std::pow(10.0, 0.1 * (flDb + 0.5 * (topDb - flDb)));
            size_t i = processed > base ? (size_t)(processed - base) : 0;
            i = (std::max)(i, preN + SMOOTH);
            const size_t quietN = (size_t)(FS * 0.001);
            // a mobile station's ramp can cross the threshold briefly before the
            // burst (short step, dip, then full power): dips shorter than 0.5 ms
            // belong to the burst, so its start is the first crossing
            const size_t dipN = (size_t)(FS * 0.0005);
            for (; i + postN < W; i++) {
                if (!(ps[i - 1] < thr && ps[i] >= thr)) { continue; }
                bool quiet = true;
                for (size_t k = i - quietN; k < i; k++) { if (ps[k] >= thr) { quiet = false; break; } }
                size_t j = i;
                while (j < W) {
                    while (j < W && ps[j] >= thr) { j++; }
                    size_t g = j;
                    while (g < W && g - j < dipN && ps[g] < thr) { g++; }
                    if (g < W && g - j < dipN) { j = g; } else { break; }
                }
                if (j >= W) { break; }
                double d = (double)(j - i) / FS;
                if (quiet && d >= 0.003 && d <= 0.016) { addBurst(ps, p, i, j, fl, d > 0.009 ? 0 : 1, avgN, nowS); }
                i = j;
            }
        }
        processed = base + (W - postN);
        while (!recent.empty() && nowS - recent.front() > 5.0) { recent.pop_front(); }
        acc.burstsPerSec = (float)recent.size() / 5.0f;
        if (acc.nFull + acc.nHalf > 0) { acc.state = 2; }
        int c = prof[0].empty() ? 1 : 0;
        acc.fromHalf = c == 1;
        if (!prof[c].empty()) { evaluate(c, fl); }
        acc.fs = FS;
        acc.preS = PRE;
        acc.sn0S = sn0N[c] > 0 ? PRE + sn0Off[c] / FS : NAN;
        vemResult();
        curX = nullptr;
        if (desenseCount > 0) {
            acc.desenseValid = desenseCount >= 3;
            acc.desenseN = desenseCount;
            acc.desenseDb = (float)desenseDbAvg;
        }
        if (peakN > 0) {
            acc.transPeakValid = true;
            for (int r = 0; r < 2; r++) {
                for (int o = 0; o < 2; o++) {
                    acc.transPeakDbc[r][o] = (float)(10.0 * std::log10((std::max)(peakHold[r][o], 1e-30)));
                    acc.transPeakAvgDbc[r][o] = (float)(10.0 * std::log10((std::max)(peakAvg[r][o], 1e-30)));
                }
            }
            acc.transPeakFloorDbc = (peakFloor > 0.0 && peakRef > 0.0) ? (float)(10.0 * std::log10(peakFloor / peakRef)) : NAN;
        }
        acc.acpN = (int)acpHist.size();
        if (!acpHist.empty()) {
            // 8.3: adjacent power averaged over the bursts, referred to the output
            // power averaged over the same bursts
            double s[5] = { 0.0, 0.0, 0.0, 0.0, 0.0 };
            for (const auto& o : acpHist) { for (int k = 0; k < 5; k++) { s[k] += o[k]; } }
            for (int k = 0; k < 4; k++) { acc.acpDbc[k] = (float)(10.0 * std::log10((std::max)(s[1 + k], 1e-30) / s[0])); }
        }
        if (transCount > 0) {
            acc.transValid = true;
            acc.transN = transCount;
            double ref = transAcc[1][2] / transCount;
            for (int w = 0; w < 3; w++) {
                for (int o = 0; o < 5; o++) { acc.transDbc[w][o] = (float)(10.0 * std::log10((std::max)(transAcc[w][o] / transCount, 1e-30) / (std::max)(ref, 1e-30))); }
            }
            for (int o = 0; o < 5; o++) {
                acc.transFloorDbc[o] = transFloorCount ? (float)(10.0 * std::log10((std::max)(transFloorAcc[o] / transFloorCount, 1e-30) / (std::max)(ref, 1e-30))) : NAN;
            }
        }
    }

private:
    // one burst between the threshold crossings i (rising) and j (falling)
    void addBurst(const std::vector<double>& ps, const std::vector<double>& p, size_t i, size_t j, double fl, int cls, int avgN, double nowS) {
        const size_t W = ps.size();
        const size_t ms05 = (size_t)(FS * 0.0005), ms1 = (size_t)(FS * 0.001);
        const size_t preN = (size_t)(FS * PRE), profN = preN + (size_t)(FS * POST);
        if (j <= i + 2 * ms05 + 8) { return; }
        double sum = 0.0;
        for (size_t k = i + ms05; k < j - ms05; k++) { sum += p[k]; }
        double pb = sum / (double)((j - ms05) - (i + ms05));
        if (!(pb > fl * 10.0)) { return; }
        // align on the -3 dB point of the rising edge
        size_t lo = i > ms1 ? i - ms1 : 0;
        size_t a50 = lo;
        while (a50 < j && ps[a50] < 0.5 * pb) { a50++; }
        if (a50 < preN || a50 - preN + profN > W) { return; }
        int& n = nAvg[cls];
        n = (std::min)(n + 1, (std::max)(1, avgN));
        double a = 1.0 / n;
        std::vector<double>& pr = prof[cls];
        if (pr.size() != profN) { pr.assign(profN, 0.0); n = 1; a = 1.0; sn0N[cls] = 0; }
        for (size_t k = 0; k < profN; k++) { pr[k] += a * (ps[a50 - preN + k] / pb - pr[k]); }
        pbAvg[cls] = n == 1 ? pb : pbAvg[cls] + a * (pb - pbAvg[cls]);
        if (cls == 0) { acc.nFull++; } else { acc.nHalf++; }
        recent.push_back(nowS);
        double symT1 = NAN;
        if (vemOn && curX) {
            // symbol time of SN0 against the alignment point of the profile, for the
            // time mask (TS 100 392-2 6.4.5: t1 ends at SN0, t3 starts at SNmax).
            // ps is a causal mean over one symbol: it lags x by (SMOOTH - 1) / 2 samples
            double t1 = vemBurst(0.5 * (double)(i + j), cls == 0 ? 2 : 1, cls == 0);
            symT1 = t1;
            if (!std::isnan(t1)) {
                const double s8 = FS / SYM;
                double off = (t1 - s8 + 0.5 * (s8 - 1.0)) - (double)a50;
                sn0N[cls] = (std::min)(sn0N[cls] + 1, (std::max)(1, avgN));
                sn0Off[cls] += (off - sn0Off[cls]) / sn0N[cls];
            }
        }
        // overload check: downlink power in the useful part of the burst vs.
        // 1..3 ms before and after it (the downlink is continuous)
        if (curDl && i >= 3 * ms1 && j + 3 * ms1 < W) {
            const std::vector<std::complex<float>>& d = *curDl;
            double in = 0.0, out = 0.0;
            size_t nIn = 0, nOut = 0;
            for (size_t k = i + ms05; k < j - ms05; k++) { in += std::norm(d[k]); nIn++; }
            for (size_t k = i - 3 * ms1; k < i - ms1; k++) { out += std::norm(d[k]); nOut++; }
            for (size_t k = j + ms1; k < j + 3 * ms1; k++) { out += std::norm(d[k]); nOut++; }
            if (nIn && nOut && in > 0.0 && out > 0.0) {
                double db = 10.0 * std::log10((out / nOut) / (in / nIn));
                desenseCount = (std::min)(desenseCount + 1, 1000000);
                int nn = (std::min)(desenseCount, 20);
                desenseDbAvg += (db - desenseDbAvg) / nn;
            }
        }
        // adjacent channel power due to modulation (8.3): useful part of the normal
        // uplink bursts only, so the ramps (switching transients, 8.4) stay out
        if (curRaw && cls == 0 && !std::isnan(symT1)) {
            const double s8 = FS / SYM;
            const double sn0 = symT1 - s8 - (double)curRawDelay;   // raw index of SN0
            const int NS = etsi_ul_vem::symbols(etsi_ul_vem::UL_NUB1);   // SNmax
            std::array<double, 5> one = { 0.0, 0.0, 0.0, 0.0, 0.0 };
            bool ok = true;
            for (int k = 0; k <= NS && ok; k++) {
                double v = filtPower(std::lround(sn0 + (double)k * s8), 0.0);
                if (v < 0.0) { ok = false; } else { one[0] += v; }
            }
            one[0] /= (double)(NS + 1);
            static const int OFFS[4] = { 0, 1, 3, 4 };   // TRANS_OFF without the own channel
            for (int o = 0; o < 4 && ok; o++) {
                for (int k = 0; k <= 2 * NS && ok; k++) {
                    double v = filtPower(std::lround(sn0 + 0.5 * (double)k * s8), TRANS_OFF[OFFS[o]]);
                    if (v < 0.0) { ok = false; } else { one[1 + o] += v; }
                }
                one[1 + o] /= (double)(2 * NS + 1);
            }
            if (ok && one[0] > 0.0) {
                acpHist.push_back(one);
                while ((int)acpHist.size() > TetraBurstResult::ACP_TARGET) { acpHist.pop_front(); }
            }
        }
        // switching transients (full-slot bursts): windows centred at the rising
        // and falling -3 dB points and in the middle
        if (curRaw && cls == 0) {
            size_t b50 = (std::min)(W - 1, j + ms1);
            while (b50 > a50 && ps[b50] < 0.5 * pb) { b50--; }
            size_t cen[3] = { a50, (a50 + b50) / 2, b50 };
            double cp[3][5];
            bool ok = true;
            for (int w = 0; w < 3 && ok; w++) {
                if (cen[w] < (size_t)(TRANS_N / 2)) { ok = false; break; }
                ok = chanPowers(cen[w] - TRANS_N / 2, cp[w]);
            }
            if (ok) {
                for (int w = 0; w < 3; w++) { for (int o = 0; o < 5; o++) { transAcc[w][o] += cp[w][o]; } }
                transCount++;
            }
            // peak (max hold) through the TETRA filter over t1 / t3 (16 / 15
            // symbols, table 6.8) plus 2 symbols, and the mean channel power of
            // the useful part as reference
            {
                const size_t s8 = (size_t)(FS / SYM);
                double ref = meanPower(a50 + 4 * s8, b50 > 4 * s8 ? b50 - 4 * s8 : b50);
                if (ref > 0.0 && a50 > 18 * s8) {
                    size_t u0 = a50 - 18 * s8, u1 = a50 + 2 * s8, d0 = b50 > 2 * s8 ? b50 - 2 * s8 : b50, d1 = b50 + 17 * s8;
                    double pk[2][2] = { { peakPower(u0, u1, -25000.0), peakPower(u0, u1, 25000.0) },
                                        { peakPower(d0, d1, -25000.0), peakPower(d0, d1, 25000.0) } };
                    if (pk[0][0] >= 0.0 && pk[1][1] >= 0.0) {
                        // running mean over the last avgN bursts, like the averaged profile
                        int na = (std::min)(peakN + 1, (std::max)(1, avgN));
                        for (int r = 0; r < 2; r++) {
                            for (int o = 0; o < 2; o++) {
                                peakHold[r][o] = (std::max)(peakHold[r][o], pk[r][o] / ref);
                                peakAvg[r][o] = peakN ? peakAvg[r][o] + (pk[r][o] / ref - peakAvg[r][o]) / na : pk[r][o] / ref;
                            }
                        }
                        peakRef = peakN ? peakRef + (ref - peakRef) / (peakN + 1) : ref;
                        peakN++;
                    }
                }
            }
        }
    }

    // figures from the averaged profile of class c
    void evaluate(int c, double floorLin) {
        const std::vector<double>& pr = prof[c];
        const size_t n = pr.size();
        const size_t preN = (size_t)(FS * PRE), sym = (size_t)(FS / SYM);
        const size_t ms15 = (size_t)(FS * 0.0015), ms3 = (size_t)(FS * 0.003), ms05 = (size_t)(FS * 0.0005);
        acc.averaged = nAvg[c];
        double pb = pbAvg[c];
        acc.powerDbfs = (float)(10.0 * std::log10((std::max)(pb, 1e-30)));
        // -3 dB points (profile is normalised to the burst power)
        size_t a = preN > sym ? preN - sym : 0;
        while (a < n && pr[a] < 0.5) { a++; }
        size_t b = n - 1;
        while (b > a && pr[b] < 0.5) { b--; }
        if (b <= a + 4 * sym) { return; }
        // reference: mean of the useful part
        double ref = 0.0;
        size_t u0 = a + ms05, u1 = b > ms05 ? b - ms05 : b;
        if (u1 <= u0) { return; }
        for (size_t k = u0; k < u1; k++) { ref += pr[k]; }
        ref /= (double)(u1 - u0);
        auto at = [&](size_t k) { return pr[k] / ref; };
        // -3 dB length with linear interpolation
        auto cross = [&](size_t k0, size_t k1, double lvl) {   // crossing between k0 and k1 (adjacent)
            double y0 = at(k0), y1 = at(k1);
            return (y1 == y0) ? (double)k0 : (double)k0 + (lvl - y0) / (y1 - y0) * ((double)k1 - (double)k0);
        };
        double xa = a > 0 ? cross(a - 1, a, 0.5) : (double)a;
        double xb = b + 1 < n ? cross(b, b + 1, 0.5) : (double)b;
        acc.lengthSym = (float)((xb - xa) / FS * SYM);
        bool floorOk = floorLin < 0.003 * pb;   // floor at least 25 dB below the burst
        // ramp up: last sample below -20 dBc before the edge, first above -1 dBc
        size_t r90 = a; while (r90 < b && at(r90) < 0.794) { r90++; }
        size_t r10 = a; while (r10 > 0 && at(r10) >= 0.01) { r10--; }
        size_t f90 = b; while (f90 > a && at(f90) < 0.794) { f90--; }
        size_t f10 = b; while (f10 + 1 < n && at(f10) >= 0.01) { f10++; }
        acc.riseSym = floorOk ? (float)((double)(r90 - r10) / FS * SYM) : NAN;
        acc.fallSym = floorOk ? (float)((double)(f10 - f90) / FS * SYM) : NAN;
        // ripple of the useful part, one symbol away from the -1 dB points
        if (f90 > r90 + 4 * sym) {
            double mx = 0.0, mn = 1e300;
            for (size_t k = r90 + sym; k < f90 - sym; k++) { mx = (std::max)(mx, at(k)); mn = (std::min)(mn, at(k)); }
            acc.ripplePosDb = (float)(10.0 * std::log10(mx));
            acc.rippleNegDb = (float)(10.0 * std::log10((std::max)(mn, 1e-30)));
        }
        // power outside: 3 .. 1.5 ms before the rising and after the falling -3 dB point
        size_t ia = (size_t)xa, ib = (size_t)xb;
        if (ia >= ms3) {
            double s = 0.0;
            for (size_t k = ia - ms3; k < ia - ms15; k++) { s += at(k); }
            acc.offBeforeDbc = (float)(10.0 * std::log10((std::max)(s / (double)(ms3 - ms15), 1e-30)));
        }
        if (ib + ms3 < n) {
            double s = 0.0;
            for (size_t k = ib + ms15; k < ib + ms3; k++) { s += at(k); }
            acc.offAfterDbc = (float)(10.0 * std::log10((std::max)(s / (double)(ms3 - ms15), 1e-30)));
        }
        acc.floorDbc = (float)(10.0 * std::log10((std::max)(floorLin, 1e-30) / (pb * ref)));
        acc.profileDbc.resize(n);
        for (size_t k = 0; k < n; k++) { acc.profileDbc[k] = (float)(10.0 * std::log10((std::max)(at(k), 1e-12))); }
    }

    // channel powers (TETRA filter weighting) at TRANS_OFF in a TRANS_N window
    // starting at filtered index k (raw samples)
    // TETRA filter (root raised cosine 0.35, 33 symbols) for the peak detector
    const std::vector<float>& rrc() {
        if (rrcTaps.empty()) {
            const int sps = 8, n = 33 * sps + 1;
            const double a = 0.35;
            rrcTaps.resize(n);
            double sum = 0.0;
            for (int i = 0; i < n; i++) {
                double t = (double)(i - n / 2) / sps, v;
                if (std::fabs(t) < 1e-9) { v = 1.0 - a + 4.0 * a / TxMath::PI; }
                else if (std::fabs(std::fabs(t) - 1.0 / (4.0 * a)) < 1e-9) {
                    v = a / std::sqrt(2.0) * ((1 + 2 / TxMath::PI) * std::sin(TxMath::PI / (4 * a)) + (1 - 2 / TxMath::PI) * std::cos(TxMath::PI / (4 * a)));
                }
                else { v = (std::sin(TxMath::PI * t * (1 - a)) + 4 * a * t * std::cos(TxMath::PI * t * (1 + a))) / (TxMath::PI * t * (1 - (4 * a * t) * (4 * a * t))); }
                rrcTaps[i] = (float)v;
                sum += v;
            }
            for (auto& v : rrcTaps) { v = (float)(v / sum); }
        }
        return rrcTaps;
    }
    // |y|^2 through the TETRA filter centred at offset 'f' at the filtered-sample position k (x indices)
    double filtPower(long r, double f) {
        // taps shifted to the offset (the common phase drops out of |y|^2)
        int key = (int)std::lround(f);
        std::vector<std::complex<float>>& hc = rrcShift[key];
        if (hc.empty()) {
            const std::vector<float>& h = rrc();
            hc.resize(h.size());
            for (size_t j = 0; j < h.size(); j++) { hc[j] = std::polar(h[j], (float)(-2.0 * TxMath::PI * f * (double)j / FS)); }
        }
        const long n = (long)hc.size(), half = n / 2;
        if (r - half < 0 || r + half >= (long)curRaw->size()) { return -1.0; }
        std::complex<float> acc(0.0f, 0.0f);
        const std::complex<float>* x = &(*curRaw)[(size_t)(r - half)];
        for (long j = 0; j < n; j++) { acc += hc[j] * x[j]; }
        return (double)std::norm(acc);
    }
    // maximum over x indices [k0, k1) (every sample), -1 if outside the raw buffer
    double peakPower(size_t k0, size_t k1, double f) {
        if (!curRaw) { return -1.0; }
        double mx = -1.0;
        for (size_t k = k0; k < k1; k++) { mx = (std::max)(mx, filtPower((long)k - curRawDelay, f)); }
        return mx;
    }
    // mean at offset 0 over x indices [k0, k1), every symbol
    double meanPower(size_t k0, size_t k1) {
        if (!curRaw || k1 <= k0) { return -1.0; }
        double s = 0.0;
        int n = 0;
        for (size_t k = k0; k < k1; k += 8) {
            double p = filtPower((long)k - curRawDelay, 0.0);
            if (p < 0.0) { return -1.0; }
            s += p;
            n++;
        }
        return n ? s / n : -1.0;
    }

    bool chanPowers(size_t k, double out[5]) {
        if (!curRaw) { return false; }
        long r0 = (long)k - curRawDelay;
        if (r0 < 0 || r0 + TRANS_N > (long)curRaw->size()) { return false; }
        if (transWin.empty()) {
            transWin.resize(TRANS_N);
            for (int i = 0; i < TRANS_N; i++) {
                double t = 2.0 * TxMath::PI * i / (TRANS_N - 1);   // Blackman-Harris: low leakage into the adjacent channels
                transWin[i] = (float)(0.35875 - 0.48829 * std::cos(t) + 0.14128 * std::cos(2 * t) - 0.01168 * std::cos(3 * t));
            }
        }
        std::vector<std::complex<float>> buf(TRANS_N);
        for (int i = 0; i < TRANS_N; i++) { buf[i] = (*curRaw)[(size_t)(r0 + i)] * transWin[i]; }
        TxMath::fft(buf);
        for (int o = 0; o < 5; o++) {
            double sum = 0.0;
            for (int b = 0; b < TRANS_N; b++) {
                double f = (b < TRANS_N / 2 ? b : b - TRANS_N) * FS / TRANS_N;
                double w = TxMath::rcWeight(f - TRANS_OFF[o]);
                if (w > 0.0) { sum += w * std::norm(buf[b]); }
            }
            out[o] = sum;
        }
        return true;
    }

    // one burst: centre (x index) and length class (2 full, 1 half slot)
    // returns the sample position of the symbol time of SN1 when the training
    // sequence of the expected burst type was found (full: normal uplink burst),
    // else NaN
    double vemBurst(double centre, int length, bool full) {
        etsi_ul_vem::Meas m = etsi_ul_vem::measureBurst(*curX, centre, length, vemScr, vemSps);
        double t1 = (m.found != etsi_ul_vem::UL_NONE && (m.found != etsi_ul_vem::UL_CB) == full) ? m.t1 : NAN;
        if (!m.ok) { vemRejected++; return t1; }
        vemMeasured++;
        vemHist.push_back(m);
        while ((int)vemHist.size() > TetraBurstResult::UlVem::TARGET) { vemHist.pop_front(); }
        return t1;
    }
    void vemResult() {
        TetraBurstResult::UlVem r;
        r.on = vemOn;
        r.cellKnown = vemScr != 0;
        r.measured = vemMeasured;
        r.rejected = vemRejected;
        r.n = (int)vemHist.size();
        if (r.n > 0) {
            double sr = 0.0, sc = 0.0, sf = 0.0, sff = 0.0;
            r.rmsMax = r.peakMax = r.c0Max = r.freqMaxAbs = 0.0;
            r.freqLo = INFINITY; r.freqHi = -INFINITY;
            for (const etsi_ul_vem::Meas& m : vemHist) {
                if (m.type == etsi_ul_vem::UL_NUB1) { r.nNub1++; } else if (m.type == etsi_ul_vem::UL_NUB2) { r.nNub2++; } else { r.nCb++; }
                if (m.src == etsi_ul_vem::SRC_CRC) { r.nCrc++; } else if (m.src == etsi_ul_vem::SRC_PARTIAL) { r.nPartial++; } else { r.nDecision++; }
                sr += m.fit.rmsVe;
                sc += m.fit.residualCarrier;
                sf += m.freqHz;
                sff += m.freqHz * m.freqHz;
                r.rmsMax = (std::max)(r.rmsMax, m.fit.rmsVe);
                r.c0Max = (std::max)(r.c0Max, m.fit.residualCarrier);
                r.freqMaxAbs = (std::max)(r.freqMaxAbs, std::fabs(m.freqHz));
                r.freqLo = (std::min)(r.freqLo, m.freqHz); r.freqHi = (std::max)(r.freqHi, m.freqHz);
                if (m.fit.peakVe > r.peakMax) { r.peakMax = m.fit.peakVe; r.peakMaxSym = m.fit.peakSym + 1; }
                if (m.src != etsi_ul_vem::SRC_CRC && m.fit.peakVe > 0.3) { r.decisionOver++; }
            }
            r.rmsMean = sr / r.n;
            r.c0Mean = sc / r.n;
            r.freqMean = sf / r.n;
            r.freqStd = r.n > 1 ? std::sqrt((std::max)(0.0, (sff - sf * sf / r.n) / (r.n - 1))) : 0.0;
            for (const etsi_ul_vem::Meas& m : vemHist) {
                TetraBurstResult::UlVem::Part& p = m.type != etsi_ul_vem::UL_NUB1 ? r.oth : m.src == etsi_ul_vem::SRC_CRC ? r.chk : r.dec;
                if (p.n++ == 0) { p.rmsMean = p.rmsMax = p.peakMax = p.c0Max = 0.0; }
                p.rmsMean += m.fit.rmsVe;
                p.rmsMax = (std::max)(p.rmsMax, m.fit.rmsVe);
                p.c0Max = (std::max)(p.c0Max, m.fit.residualCarrier);
                if (m.fit.peakVe > p.peakMax) { p.peakMax = m.fit.peakVe; p.peakMaxSym = m.fit.peakSym + 1; }
            }
            if (r.chk.n > 0) { r.chk.rmsMean /= r.chk.n; }
            if (r.dec.n > 0) { r.dec.rmsMean /= r.dec.n; }
            if (r.oth.n > 0) { r.oth.rmsMean /= r.oth.n; }
        }
        acc.ulVem = r;
    }

    const std::vector<std::complex<float>>* curX = nullptr;
    bool vemOn = false;
    uint32_t vemScr = 0;
    double vemSps = etsi_vem::SPS;
    std::deque<etsi_ul_vem::Meas> vemHist;
    uint64_t vemMeasured = 0, vemRejected = 0;
    const std::vector<std::complex<float>>* curRaw = nullptr;
    const std::vector<std::complex<float>>* curDl = nullptr;
    double desenseDbAvg = 0.0;
    int desenseCount = 0;
    int curRawDelay = 0;
    double transAcc[3][5] = {};
    double transFloorAcc[5] = {};
    int transCount = 0, transFloorCount = 0;
    std::vector<float> transWin;
    std::vector<float> rrcTaps;
    std::map<int, std::vector<std::complex<float>>> rrcShift;
    double peakHold[2][2] = {};
    double peakAvg[2][2] = {};
    double peakFloor = 0.0, peakRef = 0.0;
    int peakN = 0;

    std::vector<double> prof[2];   // 0 full slot, 1 half slot (linear, normalised per burst)
    double pbAvg[2] = { 0.0, 0.0 };
    int nAvg[2] = { 0, 0 };
    std::deque<std::array<double, 5>> acpHist;   // per burst: own channel, then -50, -25, +25, +50 kHz
    double sn0Off[2] = { 0.0, 0.0 };   // mean (SN0 - alignment point) in samples, per class
    int sn0N[2] = { 0, 0 };
    TetraBurstResult acc;
    std::deque<double> recent;
    uint64_t processed = 0;
    bool processedValid = false;
};
