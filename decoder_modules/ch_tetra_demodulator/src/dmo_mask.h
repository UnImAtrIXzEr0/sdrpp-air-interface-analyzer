#pragma once
// Burst power and emissions close to the carrier of TETRA direct mode (DMO)
// transmitters, ETSI EN 300 396-2 V1.4.1:
//   - RF output power time mask, 6.4.6 (figure 7, table 6, PDF p.22): t1 = 16
//     symbols before SN0 at most +6 dBc, t3 = 15 symbols after SNmax at most
//     +3 dBc, outside t1..t3 Lmin = -70 dBc or -36 dBm, whichever is greater;
//     through the TETRA filter. Method of TS 100 394-1 V4.1.1 F.6.2.2 (PDF
//     p.174): power versus time averaged over 200 bursts, extended 5 symbols
//     before t1 and after t3, 0 dB = average power at the symbol times SN0..SNmax
//     averaged over the same bursts. The mask applies at the start of the first
//     and the end of the last of consecutive bursts: a side with another burst
//     (of any transmitter) closer than the window is not used.
//   - adjacent power during the useful part, 6.4.3.2.1 (table 3a / 3b, PDF p.19):
//     TETRA filter at +-25 / 50 / 75 kHz from the actual carrier, averaged over
//     the useful part (here: SN0..SNmax at twice the symbol rate, as TS 100 394-1
//     8.3) and over 200 bursts, relative to the power at the carrier.
//   - switching transients, 6.4.3.2.2 (PDF p.19/20): peak power through the
//     TETRA filter at +-25 kHz over t1 and t3, maximum hold.
//   - no requirement in excess of -36 dBm (6.4.3.2, 6.4.6): needs the transmit
//     power, which over the air only the user knows.
// No SDR++ dependencies: unit-testable (e2e/gen/test_dmo.cpp).

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>
#include "etsi_vem.h"

namespace dmo_mask {
    using cf = std::complex<float>;
    static constexpr int SPS = 8;                  // 144 kS/s grid of the burst receiver
    static constexpr int NSYM = 235;               // SN1..SN235; SNmax = SN235
    static constexpr int T1 = 16, T3 = 15;         // table 6 (normal and synchronization burst)
    static constexpr int EXT = 5;                  // F.6.2.2 b1: at least 5 symbols before t1 / after t3
    static constexpr int UP_N = (T1 + EXT) * SPS;  // samples before SN0
    static constexpr int DN_N = (T3 + EXT) * SPS;  // samples after SNmax
    static constexpr int TARGET = 200;             // F.6.2.2 b), TS 100 394-1 8.3
    static constexpr double T1_MAX_DBC = 6.0, T3_MAX_DBC = 3.0, LMIN_DBC = -70.0, ABS_DBM = -36.0;
    // ramp side unusable when another burst starts / ends closer than this to SN0 / SNmax
    static constexpr int NEIGHBOUR_SYM = T1 + EXT + 20;
    // a value within this much of the receiver floor is not judged (limited by the receiver)
    static constexpr double FLOOR_MARGIN_DB = 10.0;
    static constexpr double OFF[6] = { -75000.0, -50000.0, -25000.0, 25000.0, 50000.0, 75000.0 };

    // 6.4.3.2.1 table 3a (below 700 MHz) and 3b (above); classes 4, 4L, 5, 5L or other
    inline void acpLimits(double freqHz, bool class45, bool class1, double lim[3]) {
        if (freqHz < 700e6) {
            lim[0] = class45 ? -55.0 : -60.0;
            lim[1] = -70.0;
            lim[2] = -70.0;
        }
        else {
            // the note of table 3b (-70 dBc for power classes 1 and 1L) is not tied to a
            // row in EN 300 396-2 V1.4.1; read as written it holds for the table, so for
            // 50 and 75 kHz (at 25 kHz it would contradict the -55 dBc). The V+D table
            // (TS 100 394-1 table 7.3) ties its note to 75 kHz only.
            lim[0] = -55.0;
            lim[1] = class1 ? -70.0 : -65.0;
            lim[2] = class1 ? -70.0 : -65.0;
        }
    }
    // 6.4.3.2.2: -45 dBc for classes 4, 4L, 5, 5L, -50 dBc otherwise
    inline double transientLimit(bool class45) { return class45 ? -45.0 : -50.0; }
    // no requirement stricter than -36 dBm: relative limit for a known transmit power
    inline double withAbs(double limDbc, bool powerKnown, double powerDbm) {
        return powerKnown ? (std::max)(limDbc, ABS_DBM - powerDbm) : limDbc;
    }

    // one burst on the 144 kS/s grid: TETRA-filtered samples y (as dmo::Burst::y),
    // index of the symbol time of SN0 in y (rounded), receiver noise per sample
    // after the filter relative to the symbol power (NAN: not known)
    struct Ramp {
        double ref = 0.0;               // mean power at the symbol times SN0..SNmax
        bool up = false, dn = false;    // side usable (no neighbour, inside y)
        float pUp[UP_N] = {};           // SN0 - UP_N .. SN0 - 1
        float pDn[DN_N] = {};           // SNmax + 1 .. SNmax + DN_N
        double noiseRel = NAN;
    };
    inline bool ramp(const std::vector<cf>& y, int sn0, double noiseRel, Ramp& r) {
        const int snMax = sn0 + NSYM * SPS;
        if (sn0 < 0 || snMax >= (int)y.size()) { return false; }
        double s = 0.0;
        for (int k = 0; k <= NSYM; k++) { s += std::norm(y[(size_t)(sn0 + k * SPS)]); }
        r.ref = s / (NSYM + 1);
        if (!(r.ref > 0.0)) { return false; }
        r.noiseRel = noiseRel;
        r.up = sn0 - UP_N >= 0;
        if (r.up) { for (int i = 0; i < UP_N; i++) { r.pUp[i] = std::norm(y[(size_t)(sn0 - UP_N + i)]); } }
        r.dn = snMax + DN_N < (int)y.size();
        if (r.dn) { for (int i = 0; i < DN_N; i++) { r.pDn[i] = std::norm(y[(size_t)(snMax + 1 + i)]); } }
        return true;
    }

    // emissions close to the carrier from the 288 kS/s samples around one burst
    struct Close {
        bool ok = false;
        double ref = 0.0;               // power at the carrier, symbol times SN0..SNmax
        double off[6] = {};             // mean power at OFF[i] over the useful part
        double peakUp[2] = {}, peakDn[2] = {};   // peak at -25 / +25 kHz over t1 / t3
        bool up = false, dn = false;
    };
    class CloseMeter {
    public:
        static constexpr double FS2 = 288000.0;
        static constexpr int SPS2 = 2 * SPS;
        CloseMeter() : h(etsi_vem::tetraFilter(etsi_vem::FILTER_SYM, SPS2)) {}
        int half() const { return (int)h.size() / 2; }
        // x: 288 kS/s around the burst, sn0: position of SN0 in x (fractional),
        // carrierHz: carrier vs. the centre of x; up / dn: sides to measure
        Close measure(const std::vector<cf>& x, double sn0, double carrierHz, bool up, bool dn) const {
            Close c;
            const int n = (int)h.size(), hh = n / 2, W = (int)x.size();
            const int p0 = (int)std::lround(sn0), pMax = (int)std::lround(sn0 + (double)NSYM * SPS2);
            const int u0 = p0 - T1 * SPS2, d1 = pMax + T3 * SPS2;
            if (p0 - hh < 0 || pMax - hh + n > W) { return c; }
            auto taps = [&](double f) {
                const double w = 2.0 * etsi_vem::PI_D * f / FS2;
                std::vector<cf> g((size_t)n);
                for (int k = 0; k < n; k++) { g[(size_t)k] = h[(size_t)k] * cf((float)std::cos(-w * k), (float)std::sin(-w * k)); }
                return g;
            };
            auto dot = [&](const std::vector<cf>& g, int p) {
                float re = 0.0f, im = 0.0f;
                const cf* q = &x[(size_t)(p - hh)];
                for (int k = 0; k < n; k++) {
                    re += g[(size_t)k].real() * q[k].real() - g[(size_t)k].imag() * q[k].imag();
                    im += g[(size_t)k].real() * q[k].imag() + g[(size_t)k].imag() * q[k].real();
                }
                return (double)(re * re + im * im);
            };
            std::vector<cf> gc = taps(carrierHz);
            double r = 0.0;
            for (int k = 0; k <= NSYM; k++) { r += dot(gc, (int)std::lround(sn0 + (double)k * SPS2)); }
            c.ref = r / (NSYM + 1);
            if (!(c.ref > 0.0)) { return c; }
            for (int i = 0; i < 6; i++) {
                std::vector<cf> g = taps(carrierHz + OFF[i]);
                double s = 0.0;
                int ns = 0;
                for (int p = p0; p <= pMax; p += SPS2 / 2) { s += dot(g, p); ns++; }   // twice the symbol rate
                c.off[i] = s / ns;
                if (i == 2 || i == 3) {
                    const int side = i == 2 ? 0 : 1;
                    if (up && u0 - hh >= 0) {
                        c.up = true;
                        // every second sample (144 kS/s): far above the bandwidth of the filter
                        for (int p = u0; p < p0; p += 2) { c.peakUp[side] = (std::max)(c.peakUp[side], dot(g, p)); }
                    }
                    if (dn && d1 - hh + n <= W) {
                        c.dn = true;
                        for (int p = pMax + 2; p <= d1; p += 2) { c.peakDn[side] = (std::max)(c.peakDn[side], dot(g, p)); }
                    }
                }
            }
            c.ok = true;
            return c;
        }
    private:
        std::vector<float> h;
    };

    // results of one transmitter (dBc)
    struct Result {
        // time mask
        int nUp = 0, nDn = 0;
        double before = NAN, t1 = NAN, t3 = NAN, after = NAN;   // largest averaged power in each period
        double floorDbc = NAN;          // receiver noise after the filter, relative to the burst
        // profile for a graph: averaged power around SN0 (UP_N samples before, 2 symbols
        // after) and around SNmax (2 symbols before, DN_N samples after), dBc
        std::vector<float> profUp, profDn;
        // adjacent power and switching transients
        int nAcp = 0, nTrUp = 0, nTrDn = 0;
        double acp[6] = { NAN, NAN, NAN, NAN, NAN, NAN };
        double transient = NAN;         // maximum hold over t1 and t3, both sides
    };

    // averages of one transmitter over the last TARGET bursts (each side on its own)
    class Accum {
    public:
        void add(const Ramp& r, const Close& c) {
            if (r.up) { ups.push_back(r); if ((int)ups.size() > TARGET) { ups.pop_front(); } }
            if (r.dn) { dns.push_back(r); if ((int)dns.size() > TARGET) { dns.pop_front(); } }
            if (std::isfinite(r.noiseRel)) {
                noise.push_back(r.noiseRel);
                if ((int)noise.size() > TARGET) { noise.pop_front(); }
            }
            if (c.ok) {
                acps.push_back(c);
                if ((int)acps.size() > TARGET) { acps.pop_front(); }
                double rr = c.ref;
                if (c.up) { trMax = (std::max)(trMax, (std::max)(c.peakUp[0], c.peakUp[1]) / rr); nTrUp++; }
                if (c.dn) { trMax = (std::max)(trMax, (std::max)(c.peakDn[0], c.peakDn[1]) / rr); nTrDn++; }
            }
        }
        Result result() const {
            Result res;
            auto db = [](double v) { return 10.0 * std::log10((std::max)(v, 1e-30)); };
            res.nUp = (int)ups.size();
            res.nDn = (int)dns.size();
            if (!ups.empty()) {
                // F.6.2.2 b1 / b2: average power per sample over the bursts, 0 dB = average reference
                std::vector<double> a(UP_N, 0.0);
                double ref = 0.0;
                for (const Ramp& r : ups) { for (int i = 0; i < UP_N; i++) { a[(size_t)i] += r.pUp[i]; } ref += r.ref; }
                double b = -INFINITY, t = -INFINITY;
                res.profUp.resize(UP_N);
                for (int i = 0; i < UP_N; i++) {
                    double v = db(a[(size_t)i] / ref);
                    res.profUp[(size_t)i] = (float)v;
                    if (i < EXT * SPS) { b = (std::max)(b, v); } else { t = (std::max)(t, v); }
                }
                res.before = b;
                res.t1 = t;
            }
            if (!dns.empty()) {
                std::vector<double> a(DN_N, 0.0);
                double ref = 0.0;
                for (const Ramp& r : dns) { for (int i = 0; i < DN_N; i++) { a[(size_t)i] += r.pDn[i]; } ref += r.ref; }
                double t = -INFINITY, af = -INFINITY;
                res.profDn.resize(DN_N);
                for (int i = 0; i < DN_N; i++) {
                    double v = db(a[(size_t)i] / ref);
                    res.profDn[(size_t)i] = (float)v;
                    if (i < T3 * SPS) { t = (std::max)(t, v); } else { af = (std::max)(af, v); }
                }
                res.t3 = t;
                res.after = af;
            }
            if (!noise.empty()) {
                double s = 0.0;
                for (double v : noise) { s += v; }
                res.floorDbc = db(s / noise.size());
            }
            res.nAcp = (int)acps.size();
            if (!acps.empty()) {
                double r = 0.0, s[6] = { 0, 0, 0, 0, 0, 0 };
                for (const Close& c : acps) { r += c.ref; for (int i = 0; i < 6; i++) { s[i] += c.off[i]; } }
                for (int i = 0; i < 6; i++) { res.acp[i] = db(s[i] / r); }
            }
            res.nTrUp = nTrUp;
            res.nTrDn = nTrDn;
            if (nTrUp + nTrDn > 0) { res.transient = db(trMax); }
            return res;
        }
    private:
        std::deque<Ramp> ups, dns;
        std::deque<double> noise;
        std::deque<Close> acps;
        double trMax = 0.0;
        int nTrUp = 0, nTrDn = 0;
    };

    // verdicts: 1 within the mask, 0 outside, -1 not judged (too few bursts or
    // limited by the receiver), each with the limit used
    struct Verdict {
        int mask = -1, acp = -1, transient = -1;
        bool maskLimitedByRx = false, acpLimitedByRx = false;
        double lmin = LMIN_DBC, acpLim[3] = { 0, 0, 0 }, trLim = 0.0;
    };
    inline Verdict judge(const Result& r, double freqHz, bool class45, bool class1, bool powerKnown, double powerDbm) {
        Verdict v;
        v.lmin = withAbs(LMIN_DBC, powerKnown, powerDbm);
        double fl = std::isfinite(r.floorDbc) ? r.floorDbc : -INFINITY;
        if (r.nUp >= TARGET && r.nDn >= TARGET) {
            bool ramps = r.t1 <= T1_MAX_DBC && r.t3 <= T3_MAX_DBC;
            bool outside = r.before <= v.lmin && r.after <= v.lmin;
            if (!ramps) { v.mask = 0; }
            else if (outside) { v.mask = 1; }
            // above Lmin, but close to the floor of the receiver: the receiver may cause it
            else if ((std::max)(r.before, r.after) < fl + FLOOR_MARGIN_DB) { v.maskLimitedByRx = true; }
            else { v.mask = 0; }
        }
        double lim[3];
        acpLimits(freqHz, class45, class1, lim);
        for (int i = 0; i < 3; i++) { v.acpLim[i] = withAbs(lim[i], powerKnown, powerDbm); }
        if (r.nAcp >= TARGET) {
            bool pass = true, limited = false;
            for (int i = 0; i < 6; i++) {
                int k = i < 3 ? 2 - i : i - 3;   // -75 -50 -25 | +25 +50 +75 -> 25 / 50 / 75 kHz
                if (r.acp[i] > v.acpLim[k]) {
                    pass = false;
                    if (r.acp[i] < fl + FLOOR_MARGIN_DB) { limited = true; }
                }
            }
            if (pass) { v.acp = 1; }
            else if (limited) { v.acpLimitedByRx = true; }
            else { v.acp = 0; }
        }
        v.trLim = withAbs(transientLimit(class45), powerKnown, powerDbm);
        if (r.nTrUp >= TARGET && r.nTrDn >= TARGET) { v.transient = r.transient <= v.trLim ? 1 : 0; }
        return v;
    }

    // Measurement chain in the receiver: keeps the 288 kS/s input, takes every
    // burst of the 144 kS/s burst receiver (also those not measured: they are
    // neighbours), holds the last one until the next burst or a timeout shows
    // whether its ramp-down is free, then adds it to its transmitter.
    class Tracker {
    public:
        // delay288: input samples (288 kS/s) between the 144 kS/s output k and input 2k
        // (centre of the decimation filter: output k = input 2k - delay288, counted
        // from the last reset of the filter)
        explicit Tracker(int delay288 = 55) : dly(delay288) {}
        // now144: samples the burst receiver has taken so far (its count goes on after
        // a reset); the decimation filter must be reset together with this
        void reset(uint64_t now144) {
            gap(now144);
            acc.clear();
            finished.clear();
        }
        void clearResults() { acc.clear(); finished.clear(); }
        // the input is not contiguous (samples dropped): no burst may take a neighbour
        // or the samples from before the gap; the results stay
        void gap(uint64_t now144) {
            ring.clear();
            ringStart = total288;
            base288 = total288;
            base144 = now144;
            pend = Pending();
            havePrev = false;
        }
        void feed288(const cf* x, int n) {
            ring.insert(ring.end(), x, x + n);
            total288 += (uint64_t)n;
            if (ring.size() > RING) {
                size_t drop = ring.size() - RING;
                ring.erase(ring.begin(), ring.begin() + (long)drop);
                ringStart += drop;
            }
        }
        // sn1: absolute 144 kS/s index of SN1; y / t1: TETRA-filtered samples and the
        // fitted position of SN1 in them; measured: decoded, measured and not
        // overdriven (else only a neighbour); key: transmitter
        void burst(uint64_t sn1, const std::vector<cf>& y, double t1, double noiseRel, double carrierHz, bool measured, uint32_t key) {
            const uint64_t sn0 = sn1 - SPS;
            const uint64_t snMax = sn0 + (uint64_t)NSYM * SPS;
            if (pend.valid) {
                if (sn0 < pend.snMax + (uint64_t)NEIGHBOUR_SYM * SPS) { pend.r.dn = false; pend.c.dn = false; }
                finish();
            }
            Pending p;
            p.snMax = snMax;
            p.key = key;
            p.valid = measured;
            if (measured) {
                const double shift = t1 - std::round(t1);       // fitted timing vs. the integer SN1
                const int iSn0 = (int)std::lround(t1) - SPS;
                if (!ramp(y, iSn0, noiseRel, p.r)) { p.valid = false; }
                // 288 kS/s position of SN0
                const double pos = (double)base288 + 2.0 * ((double)(sn0 - base144) + shift) - (double)dly;
                const double rel = pos - (double)ringStart;
                const int hw = cm.half() + (T1 + 2) * 2 * SPS;
                const int64_t a = (int64_t)std::floor(rel) - hw;
                const int64_t b = (int64_t)std::ceil(rel) + (int64_t)NSYM * 2 * SPS + hw;
                if (p.valid && a >= 0 && b <= (int64_t)ring.size()) {
                    std::vector<cf> x(ring.begin() + a, ring.begin() + b);
                    p.c = cm.measure(x, rel - (double)a, carrierHz, true, true);
                }
                if (havePrev && sn0 < prevSnMax + (uint64_t)NEIGHBOUR_SYM * SPS) { p.r.up = false; p.c.up = false; }
            }
            havePrev = true;
            prevSnMax = snMax;
            pend = p;
        }
        // now144: samples the burst receiver has taken; a burst that close after the
        // pending one would have been reported by now (the receiver hands over a long
        // transmission in pieces of up to 0.5 s, dmo::BurstReceiver MAX_SEG)
        void poll(uint64_t now144) {
            if (pend.valid && now144 > pend.snMax + (uint64_t)LATENCY144) { finish(); }
        }
        bool has(uint32_t key) const { return acc.count(key) > 0; }
        // transmitters with a burst added since the last call
        std::vector<uint32_t> takeFinished() {
            std::vector<uint32_t> f;
            f.swap(finished);
            return f;
        }
        // emissions close to the carrier of the last burst given to burst() (ok = false if not measured)
        const Close& lastClose() const { return pend.c; }
        Result result(uint32_t key) const {
            auto it = acc.find(key);
            return it == acc.end() ? Result() : it->second.result();
        }
    private:
        static constexpr size_t RING = (size_t)(1.5 * 288000.0);
        static constexpr int LATENCY144 = (int)(0.6 * 144000.0) + (NEIGHBOUR_SYM + 2 * 255) * SPS;
        struct Pending {
            bool valid = false;
            uint64_t snMax = 0;
            uint32_t key = 0;
            Ramp r;
            Close c;
        };
        void finish() {
            if (pend.valid) {
                acc[pend.key].add(pend.r, pend.c);
                finished.push_back(pend.key);
            }
            pend.valid = false;
        }
        int dly;
        CloseMeter cm;
        std::vector<cf> ring;
        uint64_t ringStart = 0, total288 = 0;
        uint64_t base144 = 0, base288 = 0;   // first samples after the last reset of the decimation filter
        Pending pend;
        bool havePrev = false;
        uint64_t prevSnMax = 0;
        std::map<uint32_t, Accum> acc;
        std::vector<uint32_t> finished;
    };
}
