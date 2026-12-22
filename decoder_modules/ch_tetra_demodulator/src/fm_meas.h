#pragma once
// Analogue FM voice transmitters: receiver and measurements on the 144 kS/s samples
// of the analysis tap, centred on the nominal (VFO) frequency.
//  - ETSI EN 300 086 V2.1.2: frequency error in the absence of modulation (7.1,
//    table 2), maximum permissible frequency deviation (7.4, table 3), adjacent and
//    alternate channel power (7.5; filter of annex B, table B.1)
//  - ETSI TS 103 236 V1.1.1: CTCSS frequencies (table 1) within +-0.75 % (6.1.3),
//    deviation of CTCSS / DCS (6.2.3, table 3), DCS codewords (4.2) and data rate
//    within +-2 % (6.3.3); the maximum deviation includes the signalling (6.8)
// Without a limit in these standards (shown only): test tone deviation, distortion and
// SINAD, hum and noise, tone burst 1750 Hz.
// Amateur radio equipment is not subject to these standards: reference only.
//
// Signal path: channel filter -> 48 kS/s -> frequency discriminator -> low pass 6 kHz
// (response of the discriminator corrected). Everything works on blocks of 20 ms; a
// block counts only when the carrier is there from 100 ms before to 100 ms after it, so
// the switching of the transmitter is not taken for deviation.
// FM has a constant envelope: the fluctuation of the envelope behind the channel filter
// is the noise, independent of the modulation. From it follow the squelch and the error
// noise causes in the peak deviation.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <vector>

namespace fm {
    using cf = std::complex<float>;
    constexpr double PI = 3.14159265358979323846;
    constexpr double FS_IN = 144000.0;
    constexpr double FS = 48000.0;                 // discriminator
    constexpr int BLK_IN = 2880;                   // 20 ms at 144 kS/s
    constexpr int BLK = BLK_IN / 3;                // 20 ms at 48 kS/s
    constexpr double BLK_S = 0.02;
    constexpr int GUARD = 5;                       // blocks left out after switching on and before off
    constexpr double AF_W = 6000.0;                // low pass behind the discriminator: flat up to here
    constexpr double AF_NW = 7000.0;               // and its noise bandwidth (-6 dB)

    enum Raster { R12_5 = 0, R25 = 1 };

    // ---- limits ----
    inline double mpfdHz(int raster) { return raster == R25 ? 5000.0 : 2500.0; }          // EN 300 086 table 3
    inline double subLoHz(int raster) { return raster == R25 ? 400.0 : 300.0; }           // TS 103 236 table 3
    inline double subHiHz(int raster) { return raster == R25 ? 800.0 : 500.0; }
    constexpr double CTCSS_TOL_PCT = 0.75;         // TS 103 236 6.1.3
    constexpr double DCS_RATE = 134.4;             // bit/s
    constexpr double DCS_TOL_PCT = 2.0;            // 6.3.3
    constexpr double ACP_ADJ_DBC = -60.0, ACP_ALT_DBC = -70.0, ACP_DBM = -37.0;   // EN 300 086 7.5.3
    constexpr double ACP_TONE_HZ = 1250.0;         // 7.5.2 d)
    // EN 300 086 table 2, normal conditions; base: base station (only different at
    // 12.5 kHz). 0: no value specified
    inline double freqLimitHz(double fHz, int raster, bool base) {
        const double f = fHz / 1e6;
        if (f > 1000.0) { return 0.0; }
        if (f < 47.0) { return 600.0; }
        if (raster == R25) { return f <= 137.0 ? 1350.0 : f <= 500.0 ? 2000.0 : 2500.0; }
        if (f <= 137.0) { return 1000.0; }
        if (f <= 500.0) { return base ? 1000.0 : 1500.0; }
        return base ? 1500.0 : 2500.0;
    }

    // ---- CTCSS: TS 103 236 table 1 ----
    constexpr double CTCSS[] = { 67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4, 100.0,
                                 103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 151.4,
                                 156.7, 162.2, 167.9, 173.8, 179.9, 186.2, 192.8, 203.5, 210.7, 218.1, 225.7, 233.6,
                                 241.8, 250.3 };
    constexpr int N_CTCSS = (int)(sizeof(CTCSS) / sizeof(CTCSS[0]));
    // in use, but not in table 1
    constexpr double CTCSS_X[] = { 150.0, 159.8, 165.5, 171.3, 177.3, 183.5, 189.9, 196.6, 199.5, 206.5, 229.1, 254.1 };
    constexpr int N_CTCSS_X = (int)(sizeof(CTCSS_X) / sizeof(CTCSS_X[0]));
    // nearest nominal frequency; std: in table 1
    inline double ctcssNominal(double f, bool& std) {
        double best = CTCSS[0];
        for (double c : CTCSS) { if (std::fabs(f - c) < std::fabs(f - best)) { best = c; } }
        std = true;
        if (std::fabs(f / best - 1.0) * 100.0 > CTCSS_TOL_PCT) {
            for (double c : CTCSS_X) { if (std::fabs(f / c - 1.0) * 100.0 <= CTCSS_TOL_PCT && std::fabs(f - c) < std::fabs(f - best)) { best = c; std = false; } }
        }
        return best;
    }

    // ---- DCS: TS 103 236 4.2 ----
    // table 2 (octal codes)
    constexpr int DCS_CODES[] = {
        0023, 0025, 0026, 0031, 0032, 0043, 0047, 0051, 0054, 0065, 0071, 0072, 0073, 0074, 0114, 0115, 0116, 0125, 0131,
        0132, 0134, 0143, 0152, 0155, 0156, 0162, 0165, 0172, 0174, 0205, 0223, 0226, 0243, 0244, 0245, 0251, 0261, 0263,
        0265, 0271, 0306, 0311, 0315, 0331, 0343, 0346, 0351, 0364, 0365, 0371, 0411, 0412, 0413, 0423, 0431, 0432, 0445,
        0464, 0465, 0466, 0503, 0506, 0516, 0532, 0546, 0565, 0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664, 0703,
        0712, 0723, 0731, 0732, 0734, 0743, 0754 };
    // codeword, bit 0 = bit 1 of figure 1 (sent first): 9 bits code, 100, 11 check bits
    // of the (23,12) Golay code
    inline uint32_t dcsWord(int code) {
        const uint32_t data = (uint32_t)(code & 0x1FF) | 0x800u;
        // systematic with the data in the low 12 bits: remainder of the reversed word
        uint32_t r = 0;
        for (int i = 0; i < 12; i++) { if (data & (1u << i)) { r |= 1u << (22 - i); } }
        uint32_t rem = r;
        for (int i = 22; i >= 11; i--) { if (rem & (1u << i)) { rem ^= 0xAE3u << (i - 11); } }
        uint32_t w = data;
        for (int i = 0; i < 11; i++) { if (rem & (1u << (10 - i))) { w |= 1u << (12 + i); } }
        return w;
    }

    // ---- filters ----
    inline double besselI0(double x) {
        double s = 1.0, t = 1.0;
        for (int k = 1; k < 60; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; }
        return s;
    }
    // windowed sinc (Kaiser), unit gain at 0 Hz, odd length; fc: -6 dB
    inline std::vector<float> lowpass(int n, double fc, double fs, double beta) {
        std::vector<double> d(n);
        const int h = n / 2;
        double sum = 0.0;
        for (int k = 0; k < n; k++) {
            const int x = k - h;
            const double s = x == 0 ? 2.0 * fc / fs : std::sin(2.0 * PI * fc / fs * x) / (PI * x);
            const double r = (double)x / h;
            d[k] = s * besselI0(beta * std::sqrt((std::max)(0.0, 1.0 - r * r))) / besselI0(beta);
            sum += d[k];
        }
        std::vector<float> o(n);
        for (int k = 0; k < n; k++) { o[k] = (float)(d[k] / sum); }
        return o;
    }
    // in place, n a power of 2
    inline void fft(std::vector<std::complex<double>>& a) {
        const size_t n = a.size();
        for (size_t i = 1, j = 0; i < n; i++) {
            size_t b = n >> 1;
            for (; j & b; b >>= 1) { j ^= b; }
            j ^= b;
            if (i < j) { std::swap(a[i], a[j]); }
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            const std::complex<double> wl = std::polar(1.0, -2.0 * PI / (double)len);
            std::vector<std::complex<double>> w(len / 2);
            w[0] = 1.0;
            for (size_t k = 1; k < len / 2; k++) { w[k] = k % 64 == 0 ? std::polar(1.0, -2.0 * PI * (double)k / (double)len) : w[k - 1] * wl; }
            for (size_t i = 0; i < n; i += len) {
                for (size_t k = 0; k < len / 2; k++) {
                    const std::complex<double> u = a[i + k], v = a[i + k + len / 2] * w[k];
                    a[i + k] = u + v;
                    a[i + k + len / 2] = u - v;
                }
            }
        }
    }

    // ---- results ----
    struct TracePoint { float t = 0.0f, fMin = 0.0f, fMax = 0.0f, mean = 0.0f, car = 0.0f; };   // Hz against the VFO; car: carrier at that time

    struct Spectrum {                       // of the discriminator output, peak deviation per line
        static constexpr int N = 16384;
        static constexpr double DF = FS / N;
        static constexpr int BINS = 2049;   // 0 .. 6 kHz
        std::vector<float> hz;              // Hz peak
        uint64_t serial = 0;
    };

    struct Tone {                           // sinusoidal modulation 300 .. 3400 Hz
        bool valid = false;
        double freq = 0.0, dev = 0.0;       // Hz, Hz peak
        double thdPct = 0.0;                // harmonics 2 .. 5 up to 6 kHz
        double sinadDb = 0.0;               // 300 .. 3400 Hz, not weighted
        double seconds = 0.0;
    };

    struct Transmission {
        uint64_t id = 0;
        bool active = false;
        double startT = 0.0, endT = 0.0;    // s of the sample count
        int raster = R12_5;
        int blocks = 0;                     // blocks measured
        double levelDbfs = -200.0;
        double cnrDb = 0.0;                 // in the channel filter
        double noisePeakHz = 0.0;           // peak the noise adds to the deviation (4 sigma)
        // carrier in the absence of modulation (EN 300 086 7.1.2)
        bool carrierValid = false;
        double carrierHz = 0.0;
        double carrierSec = 0.0;
        double meanHz = 0.0;                // mean frequency with modulation (indicative)
        double carrierRef() const { return carrierValid ? carrierHz : meanHz; }
        // peak deviation, signalling included, against the carrier at that time (mean over
        // 1 s): a carrier drifting after switching on is no modulation. Only blocks with
        // enough C/N.
        bool peakValid = false;
        double devUp = 0.0, devDown = 0.0;  // Hz against the mean frequency
        double dcsOffHz = 0.0;              // DCS: middle of the two levels minus mean of the code word
        double devPos() const { return devUp - dcsOffHz; }
        double devNeg() const { return devDown + dcsOffHz; }
        double devPeak() const { return (std::max)(devPos(), devNeg()); }
        // CTCSS
        bool ctcssValid = false;
        double ctcssHz = 0.0, ctcssDev = 0.0;
        // DCS
        bool dcsValid = false;
        int dcsCode = 0;
        double dcsRate = 0.0, dcsDev = 0.0;
        // test tone and tone burst
        Tone tone;                          // last one, not 1750 Hz
        Tone burst;                         // 1750 Hz
        // residual modulation without speech (quietest 0.32 s): 300 .. 3400 Hz and below
        // 300 Hz (only without CTCSS / DCS), rms
        bool residValid = false;
        double residHz = 0.0, residLimHz = 0.0;   // measured, part of the receiver noise
        bool humValid = false;
        double humHz = 0.0;
        // adjacent (index 1, 2) and alternate (0, 3) channel power
        // [0]: all blocks, [1]: test tone 1250 Hz, [2]: without modulation
        struct Acp {
            int n = 0;
            double sum[4] = { 0, 0, 0, 0 }, ref = 0.0;
            double dbc(int c) const { return n > 0 && ref > 0.0 && sum[c] > 0.0 ? 10.0 * std::log10(sum[c] / ref) : -200.0; }
            double adj() const { return (std::max)(dbc(1), dbc(2)); }
            double alt() const { return (std::max)(dbc(0), dbc(3)); }
        } acp[3];
        bool floorValid = false;            // receiver noise between transmissions
        double floorDbc[4] = { 0, 0, 0, 0 };
        double floorAdj() const { return (std::max)(floorDbc[1], floorDbc[2]); }
        double floorAlt() const { return (std::max)(floorDbc[0], floorDbc[3]); }
        std::vector<TracePoint> trace;      // one point per block, the last 60 s
    };

    // peak deviation is read reliably with at least this C/N, and judged as kept when
    // the noise adds less than 5 % of the limit
    constexpr double PEAK_CNR_DB = 20.0;
    constexpr double PEAK_NOISE_PCT = 5.0;

    class Receiver {
    public:
        enum Event { EV_START = 0, EV_UPDATE = 1, EV_END = 2 };

        Receiver() { setRaster(R12_5); }
        void setCallback(std::function<void(const Transmission&, int)> f) { onEvent = std::move(f); }
        // discriminator output of the blocks with a carrier: 48 kS/s, Hz against the carrier
        void setAudio(std::function<void(const float*, int)> f) { onAudio = std::move(f); }

        void setRaster(int r) {
            raster = r == R25 ? R25 : R12_5;
            // flat for Carson bandwidth + frequency error and over-deviation, closed
            // before the adjacent channel
            chan = raster == R25 ? lowpass(151, 14500.0, FS_IN, 7.0) : lowpass(211, 9500.0, FS_IN, 7.0);
            double e = 0.0;
            for (float h : chan) { e += (double)h * h; }
            noiseBw = e * FS_IN;
            // power measuring receiver, annex B: -6 dB at 4.25 / 8 kHz (D2)
            acpProto = lowpass(289, raster == R25 ? 8000.0 : 4250.0, FS_IN, 9.0);
            const double sp = raster == R25 ? 25000.0 : 12500.0;
            const double off[4] = { -2.0 * sp, -sp, sp, 2.0 * sp };
            for (int c = 0; c < 4; c++) {
                acpTaps[c].resize(acpProto.size());
                for (size_t k = 0; k < acpProto.size(); k++) {
                    const double w = 2.0 * PI * off[c] / FS_IN * (double)k;
                    acpTaps[c][k] = cf((float)(acpProto[k] * std::cos(w)), (float)(acpProto[k] * std::sin(w)));
                }
            }
            if (aft.empty()) {
                // 6 kHz (stopband from 8 kHz), then 1 / sinc of the discriminator (it
                // averages the frequency over one sample): -1/24, 1 + 1/12, -1/24
                std::vector<float> l = lowpass(129, 7000.0, FS, 7.0);
                aft.assign(l.size() + 2, 0.0f);
                const float a = 1.0f / 24.0f;
                for (size_t k = 0; k < l.size(); k++) { aft[k] -= a * l[k]; aft[k + 1] += (1.0f + 2.0f * a) * l[k]; aft[k + 2] -= a * l[k]; }
                double g = 0.0;
                for (float v : aft) { g += (double)v * v; }
                subTaps = lowpass(1601, 300.0, FS, 5.0);
            }
            reset();
        }
        int getRaster() const { return raster; }

        // stream interrupted or retuned
        void reset() {
            if (tx.active) { finish(); }
            in.clear();
            dem.assign(aft.size() - 1, 0.0f);
            zPrev = cf(0, 0);
            pend.clear();
            hist.clear();
            open = false;
            openN = closeN = 0;
            floorN = 0;
            flPend.clear();
            closed = 10;
            skip = 4;
        }
        // forget the values of the current transmission and measure again from now on
        void restart() { if (tx.active) { const uint64_t id = tx.id; const double t0 = tx.startT; begin(); tx.id = id; tx.startT = t0; } }

        void process(const cf* x, int count) {
            in.insert(in.end(), x, x + count);
            // longest filter in front of the block
            const size_t H = (std::max)(chan.size(), acpProto.size()) - 1;
            size_t pos = 0;
            while (in.size() - pos >= H + BLK_IN) {
                block(&in[pos], H);
                pos += BLK_IN;
            }
            if (pos > 0) { in.erase(in.begin(), in.begin() + (ptrdiff_t)pos); }
        }
        const Transmission& current() const { return tx; }
        const Spectrum& spectrum() const { return spec; }
        bool isOpen() const { return open; }
        double lastCnrDb() const { return cnrNow; }
        double noiseBandwidth() const { return noiseBw; }

    private:
        struct Block {
            std::vector<float> af;     // Hz against the VFO, 0 .. 6 kHz
            double pow = 0.0, cnr = 0.0;
            double acp[4] = { 0, 0, 0, 0 };
        };
        struct Sub { bool ctcss = false; double f = 0.0; };

        static double db(double p) { return p > 0.0 ? 10.0 * std::log10(p) : -200.0; }

        void block(const cf* x, size_t H) {
            Block b;
            b.af.resize(BLK);
            // channel filter, decimation by 3
            const size_t L = chan.size(), off = H + 1 - L;
            double s1 = 0.0, s2 = 0.0;
            std::vector<cf> z(BLK);
            for (int i = 0; i < BLK; i++) {
                const cf* p = x + off + 3 * i;
                float re = 0.0f, im = 0.0f;
                for (size_t k = 0; k < L; k++) { re += p[k].real() * chan[k]; im += p[k].imag() * chan[k]; }
                z[i] = cf(re, im);
                const double a2 = std::norm(z[i]);
                s1 += std::sqrt(a2);
                s2 += a2;
            }
            s1 /= BLK;
            s2 /= BLK;
            b.pow = s2;
            // envelope: mean A, in-phase noise N/2 -> C/N = A^2 / (2 var)
            const double var = (std::max)(s2 - s1 * s1, 1e-9 * s2);
            b.cnr = s2 > 1e-20 ? s1 * s1 / (2.0 * var) : 0.0;
            // discriminator
            const size_t T = aft.size();
            const size_t base = dem.size();
            dem.resize(base + BLK);
            for (int i = 0; i < BLK; i++) {
                const cf d = z[i] * std::conj(zPrev);
                dem[base + i] = (float)(std::atan2(d.imag(), d.real()) * FS / (2.0 * PI));
                zPrev = z[i];
            }
            for (int i = 0; i < BLK; i++) {
                const float* p = &dem[(size_t)i];
                float acc = 0.0f;
                for (size_t k = 0; k < T; k++) { acc += p[k] * aft[k]; }
                b.af[i] = acc;
            }
            dem.erase(dem.begin(), dem.begin() + BLK);
            // power in the adjacent and alternate channels, every 16th sample
            const size_t LA = acpProto.size(), offA = H + 1 - LA;
            int n = 0;
            for (int i = 0; i < BLK_IN; i += 16, n++) {
                const cf* p = x + offA + i;
                for (int c = 0; c < 4; c++) {
                    float re = 0.0f, im = 0.0f;
                    const cf* h = acpTaps[c].data();
                    // taps in time order; the sign of the offset follows from reading backwards
                    for (size_t k = 0; k < LA; k++) {
                        const cf& s = p[LA - 1 - k];
                        re += s.real() * h[k].real() - s.imag() * h[k].imag();
                        im += s.real() * h[k].imag() + s.imag() * h[k].real();
                    }
                    b.acp[c] += (double)re * re + (double)im * im;
                }
            }
            for (double& a : b.acp) { a /= n; }
            nBlk++;
            if (skip > 0) { skip--; return; }   // filters not filled yet
            gate(b);
        }

        // squelch: carrier with C/N 10 dB for 2 blocks, closes below 6 dB for 3 blocks
        void gate(Block& b) {
            cnrNow = db(b.cnr);
            if (!open) {
                openN = b.cnr > 10.0 ? openN + 1 : 0;
                if (closed < 10) { closed++; }
                else if (openN == 0) { noiseFloor(b); }
                if (openN >= 2) {
                    open = true;
                    closeN = 0;
                    pend.clear();
                    hist.clear();
                    flPend.clear();
                    opened = 0;
                    begin();
                    event(EV_START);
                }
                return;
            }
            closeN = b.cnr < 4.0 ? closeN + 1 : 0;
            if (closeN == 0 && onAudio) {
                std::vector<float> a(b.af);
                const float c = (float)(tx.blocks > 0 ? tx.carrierRef() : 0.0);
                for (float& v : a) { v -= c; }
                onAudio(a.data(), BLK);
            }
            if (closeN >= 3) {
                finish();
                open = false;
                openN = 0;
                closed = 0;   // 0.2 s after switching off count neither as noise
                return;
            }
            opened++;
            if (opened <= GUARD) { return; }
            pend.push_back(std::move(b));
            if ((int)pend.size() > GUARD) {
                commit(pend.front());
                pend.pop_front();
            }
        }
        void noiseFloor(const Block& b) {
            // the last 25 blocks without a carrier (0.5 s), taken over 3 blocks later: the
            // block in which a transmitter is switched on is no noise
            Floor f;
            f.ch = b.pow;
            for (int c = 0; c < 4; c++) { f.acp[c] = b.acp[c]; }
            flPend.push_back(f);
            if (flPend.size() > 3) {
                floors[floorN % 25] = flPend.front();
                flPend.pop_front();
                floorN++;
            }
        }
        void begin() {
            tx = Transmission();
            tx.id = ++ids;
            tx.active = true;
            tx.raster = raster;
            tx.startT = tx.endT = now();
            powSum = noiseSum = fSum = carrSum = 0.0;
            carrN = 0;
            residMin = humMin = 1e9;
            devUp0 = devDown0 = -1e9;
            peakOk.clear();
            cand = Sub();
            toneRun = Tone();
            toneN = 0;
            // mean noise of the blocks before, in the adjacent channels
            floorOk = floorN >= 5;
            for (double& a : flAcp) { a = 0.0; }
            if (floorOk) {
                const int cnt = (std::min)(floorN, 25);
                for (int i = 0; i < cnt; i++) { for (int c = 0; c < 4; c++) { flAcp[c] += floors[i].acp[c] / cnt; } }
            }
        }
        void finish() {
            tx.active = false;
            tx.endT = now();
            event(EV_END);
            pend.clear();
            hist.clear();
        }
        void event(int kind) { if (onEvent) { onEvent(tx, kind); } }
        double now() const { return (double)nBlk * BLK_S; }

        // a block well inside the transmission
        void commit(Block& b) {
            tx.blocks++;
            const int n = tx.blocks;
            tx.endT = now();
            powSum += b.pow;
            noiseSum += b.pow / (b.cnr + 1.0);
            tx.levelDbfs = db(powSum / n);
            tx.cnrDb = db(powSum / noiseSum - 1.0);
            double mn = 1e9, mx = -1e9, sum = 0.0;
            for (float v : b.af) { mn = (std::min)(mn, (double)v); mx = (std::max)(mx, (double)v); sum += v; }
            fSum += sum / BLK;
            if (!tx.dcsValid) { tx.meanHz = fSum / n; }
            // frequency noise of the discriminator up to W: sigma^2 = W^3 / 3 * N0 / C
            const double n0c = 1.0 / (std::max)(std::pow(10.0, tx.cnrDb / 10.0), 1e-3) / noiseBw;
            tx.noisePeakHz = 4.0 * std::sqrt(AF_NW * AF_NW * AF_NW / 3.0 * n0c);
            const double ref = powSum / n;
            tx.floorValid = floorOk;
            for (int c = 0; c < 4; c++) { tx.floorDbc[c] = db(flAcp[c]) - db(ref); }
            TracePoint tp;
            tp.t = (float)(tx.endT - tx.startT);
            tp.fMin = (float)mn;
            tp.fMax = (float)mx;
            tp.mean = (float)(sum / BLK);
            tx.trace.push_back(tp);
            peakOk.push_back(db(b.cnr) >= PEAK_CNR_DB);
            if (peakOk.size() > CAR_N) { peakOk.pop_front(); }
            peakDeviation();
            if (tx.trace.size() > 3000) { tx.trace.erase(tx.trace.begin(), tx.trace.begin() + 500); }
            hist.push_back(std::move(b));
            while (hist.size() > 100) { hist.pop_front(); }
            // 0.32 s every 0.16 s: spectrum, tone, residual modulation, carrier
            if (n % 8 == 0 && hist.size() >= 16) { frame(); }
            // 1 s every 0.5 s: CTCSS and DCS
            if (n % 25 == 0 && hist.size() >= 50) { signalling(); }
            if (n % 8 == 0) { event(EV_UPDATE); }
        }
        // carrier at the time of each block: straight line through the block means of the 1 s
        // around it. The blocks of the last 0.5 s are preliminary (tx only, not devUp0).
        void peakDeviation() {
            const int n = (int)peakOk.size();
            TracePoint* q = &tx.trace[tx.trace.size() - (size_t)n];
            const double c = 0.5 * (n - 1);
            double m = 0.0, sl = 0.0, sq = 0.0;
            for (int i = 0; i < n; i++) { m += q[i].mean / n; sl += (i - c) * q[i].mean; sq += (i - c) * (i - c); }
            sl = n >= 15 ? sl / sq : 0.0;
            const bool full = n == (int)CAR_N;
            const int last = full ? n / 2 : -1;            // final up to here
            const int first = tx.blocks > n ? n / 2 : 0;   // the ones before are final already
            tx.devUp = devUp0;
            tx.devDown = devDown0;
            for (int i = first; i < n; i++) {
                q[i].car = (float)(m + sl * (i - c));
                if (!peakOk[(size_t)i]) { continue; }
                tx.peakValid = true;
                const double u = q[i].fMax - q[i].car, d = q[i].car - q[i].fMin;
                tx.devUp = (std::max)(tx.devUp, u);
                tx.devDown = (std::max)(tx.devDown, d);
                if (i <= last) { devUp0 = (std::max)(devUp0, u); devDown0 = (std::max)(devDown0, d); }
            }
        }
        void addAcp(Transmission::Acp& a, size_t from, size_t to) {
            for (size_t i = from; i < to; i++) {
                const Block& h = hist[i];
                for (int c = 0; c < 4; c++) { a.sum[c] += h.acp[c]; }
                a.ref += h.pow;   // constant envelope: the power of the unmodulated carrier
                a.n++;
            }
        }

        // 16 blocks
        void frame() {
            const int M = 16 * BLK;
            const size_t h0 = hist.size() - 16;
            std::vector<std::complex<double>> a(Spectrum::N, 0.0);
            double mean = 0.0;
            for (int i = 0; i < M; i++) { mean += hist[h0 + i / BLK].af[i % BLK]; }
            mean /= M;
            for (int i = 0; i < M; i++) {
                // Blackman-Harris, 4 terms: side lobes below -92 dB (SINAD, distortion)
                const double q = 2.0 * PI * (i + 0.5) / M;
                const double w = 0.35875 - 0.48829 * std::cos(q) + 0.14128 * std::cos(2.0 * q) - 0.01168 * std::cos(3.0 * q);
                a[i] = w * (hist[h0 + i / BLK].af[i % BLK] - mean);
            }
            fft(a);
            // peak deviation of a line: 2 |X| / sum(w); power of a band: sum of the rms
            // squares divided by the noise bandwidth of the window
            const double sw = 0.35875 * M;
            const double enbw = 2.0044 * Spectrum::N / (double)M;   // in bins of the padded FFT
            spec.hz.resize(Spectrum::BINS);
            for (int k = 0; k < Spectrum::BINS; k++) { spec.hz[k] = (float)(2.0 * std::abs(a[k]) / sw); }
            spec.serial++;
            auto band = [&](double f0, double f1) {
                double s = 0.0;
                const int k0 = (int)std::ceil(f0 / Spectrum::DF), k1 = (std::min)((int)std::floor(f1 / Spectrum::DF), Spectrum::BINS - 1);
                for (int k = k0; k <= k1; k++) { s += 0.5 * (double)spec.hz[k] * spec.hz[k]; }
                return s / enbw;
            };
            const double voice = band(300.0, 3400.0);
            const double low = band(25.0, 285.0);
            // ---- one tone ----
            int kp = 0;
            for (int k = (int)(300.0 / Spectrum::DF); k <= (int)(3400.0 / Spectrum::DF); k++) { if (spec.hz[k] > spec.hz[(std::max)(kp, 1)] || kp == 0) { kp = k; } }
            Tone t;
            {
                const double y0 = std::log((double)spec.hz[kp - 1] + 1e-9), y1 = std::log((double)spec.hz[kp] + 1e-9), y2 = std::log((double)spec.hz[kp + 1] + 1e-9);
                const double dn = y0 - 2.0 * y1 + y2;
                const double dl = std::fabs(dn) > 1e-12 ? std::clamp(0.5 * (y0 - y2) / dn, -0.5, 0.5) : 0.0;
                t.freq = (kp + dl) * Spectrum::DF;
                // main lobe of the window: +-4 / 0.32 s
                const double lobe = 4.2 / (M / FS);
                const double pt = band(t.freq - lobe, t.freq + lobe);
                t.dev = std::sqrt(2.0 * pt);
                double ph = 0.0;
                for (int m = 2; m <= 5; m++) { if (m * t.freq + lobe < AF_W) { ph += band(m * t.freq - lobe, m * t.freq + lobe); } }
                t.thdPct = pt > 0.0 ? 100.0 * std::sqrt(ph / pt) : 0.0;
                const double rest = (std::max)(voice - pt, 1e-6);
                t.sinadDb = db(voice / rest);
                t.valid = t.dev > 0.04 * mpfdHz(raster) && t.sinadDb > 10.0;
            }
            // the same tone in 2 frames one after the other
            if (t.valid && toneRun.valid && std::fabs(t.freq - toneRun.freq) < 4.0) {
                toneN++;
                t.seconds = (toneN + 2) * 8 * BLK_S;
                // the frame before the last one: the last can hold the end of the tone
                Tone v = toneN >= 2 ? toneRun : t;
                v.seconds = t.seconds;
                if (std::fabs(t.freq - 1750.0) < 30.0) { tx.burst = v; }
                else { tx.tone = v; }
                if (std::fabs(t.freq - ACP_TONE_HZ) < 20.0) { addAcp(tx.acp[1], hist.size() - 12, hist.size() - 4); }
            }
            else { toneN = 0; }
            toneRun = t;
            addAcp(tx.acp[0], hist.size() - (tx.acp[0].n == 0 ? 16 : 8), hist.size());
            // ---- without speech ----
            const double rv = std::sqrt(voice), rl = std::sqrt(low);
            const double n0c = 1.0 / (std::max)(std::pow(10.0, tx.cnrDb / 10.0), 1e-3) / noiseBw;
            if (rv < 0.05 * mpfdHz(raster) && rv < residMin) {
                residMin = rv;
                tx.residValid = true;
                tx.residHz = rv;
                tx.residLimHz = std::sqrt((3400.0 * 3400.0 * 3400.0 - 300.0 * 300.0 * 300.0) / 3.0 * n0c);
            }
            const bool sub = tx.ctcssValid || tx.dcsValid || cand.ctcss;
            const bool q = rv < 0.02 * mpfdHz(raster) && rl < 0.012 * mpfdHz(raster) && !sub;
            if (q) {
                // the middle of the window: its ends are weighted too low to notice modulation there
                const size_t from = hist.size() - 12, to = hist.size() - 4;
                addAcp(tx.acp[2], from, to);
                for (size_t i = from; i < to; i++) {
                    double s = 0.0;
                    for (float v : hist[i].af) { s += v; }
                    carrSum += s / BLK;
                    carrN++;
                }
                tx.carrierValid = true;
                tx.carrierHz = carrSum / carrN;
                tx.carrierSec = carrN * BLK_S;
                if (rl < humMin) { humMin = rl; tx.humValid = true; tx.humHz = rl; }
            }
        }

        // the last 50 blocks (1 s), below 300 Hz (flat up to 255 Hz) at 2 kS/s
        void signalling() {
            const int M = 50 * BLK, D = 24;
            const double fs = FS / D;
            const size_t h0 = hist.size() - 50;
            std::vector<float> x((size_t)M);
            for (int i = 0; i < M; i++) { x[i] = hist[h0 + i / BLK].af[i % BLK]; }
            const int T = (int)subTaps.size();
            std::vector<double> y;
            y.reserve((size_t)((M - T) / D + 1));
            for (int i = 0; i + T <= M; i += D) {
                float acc = 0.0f;
                for (int k = 0; k < T; k++) { acc += x[i + k] * subTaps[k]; }
                y.push_back(acc);
            }
            if (dcs(y, fs)) { cand = Sub(); tx.ctcssValid = false; return; }
            ctcss(y, fs);
        }
        void ctcss(const std::vector<double>& y0, double fs) {
            const int n = (int)y0.size();
            double mean = 0.0;
            for (double v : y0) { mean += v / n; }
            std::vector<double> y(n);
            double e = 0.0, sw = 0.0;
            for (int i = 0; i < n; i++) {
                const double w = 0.5 - 0.5 * std::cos(2.0 * PI * (i + 0.5) / n);
                y[i] = w * (y0[i] - mean);
                e += y[i] * y[i];
                sw += w;
            }
            auto amp = [&](double f) {
                const std::complex<double> st = std::polar(1.0, -2.0 * PI * f / fs);
                std::complex<double> p = 1.0, a = 0.0;
                for (double v : y) { a += v * p; p *= st; }
                return 2.0 * std::abs(a) / sw;
            };
            double bf = 0.0, ba = 0.0;
            for (double f = 60.0; f <= 260.0; f += 0.5) { const double a = amp(f); if (a > ba) { ba = a; bf = f; } }
            double st = 0.25;
            while (st > 0.001) {
                const double l = amp(bf - st), r = amp(bf + st);
                if (l > ba && l >= r) { ba = l; bf -= st; }
                else if (r > ba) { ba = r; bf += st; }
                else { st *= 0.5; }
            }
            // energy of a windowed sine: A^2 / 2 * sum(w^2) = A^2 / 2 * 3/8 n
            const double share = e > 0.0 ? 0.5 * ba * ba * 0.375 * n / e : 0.0;
            const bool hit = ba > 100.0 && share > 0.7;
            if (hit && cand.ctcss && std::fabs(bf - cand.f) < 0.4) {
                tx.ctcssValid = true;
                tx.ctcssHz = bf;
                tx.ctcssDev = ba;
                tx.dcsValid = false;
                tx.dcsOffHz = 0.0;
            }
            cand.ctcss = hit;
            cand.f = bf;
        }
        bool dcs(const std::vector<double>& y, double fs) {
            const int n = (int)y.size();
            std::vector<double> cum((size_t)n + 1, 0.0);
            for (int i = 0; i < n; i++) { cum[i + 1] = cum[i] + y[i]; }
            // integral up to the (fractional) sample position t
            auto integ = [&](double t) {
                t = std::clamp(t, 0.0, (double)n);
                const int i = (std::min)((int)t, n - 1);
                return cum[i] + (t - i) * y[i];
            };
            // bits folded over the period of 23; the best rate and phase have the largest
            // energy of the folded bit centres
            struct Fold { double v[23]; double q; };
            auto fold = [&](double rate, double ph) {
                Fold f;
                int c[23] = { 0 };
                for (double& v : f.v) { v = 0.0; }
                const double T = fs / rate;
                int k = 0;
                for (double t = ph; t + T <= n; t += T, k++) {
                    f.v[k % 23] += (integ(t + 0.75 * T) - integ(t + 0.25 * T)) / (0.5 * T);
                    c[k % 23]++;
                }
                double m = 0.0;
                for (int i = 0; i < 23; i++) { f.v[i] /= (std::max)(c[i], 1); m += f.v[i] / 23.0; }
                f.q = 0.0;
                for (double v : f.v) { f.q += (v - m) * (v - m) / 23.0; }
                return f;
            };
            double br = DCS_RATE, bp = 0.0, bq = -1.0;
            for (int i = -12; i <= 12; i++) {
                const double r = DCS_RATE * (1.0 + 0.0025 * i), T = fs / r;
                for (int p = 0; p < 12; p++) { const Fold f = fold(r, T * p / 12.0); if (f.q > bq) { bq = f.q; br = r; bp = T * p / 12.0; } }
            }
            if (bq < 100.0 * 100.0) { return false; }
            // the folded levels must be two valued
            Fold f = fold(br, bp);
            double hi = -1e9, lo = 1e9;
            for (double v : f.v) { hi = (std::max)(hi, v); lo = (std::min)(lo, v); }
            const double mid = 0.5 * (hi + lo);
            uint32_t w = 0;
            double sh = 0.0, sl = 0.0, ss = 0.0;
            int nh = 0, nl = 0;
            for (int i = 0; i < 23; i++) { if (f.v[i] > mid) { w |= 1u << i; sh += f.v[i]; nh++; } else { sl += f.v[i]; nl++; } }
            if (nh == 0 || nl == 0) { return false; }
            sh /= nh;
            sl /= nl;
            for (int i = 0; i < 23; i++) { const double d = f.v[i] - (f.v[i] > mid ? sh : sl); ss += d * d / 23.0; }
            if (std::sqrt(ss) > 0.35 * 0.5 * (sh - sl)) { return false; }
            int code = -1;
            for (int c : DCS_CODES) {
                const uint32_t cw = dcsWord(c);
                for (int s = 0; s < 23 && code < 0; s++) {
                    if ((((w >> s) | (w << (23 - s))) & 0x7FFFFFu) == cw) { code = c; }
                }
                if (code >= 0) { break; }
            }
            if (code < 0) { return false; }
            // rate: position of the bit edges against the code, least squares over the
            // window (the phase that fits best in the first and in the second half)
            {
                double r = br, p = bp, st = 0.0012;
                const double T0 = fs / br;
                double dp = T0 / 24.0;
                auto corr = [&](double rate, double ph) {
                    const double T = fs / rate;
                    double s = 0.0;
                    int k = 0;
                    for (double t = ph; t + T <= n; t += T, k++) { s += ((w >> (k % 23)) & 1u ? 1.0 : -1.0) * (integ(t + T) - integ(t) - mid * T); }
                    return s;
                };
                double q = corr(r, p);
                while (st > 1e-5) {
                    bool ch = false;
                    for (int i = -1; i <= 1; i++) {
                        for (int j = -1; j <= 1; j++) {
                            if (i == 0 && j == 0) { continue; }
                            // rate changed about the middle of the window: phase follows
                            const double r2 = r * (1.0 + i * st);
                            const double bits = (0.5 * n - p) * r / fs;
                            const double p2 = 0.5 * n - bits * fs / r2 + j * dp;
                            if (p2 < -0.5 * T0 || p2 > 1.5 * T0) { continue; }
                            const double q2 = corr(r2, p2);
                            if (q2 > q) { q = q2; r = r2; p = p2; ch = true; }
                        }
                    }
                    if (!ch) { st *= 0.5; dp *= 0.5; }
                }
                br = r;
            }
            if (dcsCand == code) {
                tx.dcsValid = true;
                tx.dcsCode = code;
                tx.dcsRate = br;
                tx.dcsDev = 0.5 * (sh - sl);
                tx.meanHz = 0.5 * (sh + sl);   // carrier: middle of the two levels
                double fm = 0.0;
                for (double v : f.v) { fm += v / 23.0; }
                tx.dcsOffHz = tx.meanHz - fm;
            }
            dcsCand = code;
            return true;
        }

        struct Floor { double ch = 0.0, acp[4] = { 0, 0, 0, 0 }; };
        std::function<void(const Transmission&, int)> onEvent;
        std::function<void(const float*, int)> onAudio;
        int raster = R12_5;
        std::vector<float> chan, acpProto, aft, subTaps;
        std::vector<cf> acpTaps[4];
        double noiseBw = 1.0;
        std::vector<cf> in;
        std::vector<float> dem;
        cf zPrev{ 0, 0 };
        uint64_t nBlk = 0, ids = 0;
        int skip = 4;
        bool open = false;
        int openN = 0, closeN = 0, opened = 0, closed = 10;
        double cnrNow = -200.0;
        std::deque<Block> pend, hist;
        Transmission tx;
        Spectrum spec;
        double powSum = 0.0, noiseSum = 0.0, fSum = 0.0, carrSum = 0.0;
        int carrN = 0;
        double residMin = 1e9, humMin = 1e9;
        static constexpr size_t CAR_N = 51;     // blocks of the carrier line
        std::deque<bool> peakOk;                // the last CAR_N blocks: C/N enough for the peak deviation
        double devUp0 = -1e9, devDown0 = -1e9;  // final part of devUp, devDown
        Sub cand;
        int dcsCand = -1;
        Tone toneRun;
        int toneN = 0;
        Floor floors[25];
        std::deque<Floor> flPend;
        int floorN = 0;
        bool floorOk = false;
        double flAcp[4] = { 0, 0, 0, 0 };
    };

    // speech for the loudspeaker: de-emphasis 6 dB/octave from 300 Hz, CTCSS / DCS
    // removed (high pass 300 Hz), 8 kHz 16 bit
    class Speech {
    public:
        Speech() : lp(lowpass(97, 3400.0, FS, 6.0)), hist(lp.size() - 1, 0.0f) { hp(300.0); }
        void reset() { std::fill(hist.begin(), hist.end(), 0.0f); de = 0.0; for (auto& s : st) { s[0] = s[1] = 0.0; } ph = 0; }
        void process(const float* x, int n, double mpfd, std::vector<int16_t>& out) {
            // 60 % of the permissible deviation at 1 kHz: about -12 dBFS
            const double g = 8200.0 * 1000.0 / 300.0 / (0.6 * mpfd);
            const double a = 1.0 - std::exp(-2.0 * PI * 300.0 / FS);
            for (int i = 0; i < n; i++) {
                de += a * (x[i] - de);
                double v = de * g;
                for (int s = 0; s < 3; s++) {
                    const double y = b0[s] * v + st[s][0];
                    st[s][0] = b1[s] * v - a1[s] * y + st[s][1];
                    st[s][1] = b2[s] * v - a2[s] * y;
                    v = y;
                }
                hist.push_back((float)v);
            }
            const size_t L = lp.size();
            size_t p = (size_t)ph;
            for (; p + L <= hist.size(); p += 6) {
                float acc = 0.0f;
                for (size_t k = 0; k < L; k++) { acc += hist[p + k] * lp[k]; }
                out.push_back((int16_t)std::clamp(acc, -32000.0f, 32000.0f));
            }
            const size_t keep = L - 1, drop = hist.size() - keep;
            ph = (int)(p - drop);
            hist.erase(hist.begin(), hist.begin() + (ptrdiff_t)drop);
        }

    private:
        // Butterworth high pass, 6th order
        void hp(double fc) {
            const double w = 2.0 * PI * fc / FS, c = std::cos(w), s = std::sin(w);
            for (int k = 0; k < 3; k++) {
                const double q = 1.0 / (2.0 * std::cos(PI * (2 * k + 1) / 12.0));
                const double al = s / (2.0 * q), n = 1.0 + al;
                b0[k] = (1.0 + c) / 2.0 / n;
                b1[k] = -(1.0 + c) / n;
                b2[k] = b0[k];
                a1[k] = -2.0 * c / n;
                a2[k] = (1.0 - al) / n;
            }
        }
        std::vector<float> lp, hist;
        double de = 0.0, b0[3], b1[3], b2[3], a1[3], a2[3], st[3][2] = {};
        int ph = 0;
    };
}
