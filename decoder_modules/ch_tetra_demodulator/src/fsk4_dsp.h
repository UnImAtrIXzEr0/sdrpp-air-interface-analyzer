#pragma once
// Common part of the 4FSK receivers (M17, DMR; 4800 symbols/s and other rates with a
// whole number of samples per symbol): channel filters, frequency discriminator and
// receive root raised cosine filter. Input 144 kS/s complex (analysis tap), processed
// at 48 kS/s. The standard gives roll-off, filter widths and the span of the RRC. No
// SDR++ dependencies, unit-testable.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

namespace fsk4 {
    // windowed sinc (Kaiser), unit gain at 0 Hz, odd length; fcNorm: -6 dB / sample rate
    inline std::vector<float> lowpass(int N, double fcNorm, double beta) {
        auto i0 = [](double x) {
            double s = 1.0, t = 1.0;
            for (int k = 1; k < 50; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; }
            return s;
        };
        std::vector<float> h(N);
        double sum = 0.0;
        int m = (N - 1) / 2;
        std::vector<double> d(N);
        for (int k = 0; k < N; k++) {
            int x = k - m;
            double sinc = x == 0 ? 2.0 * fcNorm : std::sin(2.0 * M_PI * fcNorm * x) / (M_PI * x);
            double r = (double)x / m;
            d[k] = sinc * i0(beta * std::sqrt((std::max)(0.0, 1.0 - r * r))) / i0(beta);
            sum += d[k];
        }
        for (int k = 0; k < N; k++) { h[k] = (float)(d[k] / sum); }
        return h;
    }
    // root raised cosine, normalised to unit gain at 0 Hz (a constant frequency passes unchanged)
    inline std::vector<float> rrc(int N, double a, int sps) {
        std::vector<double> d(N);
        int m = (N - 1) / 2;
        double sum = 0.0;
        for (int k = 0; k < N; k++) {
            double t = (double)(k - m) / sps;
            double v;
            if (std::fabs(t) < 1e-9) { v = 1.0 - a + 4.0 * a / M_PI; }
            else if (std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9) {
                v = a / std::sqrt(2.0) * ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a)));
            }
            else {
                v = (std::sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * std::cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)));
            }
            d[k] = v;
            sum += v;
        }
        std::vector<float> h(N);
        for (int k = 0; k < N; k++) { h[k] = (float)(d[k] / sum); }
        return h;
    }
    // linear phase filter with the magnitude H(f), 0 from fMax on: inverse Fourier integral
    // at the rate fs, Kaiser window; unit gain at 0 Hz
    inline std::vector<float> fromResponse(int N, double (*H)(double), double fMax, double fs, double beta) {
        auto i0 = [](double x) {
            double s = 1.0, t = 1.0;
            for (int k = 1; k < 50; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; }
            return s;
        };
        const int m = (N - 1) / 2, G = 2000;
        std::vector<double> d(N);
        double sum = 0.0;
        for (int k = 0; k < N; k++) {
            double s = 0.0;
            for (int g = 0; g < G; g++) { const double f = (g + 0.5) * fMax / G; s += H(f) * std::cos(2.0 * M_PI * f * (k - m) / fs); }
            const double r = (double)(k - m) / (m + 1);
            d[k] = s * i0(beta * std::sqrt((std::max)(0.0, 1.0 - r * r)));
            sum += d[k];
        }
        std::vector<float> h(N);
        for (int k = 0; k < N; k++) { h[k] = (float)(d[k] / sum); }
        return h;
    }
    // magnitude of the ideal RRC (roll-off a, rate symbols/s), normalised to 0 Hz
    inline double rrcIdeal(double f, double a, double rate = 4800.0) {
        const double T = 1.0 / rate, f1 = (1.0 - a) / (2.0 * T), f2 = (1.0 + a) / (2.0 * T);
        f = std::fabs(f);
        if (f <= f1) { return 1.0; }
        if (f >= f2) { return 0.0; }
        return std::sqrt(0.5 * (1.0 + std::cos(M_PI * T / a * (f - f1))));
    }
    // cubic (4 point) interpolation at t (0..1) between y1 and y2
    inline double cubic(double y0, double y1, double y2, double y3, double t) {
        return y1 + t * (0.5 * (y2 - y0) + t * (y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3 + t * (1.5 * (y1 - y2) + 0.5 * (y3 - y0))));
    }

    // what a standard asks of the receiver
    struct RxParams {
        double alpha = 0.5;        // roll-off of the receive RRC
        int sps = 10;              // samples per symbol at 48 kS/s
        int rrcSyms = 16;          // span of the receive RRC in symbols
        // receive filter by its magnitude (0 from rxFilterMax on) in place of the RRC
        double (*rxFilter)(double hz) = nullptr;
        double rxFilterMax = 0.0;
        double chHz = 10500.0;     // -6 dB of the channel filter before the discriminator
        double wideHz = 15000.0;   // the same of the wideband discriminator (transmitter measurements)
        // bursts (TDMA): the discriminator noise between them must not reach their first and
        // last symbols through the RRC. Samples weaker than the strongest within +-gateLen
        // samples by gateDb are replaced by the frequency last set with setGateHz(). 0: off
        double gateDb = 0.0;
        int gateLen = 0;
    };

    // 144 kS/s -> channel filters, decimation by 3, discriminators, RRC. Results in ring
    // buffers, index = sample number at 48 kS/s:
    //   y   RRC output of the discriminator (Hz), late by rrcDelay() (+ the look ahead of the
    //       gate) against fd, yw, pw
    //   yw  wideband discriminator (Hz), no RRC
    //   pw  power in the channel filter
    class FrontEnd {
    public:
        static constexpr double FS_IN = 144000.0;
        static constexpr double FS = 48000.0;
        static constexpr int BUF = 16384;   // ring buffers (power of 2, 341 ms)
        static constexpr int CH_TAPS = 145;

        explicit FrontEnd(const RxParams& p) {
            // channel filter at 144 kS/s before the decimation by 3
            chTaps = lowpass(CH_TAPS, p.chHz / FS_IN, 7.0);
            wideTaps = lowpass(CH_TAPS, p.wideHz / FS_IN, 7.0);
            rrcTaps = p.rxFilter ? fromResponse(p.rrcSyms * p.sps + 1, p.rxFilter, p.rxFilterMax, FS, 3.0)
                                 : rrc(p.rrcSyms * p.sps + 1, p.alpha, p.sps);
            // the discriminator (phase step over one sample) averages the frequency over a
            // sample: response sinc(f / 48 kHz), -0.41 % at 2.4 kHz. Compensated with
            // [-1/24, 1 + 1/12, -1/24] (1 + w^2/24 against 1 - w^2/24) in the RRC
            const double c = 1.0 / 24.0;
            std::vector<float> t(rrcTaps.size() + 2, 0.0f);
            for (size_t k = 0; k < rrcTaps.size(); k++) {
                t[k] += (float)(-c * rrcTaps[k]);
                t[k + 1] += (float)((1.0 + 2.0 * c) * rrcTaps[k]);
                t[k + 2] += (float)(-c * rrcTaps[k]);
            }
            rrcTaps.swap(t);
            chHist.assign(wideTaps.size() - 1, std::complex<float>(0, 0));
            if (p.gateDb > 0.0 && p.gateLen > 0) { gateLen = p.gateLen; gateLin = (float)std::pow(10.0, -p.gateDb / 10.0); }
            resetFrontEnd();
        }
        int rrcDelay() const { return (int)(rrcTaps.size() - 1) / 2 + gateLen; }
        void setGateHz(double hz) { gateHz = (float)hz; }
        // input sample (144 kS/s) of RRC output sample k: RRC delay, channel filters centred
        // 72 input samples back, decimation output after 3 inputs
        int64_t inputIndexOf(double k) const { return (int64_t)std::llround(3.0 * (k - rrcDelay()) + 2.0 - 72.0); }
        // gain of the receive RRC at f
        double rrcGain(double f) const {
            double re = 0.0, im = 0.0;
            for (size_t t = 0; t < rrcTaps.size(); t++) {
                re += rrcTaps[t] * std::cos(2.0 * M_PI * f * (double)t / FS);
                im += rrcTaps[t] * std::sin(2.0 * M_PI * f * (double)t / FS);
            }
            return std::sqrt(re * re + im * im);
        }
        uint64_t samples() const { return n; }

    protected:
        void resetFrontEnd() {
            std::fill(chHist.begin(), chHist.end(), std::complex<float>(0, 0));
            ph = 0;
            prev = prevW = std::complex<float>(0, 0);
            yw.assign(BUF, 0.0f);
            rrcHist.assign(rrcTaps.size(), 0.0f);
            rrcPos = 0;
            y.assign(BUF, 0.0f);
            pw.assign(BUF, 0.0f);
            n = 0;
            gateFd.assign(2 * gateLen + 1, 0.0f);
            gatePw.assign(2 * gateLen + 1, 0.0f);
            gateMax.clear();
            gateHz = 0.0f;
        }
        // one input sample; true when a new sample at 48 kS/s (number n - 1) is there
        bool feed(std::complex<float> in) {
            chHist.push_back(in);
            if (++ph < 3) { return false; }
            ph = 0;
            // both filters are centred on the same sample
            std::complex<float> acc(0, 0), accW(0, 0);
            const size_t L = chTaps.size(), LW = wideTaps.size();
            const std::complex<float>* p = &chHist[chHist.size() - LW];
            for (size_t t = 0; t < LW; t++) { accW += p[t] * wideTaps[t]; }
            p += (LW - L) / 2;
            for (size_t t = 0; t < L; t++) { acc += p[t] * chTaps[t]; }
            chHist.erase(chHist.begin(), chHist.end() - (long)(LW - 1));

            float fd = std::arg(acc * std::conj(prev)) * (float)(FS / (2.0 * M_PI));
            prev = acc;
            yw[n & (BUF - 1)] = std::arg(accW * std::conj(prevW)) * (float)(FS / (2.0 * M_PI));
            prevW = accW;
            if (gateLen > 0) { fd = gated(fd, std::norm(acc)); }
            rrcHist[rrcPos] = fd;
            rrcPos = (rrcPos + 1) % rrcHist.size();
            float s = 0.0f;
            const size_t R = rrcTaps.size();
            for (size_t t = 0; t < R; t++) { s += rrcHist[(rrcPos + t) % R] * rrcTaps[t]; }
            y[n & (BUF - 1)] = s;
            pw[n & (BUF - 1)] = std::norm(acc);
            n++;
            return true;
        }
        // cubic interpolation of the RRC output at the (fractional) sample x
        float yAt(double x) const {
            int64_t i = (int64_t)std::floor(x);
            return (float)cubic(y[(uint64_t)(i - 1) & (BUF - 1)], y[(uint64_t)i & (BUF - 1)],
                                y[(uint64_t)(i + 1) & (BUF - 1)], y[(uint64_t)(i + 2) & (BUF - 1)], x - (double)i);
        }

        std::vector<float> chTaps, wideTaps, rrcTaps;
        std::vector<float> y, pw, yw;
        uint64_t n = 0;

    private:
        // sample n goes in, sample n - gateLen comes out, gated against the largest power of
        // the samples n - 2 gateLen .. n (deque: indices with falling power)
        float gated(float fd, float power) {
            const uint64_t W = (uint64_t)(2 * gateLen + 1);
            gateFd[n % W] = fd;
            gatePw[n % W] = power;
            while (!gateMax.empty() && gatePw[gateMax.back() % W] <= power) { gateMax.pop_back(); }
            gateMax.push_back(n);
            while (gateMax.front() + W <= n) { gateMax.pop_front(); }
            if (n < (uint64_t)gateLen) { return gateHz; }
            const uint64_t k = (n - (uint64_t)gateLen) % W;
            return gatePw[k] < gateLin * gatePw[gateMax.front() % W] ? gateHz : gateFd[k];
        }
        int gateLen = 0;
        float gateLin = 0.0f, gateHz = 0.0f;
        std::vector<float> gateFd, gatePw;
        std::deque<uint64_t> gateMax;
        std::vector<std::complex<float>> chHist;
        int ph = 0;
        std::complex<float> prev, prevW;
        std::vector<float> rrcHist;
        size_t rrcPos = 0;
    };
}
