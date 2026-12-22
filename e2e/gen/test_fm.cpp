// Unit test of the analogue FM receiver and measurements (fm_meas.h): DCS codewords
// against table 2 of ETSI TS 103 236 V1.1.1, limits of ETSI EN 300 086 V2.1.2, then
// synthetic transmitters at 144 kS/s with carrier offset and noise: unmodulated
// carrier, test tone with CTCSS, DCS with a wrong rate, over-deviation, speech-like
// noise, tone burst 1750 Hz, distortion, adjacent channel power (checked against an
// independent sum over the Bessel lines), short key-up, no signal.
#include <cstdio>
#include <functional>
#include <random>
#include <vector>
#include "fm_meas.h"

static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

using cf = std::complex<float>;
static std::mt19937 rng(7);

struct Channel {
    std::vector<cf> x;
    double noise = 1e-4;   // rms per sample at 144 kS/s
    double ph = 0.0;
    std::normal_distribution<double> g{ 0.0, 1.0 };
    void add(double sec, double amp, const std::function<double(double)>& f) {
        const int n = (int)(sec * fm::FS_IN), OS = 4;
        for (int i = 0; i < n; i++) {
            // phase integrated with 4 steps per sample
            for (int k = 0; k < OS; k++) { ph += 2.0 * fm::PI * f((i + (k + 0.5) / OS) / fm::FS_IN) / (fm::FS_IN * OS); }
            x.push_back(cf((float)(amp * std::cos(ph) + noise * g(rng) / std::sqrt(2.0)), (float)(amp * std::sin(ph) + noise * g(rng) / std::sqrt(2.0))));
        }
    }
    void idle(double sec) { add(sec, 0.0, [](double) { return 0.0; }); }
};

static std::vector<fm::Transmission> run(const Channel& c, int raster, std::vector<int16_t>* pcm = nullptr) {
    static fm::Receiver rx;
    std::vector<fm::Transmission> out;
    fm::Speech sp;
    rx.setCallback(nullptr);
    rx.setAudio(nullptr);
    rx.setRaster(raster);
    rx.setCallback([&](const fm::Transmission& t, int k) { if (k == fm::Receiver::EV_END) { out.push_back(t); } });
    rx.setAudio([&](const float* a, int n) { if (pcm) { sp.process(a, n, fm::mpfdHz(raster), *pcm); } });
    // pieces of changing length, as from the tap
    for (size_t i = 0; i < c.x.size();) { size_t n = (std::min)(c.x.size() - i, (size_t)(1000 + i % 7001)); rx.process(&c.x[i], (int)n); i += n; }
    rx.reset();
    rx.setCallback(nullptr);
    rx.setAudio(nullptr);
    return out;
}
static double tone(double t, double f, double d) { return d * std::sin(2.0 * fm::PI * f * t); }
static double nz(double p) { return 10.0 * std::log10(p); }

int main() {
    // ---- codewords, table 2 (MSB .. LSB) ----
    struct { int c; const char* w; } cw[] = { { 0023, "11101100011100000010011" }, { 0025, "11010110111100000010101" }, { 0047, "00011111101100000100111" },
                                              { 0162, "11010111100100001110010" }, { 0411, "11101110110100100001001" }, { 0627, "00000011111100110010111" },
                                              { 0754, "01000001111100111101100" } };
    for (auto& e : cw) {
        uint32_t v = 0;
        for (const char* p = e.w; *p; p++) { v = v * 2 + (uint32_t)(*p - '0'); }
        CHECK(fm::dcsWord(e.c) == v, "DCS codeword %03o", e.c);
    }
    // no code of the table is a rotation of another one
    {
        int dup = 0;
        for (int a : fm::DCS_CODES) {
            for (int b : fm::DCS_CODES) {
                uint32_t w = fm::dcsWord(b);
                for (int s = 0; s < 23; s++) { if (a != b && (((w >> s) | (w << (23 - s))) & 0x7FFFFF) == fm::dcsWord(a)) { dup++; } }
            }
        }
        CHECK(dup == 0, "DCS codes not confused by rotation (%d), %d codes", dup, (int)(sizeof(fm::DCS_CODES) / sizeof(int)));
    }
    CHECK(fm::freqLimitHz(439e6, 0, true) == 1000 && fm::freqLimitHz(439e6, 0, false) == 1500 && fm::freqLimitHz(145e6, 1, false) == 2000 && fm::freqLimitHz(1297e6, 1, false) == 0, "frequency error limits, table 2");

    // ---- A: unmodulated carrier, then 1250 Hz / 2.4 kHz + CTCSS-free: carrier, tone, ACP ----
    {
        Channel c;
        c.idle(0.7);
        const double fo = 412.0;
        c.add(2.0, 0.3, [&](double) { return fo; });
        c.add(3.0, 0.3, [&](double t) { return fo + tone(t, 1250.0, 2400.0); });
        c.idle(0.5);
        auto r = run(c, fm::R12_5);
        CHECK(r.size() == 1, "A: one transmission (%d)", (int)r.size());
        if (r.size() == 1) {
            const auto& t = r[0];
            CHECK(t.carrierValid && std::fabs(t.carrierHz - fo) < 1.0, "A: carrier %+.2f Hz (%+.0f) over %.2f s", t.carrierHz, fo, t.carrierSec);
            CHECK(t.peakValid && std::fabs(t.devPos() - 2400) < 25 && std::fabs(t.devNeg() - 2400) < 25, "A: peak +%.0f / -%.0f Hz (2400), noise %.0f", t.devPos(), t.devNeg(), t.noisePeakHz);
            CHECK(t.tone.valid && std::fabs(t.tone.freq - 1250) < 0.5 && std::fabs(t.tone.dev - 2400) < 12 && t.tone.thdPct < 0.5, "A: tone %.1f Hz, %.0f Hz deviation, THD %.2f %%, SINAD %.0f dB, %.1f s", t.tone.freq, t.tone.dev, t.tone.thdPct, t.tone.sinadDb, t.tone.seconds);
            CHECK(!t.ctcssValid && !t.dcsValid && !t.burst.valid, "A: no signalling");
            CHECK(t.residValid && t.residHz < 1.6 * t.residLimHz + 1.0, "A: residual modulation %.2f Hz, receiver %.2f Hz", t.residHz, t.residLimHz);
            CHECK(t.levelDbfs > -10.7 && t.levelDbfs < -10.2, "A: level %.2f dBFS", t.levelDbfs);
            CHECK(std::fabs(t.endT - t.startT - 5.0) < 0.12, "A: duration %.2f s", t.endT - t.startT);
            // C/N in the channel filter: 0.09 against 1e-8 * bandwidth / 144 kHz; limited by the envelope of the filter
            CHECK(t.cnrDb > 45, "A: C/N %.1f dB", t.cnrDb);
            CHECK(t.floorValid && t.acp[1].n > 100 && t.acp[2].n > 50 && t.carrierSec > 1.5, "A: ACP blocks tone %d, unmodulated %d, noise %.1f dBc", t.acp[1].n, t.acp[2].n, t.floorAdj());
            CHECK(std::fabs(t.floorAdj() + 81.8) < 1.0, "A: noise -81.8 dBc expected");
            // independent: Bessel lines of beta = 2400 / 1250 behind the same filter shape, carrier 412 Hz high
            fm::Receiver f0;
            auto h = fm::lowpass(289, 4250.0, fm::FS_IN, 9.0);
            double pu = 0.0, pl = 0.0;
            for (int n = -30; n <= 30; n++) {
                double jn = 0.0;
                for (int k = 0; k < 2000; k++) { double a = fm::PI * (k + 0.5) / 2000; jn += std::cos(n * a - 1.92 * std::sin(a)) / 2000; }
                auto H = [&](double f) { double s = 0; for (int k = 0; k < 289; k++) { s += h[k] * std::cos(2 * fm::PI * f / fm::FS_IN * (k - 144)); } return s * s; };
                pu += jn * jn * H(fo + n * 1250.0 - 12500.0);
                pl += jn * jn * H(fo + n * 1250.0 + 12500.0);
            }
            const double nf = 1e-8 * 8500.0 / fm::FS_IN / 0.09;   // noise in the filter
            pu += nf;
            pl += nf;
            CHECK(std::fabs(nz(pu) - t.acp[1].dbc(2)) < 0.7 && std::fabs(nz(pl) - t.acp[1].dbc(1)) < 0.7, "A: ACP -12.5 / +12.5 kHz %.1f / %.1f dBc, Bessel %.1f / %.1f", t.acp[1].dbc(1), t.acp[1].dbc(2), nz(pl), nz(pu));
            CHECK(t.acp[2].adj() < -70 && t.acp[1].alt() < -70, "A: unmodulated %.1f, alternate %.1f dBc", t.acp[2].adj(), t.acp[1].alt());
        }
    }
    // ---- A2: carrier drifting by 190 Hz after switching on, as seen with a real hand portable ----
    {
        auto drift = [](double t) { return 410.0 + 190.0 * std::exp(-t / 0.7); };
        for (int m = 0; m < 2; m++) {
            Channel c;
            c.idle(0.5);
            c.add(4.0, 0.1, [&](double t) { return drift(t) + (m ? tone(t, 67.0, 374.0) : 0.0); });
            c.idle(0.5);
            auto r = run(c, fm::R12_5);
            const double want = m ? 374.0 : 0.0;
            CHECK(r.size() == 1 && r[0].devPos() < want + 25 && r[0].devNeg() < want + 25 && r[0].devPos() > want - 5 && r[0].devNeg() > want - 5, "A2: drift of the carrier not in the deviation: +%.0f / -%.0f Hz (%.0f)", r.empty() ? 0 : r[0].devPos(), r.empty() ? 0 : r[0].devNeg(), want);
        }
    }
    // ---- B: 25 kHz: 1 kHz 3 kHz deviation with 2nd harmonic 3 % + CTCSS 88.7 Hz 600 Hz; 8 dB hotter speech ----
    {
        Channel c;
        c.idle(0.4);
        c.add(4.0, 0.1, [&](double t) { return -300.0 + tone(t, 1000.0, 3000.0) + tone(t, 2000.0, 90.0) + tone(t, 88.7, 600.0); });
        c.idle(0.4);
        std::vector<int16_t> pcm;
        auto r = run(c, fm::R25, &pcm);
        CHECK(r.size() == 1, "B: one transmission (%d)", (int)r.size());
        if (r.size() == 1) {
            const auto& t = r[0];
            bool std;
            CHECK(t.ctcssValid && std::fabs(t.ctcssHz - 88.7) < 0.03 && std::fabs(t.ctcssDev - 600) < 6 && fm::ctcssNominal(t.ctcssHz, std) == 88.5 && std, "B: CTCSS %.2f Hz, %.0f Hz deviation", t.ctcssHz, t.ctcssDev);
            CHECK(t.tone.valid && std::fabs(t.tone.dev - 3000) < 15 && std::fabs(t.tone.thdPct - 3.0) < 0.1, "B: tone %.0f Hz, THD %.2f %% (3.0), SINAD %.1f dB (30.5)", t.tone.dev, t.tone.thdPct, t.tone.sinadDb);
            CHECK(std::fabs(t.tone.sinadDb - 30.5) < 0.6, "B: SINAD");
            CHECK(!t.carrierValid && std::fabs(t.meanHz + 300) < 6, "B: no unmodulated carrier, mean %.1f Hz", t.meanHz);
            CHECK(t.devPeak() > 3560 && t.devPeak() < 3760, "B: peak +%.0f / -%.0f Hz", t.devPos(), t.devNeg());
            double e = 0;
            for (size_t i = 4000; i < pcm.size(); i++) { e += (double)pcm[i] * pcm[i] / (pcm.size() - 4000); }
            CHECK(std::abs((int)pcm.size() - 32000) < 800 && std::sqrt(e) > 4000 && std::sqrt(e) < 8000, "B: loudspeaker %d samples, rms %.0f", (int)pcm.size(), std::sqrt(e));
        }
    }
    // ---- C: all CTCSS tones of table 1 found (12.5 kHz, 400 Hz) while speech-like noise is sent ----
    {
        int bad = 0;
        double worst = 0, worstD = 0;
        for (int i = 0; i < fm::N_CTCSS; i += 3) {
            Channel c;
            c.noise = 1e-3;
            c.idle(0.2);
            // noise 400 .. 2500 Hz: sum of lines with random phase, keyed in syllables
            std::vector<double> ff, pp;
            std::uniform_real_distribution<double> u(0.0, 1.0);
            for (int k = 0; k < 40; k++) { ff.push_back(400 + 2100 * u(rng)); pp.push_back(6.28 * u(rng)); }
            c.add(2.2, 0.1, [&](double t) {
                double v = 0;
                for (int k = 0; k < 40; k++) { v += std::sin(2 * fm::PI * ff[k] * t + pp[k]); }
                return tone(t, fm::CTCSS[i], 400.0) + 150.0 * v * (0.5 + 0.5 * std::sin(2 * fm::PI * 3.1 * t));
            });
            c.idle(0.2);
            auto r = run(c, fm::R12_5);
            if (r.size() != 1 || !r[0].ctcssValid || r[0].dcsValid) { bad++; printf("  tone %.1f: %d tx, valid %d dcs %d\n", fm::CTCSS[i], (int)r.size(), r.empty() ? 0 : (int)r[0].ctcssValid, r.empty() ? 0 : (int)r[0].dcsValid); continue; }
            worst = (std::max)(worst, 100 * std::fabs(r[0].ctcssHz / fm::CTCSS[i] - 1));
            worstD = (std::max)(worstD, std::fabs(r[0].ctcssDev / 400 - 1) * 100);
        }
        CHECK(bad == 0 && worst < 0.1 && worstD < 3, "C: CTCSS with speech: %d missed, frequency within %.3f %%, deviation within %.1f %%", bad, worst, worstD);
    }
    // ---- D: DCS, rate 1.2 % high and 0, both with speech-like tones; filtered edges ----
    for (int code : { 0023, 0627, 0734, 0162 }) {
        const double rate = 134.4 * (code == 0627 ? 1.012 : code == 0162 ? 0.985 : 1.0);
        const uint32_t w = fm::dcsWord(code);
        Channel c;
        c.noise = 1e-3;
        c.idle(0.3);
        double lp = 0;
        c.add(3.0, 0.1, [&](double t) {
            const int k = (int)std::floor(t * rate + 0.37);
            const double v = (w >> (k % 23)) & 1 ? 400.0 : -400.0;
            lp += (v - lp) * (1 - std::exp(-2 * fm::PI * 300.0 / (fm::FS_IN * 4)));
            return 150.0 + lp + tone(t, 700.0, 900.0) * (std::fmod(t, 0.7) < 0.4) + tone(t, 1130.0, 500.0) * (std::fmod(t, 0.5) < 0.3);
        });
        c.idle(0.3);
        auto r = run(c, fm::R12_5);
        const bool ok = r.size() == 1 && r[0].dcsValid && !r[0].ctcssValid;
        CHECK(ok && r[0].dcsCode == code && std::fabs(r[0].dcsRate / rate - 1) < 0.0015 && std::fabs(r[0].dcsDev - 400) < 16 && std::fabs(r[0].meanHz - 150) < 12, "D: DCS %03o -> %03o, %.2f bit/s (%.2f), %.0f Hz, middle %.0f Hz", code,
              r.empty() ? 0 : r[0].dcsCode, r.empty() ? 0 : r[0].dcsRate, rate, r.empty() ? 0 : r[0].dcsDev, r.empty() ? 0 : r[0].meanHz);
    }
    // ---- E: tone burst 1750 Hz for 1 s, speech, over-deviation; asymmetric ----
    {
        Channel c;
        c.idle(0.3);
        c.add(1.0, 0.1, [&](double t) { return tone(t, 1750.0, 2000.0); });
        c.add(0.6, 0.1, [&](double) { return 0.0; });
        c.add(2.0, 0.1, [&](double t) { return tone(t, 520, 2000) * (std::fmod(t, 0.31) < 0.2) + 1500.0 * std::sin(2 * fm::PI * 1040 * t + 1.2) * (std::fmod(t, 0.43) < 0.3); });
        c.idle(0.3);
        auto r = run(c, fm::R12_5);
        CHECK(r.size() == 1 && r[0].burst.valid && std::fabs(r[0].burst.freq - 1750) < 1 && std::fabs(r[0].burst.seconds - 0.9) < 0.25, "E: tone burst %.1f Hz, %.0f Hz deviation, %.2f s", r.empty() ? 0 : r[0].burst.freq, r.empty() ? 0 : r[0].burst.dev, r.empty() ? 0 : r[0].burst.seconds);
        CHECK(r.size() == 1 && r[0].devPeak() > 3000, "E: over-deviation +%.0f / -%.0f Hz", r.empty() ? 0 : r[0].devPos(), r.empty() ? 0 : r[0].devNeg());
        CHECK(r.size() == 1 && r[0].carrierValid && std::fabs(r[0].carrierHz) < 1.5, "E: carrier in the pause %.2f Hz", r.empty() ? 0 : r[0].carrierHz);
    }
    // ---- F: weak signal: peak error stated, no false peaks beyond it ----
    for (double nse : { 0.01, 0.018, 0.03 }) {
        Channel c;
        c.noise = nse;
        c.idle(0.4);
        c.add(3.0, 0.1, [&](double t) { return tone(t, 1000.0, 1500.0); });
        c.idle(0.4);
        auto r = run(c, fm::R12_5);
        double want = 10 * std::log10(0.01 / (nse * nse) * fm::FS_IN / 19000.0);
        const bool ok = r.size() == 1 && std::fabs(r[0].cnrDb - want) < 1.2;
        CHECK(ok, "F: C/N %.1f dB (about %.1f), peak %.0f Hz (1500), stated noise %.0f Hz, %d transmissions", r.empty() ? 0 : r[0].cnrDb, want, r.empty() ? 0 : r[0].devPeak(), r.empty() ? 0 : r[0].noisePeakHz, (int)r.size());
        if (ok && r[0].peakValid) { CHECK(r[0].devPeak() - 1500 < 1.45 * r[0].noisePeakHz, "F: peak within the stated error"); }
    }
    // ---- G: noise only, and a key-up of 60 ms with a chirp: nothing invented ----
    {
        Channel c;
        c.noise = 0.05;
        c.idle(20.0);
        auto r = run(c, fm::R12_5);
        CHECK(r.empty(), "G: noise alone opens nothing (%d)", (int)r.size());
        Channel d;
        d.idle(0.3);
        d.add(1.0, 0.1, [&](double t) { return t < 0.05 ? 7000.0 * (1 - t / 0.05) : 0.0; });
        d.add(0.02, 0.1, [&](double) { return -6000.0; });
        d.idle(0.3);
        r = run(d, fm::R12_5);
        CHECK(r.size() == 1 && r[0].devPeak() < 60, "G: chirp at switching on / off not in the peak deviation (%.0f Hz)", r.empty() ? 0 : r[0].devPeak());
    }
    printf("%d failed\n", fails);
    return fails ? 1 : 0;
}
