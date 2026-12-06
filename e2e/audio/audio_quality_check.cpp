// Offline check of audio_quality.h on decoded speech (WAV, mono, 16 bit, 8 kHz).
// Build: g++ -O2 -std=c++17 -Idecoder_modules/ch_tetra_demodulator/src e2e/audio/audio_quality_check.cpp -o aq
// Use:   ./aq file.wav [...]     (all frames are treated as error free)
//        ./aq --selftest         (synthetic signals with known results, exit code 1 on failure)
#include "audio_quality.h"
#include <cstdio>
#include <cstring>
#include <vector>
#include <cmath>
#include <algorithm>

static bool readWav(const char* path, std::vector<int16_t>& out, int& fs) {
    FILE* f = fopen(path, "rb");
    if (!f) { return false; }
    char id[4]; uint32_t sz;
    if (fread(id, 1, 4, f) != 4 || memcmp(id, "RIFF", 4)) { fclose(f); return false; }
    fseek(f, 8, SEEK_CUR);
    uint16_t fmt = 0, ch = 0, bits = 0; uint32_t rate = 0;
    while (fread(id, 1, 4, f) == 4 && fread(&sz, 4, 1, f) == 1) {
        if (!memcmp(id, "fmt ", 4)) {
            uint8_t b[64] = {}; if (fread(b, 1, sz < 64 ? sz : 64, f) == 0) { break; }
            if (sz > 64) { fseek(f, sz - 64, SEEK_CUR); }
            memcpy(&fmt, b, 2); memcpy(&ch, b + 2, 2); memcpy(&rate, b + 4, 4); memcpy(&bits, b + 14, 2);
        }
        else if (!memcmp(id, "data", 4)) {
            if (fmt != 1 || ch != 1 || bits != 16) { fclose(f); return false; }
            out.resize(sz / 2);
            size_t got = fread(out.data(), 2, out.size(), f);
            out.resize(got); fs = (int)rate; fclose(f); return true;
        }
        else { fseek(f, sz + (sz & 1), SEEK_CUR); }
    }
    fclose(f); return false;
}

static int selftest() {
    using namespace audio_quality;
    int fail = 0;
    auto check = [&](const char* what, double got, double want, double tol) {
        bool ok = std::fabs(got - want) <= tol;
        printf("%-48s %8.2f (expected %.2f +/- %.2f) %s\n", what, got, want, tol, ok ? "ok" : "FAIL");
        if (!ok) { fail = 1; }
    };
    // 1 kHz sine, amplitude 0.5: RMS -9.03 dBov, active all the time (ITU-T sv56 gives -9.02)
    {
        TxAnalyzer tx; int16_t f[TxAnalyzer::FRAME];
        for (int k = 0; k < 400; k++) {
            for (int i = 0; i < TxAnalyzer::FRAME; i++) { f[i] = (int16_t)lrint(16384.0 * std::sin(2 * PI * 1000.0 * (k * TxAnalyzer::FRAME + i) / 8000.0)); }
            tx.feed(f, false);
        }
        TxResult r = tx.result();
        check("sine 0.5 FS: P.56 level [dBov]", r.levelDbov, -9.03, 0.05);
        check("sine 0.5 FS: crest [dB]", r.crestDb, 3.01, 0.05);
    }
    // 1 s bursts at -26.15 dBov (nominal) with 1 s of zeros: level stays, pauses are digital silence,
    // every burst after the first is a hard onset; BFI frames must not change the level
    {
        TxAnalyzer tx; int16_t f[TxAnalyzer::FRAME]; int16_t z[TxAnalyzer::FRAME] = {};
        double amp = std::pow(10.0, -26.15 / 20.0) * std::sqrt(2.0) * 32768.0;
        for (int b = 0; b < 12; b++) {
            for (int k = 0; k < 33; k++) {
                for (int i = 0; i < TxAnalyzer::FRAME; i++) { f[i] = (int16_t)lrint(amp * std::sin(2 * PI * 440.0 * (k * TxAnalyzer::FRAME + i) / 8000.0)); }
                tx.feed(f, false);
                if (k == 10) { int16_t junk[TxAnalyzer::FRAME]; for (auto& v : junk) { v = 30000; } tx.feed(junk, true); }
            }
            for (int k = 0; k < 33; k++) { tx.feed(z, false); }
        }
        TxResult r = tx.result();
        // the zeros are digital silence and stay out of P.56, so the level is the nominal one
        // (ITU-T sv56 on the whole signal including the zeros gives -27.22 dBov: its 200 ms
        // hangover counts part of the silence as speech)
        check("bursts at nominal level: deviation [dB]", r.deviationDb, 0.0, 0.05);
        check("bursts: hard onsets", r.hardOnsets, 11, 0);
        check("bursts: digital silence in pauses [%]", r.digitalSilencePct, 100.0, 0.1);
        check("bursts: bad frames [%]", r.badFramePct, 100.0 * 12 / (12 * 67), 0.01);
        // speech time counts only the bursts (12 x 33 frames of 30 ms), not the digital silence
        check("bursts: speech time [s]", r.speechS, 12 * 33 * 0.03, 0.05);
    }
    // PTT without speaking: 10 s of digital silence with 7 frames of noise passing a gate
    // must give "no speech" instead of a very quiet speech level
    {
        TxAnalyzer tx; int16_t f[TxAnalyzer::FRAME]; int16_t z[TxAnalyzer::FRAME] = {};
        unsigned seed = 1;
        for (int k = 0; k < 333; k++) {
            if (k % 50 == 25) {
                for (int i = 0; i < TxAnalyzer::FRAME; i++) { seed = seed * 1103515245u + 12345u; f[i] = (int16_t)((int)((seed >> 16) & 0x7ff) - 1024); }
                tx.feed(f, false);
            }
            else { tx.feed(z, false); }
        }
        TxResult r = tx.result();
        check("silent PTT: no speech", r.noSpeech ? 1.0 : 0.0, 1.0, 0.0);
        check("silent PTT: digital silence [%]", r.digitalSilencePct, 100.0 * 326 / 333, 0.1);
    }
    // noise shaped like the long-term spectrum of ITU-T P.50 (equation 4-1): the deviation from
    // P.50 must be close to 0 in every band
    {
        const int N = 8 * 8000;
        std::vector<double> sig(N, 0.0);
        unsigned seed = 12345;
        for (double fq = 80.0; fq < 3900.0; fq += 2.5) {
            double lf = std::log10(fq);
            double sdb = -376.44 + 465.439 * lf - 157.745 * lf * lf + 16.7124 * lf * lf * lf;
            double amp = std::pow(10.0, sdb / 20.0) * std::sqrt(2.5);
            seed = seed * 1103515245u + 12345u;
            double ph = 2 * PI * ((seed >> 8) & 0xffff) / 65536.0;
            for (int i = 0; i < N; i++) { sig[i] += amp * std::sin(2 * PI * fq * i / 8000.0 + ph); }
        }
        double e = 0; for (double v : sig) { e += v * v; }
        double g = std::pow(10.0, -26.15 / 20.0) / std::sqrt(e / N) * 32768.0;
        TxAnalyzer tx; int16_t f[TxAnalyzer::FRAME];
        for (int k = 0; k + TxAnalyzer::FRAME <= N; k += TxAnalyzer::FRAME) {
            for (int i = 0; i < TxAnalyzer::FRAME; i++) { f[i] = (int16_t)lrint(sig[k + i] * g); }
            tx.feed(f, false);
        }
        TxResult r = tx.result();
        double worst = 0;
        for (int b = 0; b < TxResult::NBANDS; b++) { worst = std::max(worst, std::fabs(r.bandDevDb[b])); }
        // Table 1 and equation 4-1 of P.50 themselves differ by up to 0.8 dB in single bands
        check("P.50-shaped noise: largest band deviation [dB]", worst, 0.0, 1.5);
        check("P.50-shaped noise: bass [dB]", r.bassDevDb, 0.0, 0.5);
        check("P.50-shaped noise: treble [dB]", r.trebleDevDb, 0.0, 0.5);
    }
    return fail;
}

int main(int argc, char** argv) {
    if (argc == 2 && !strcmp(argv[1], "--selftest")) { return selftest(); }
    for (int a = 1; a < argc; a++) {
        std::vector<int16_t> pcm; int fs = 0;
        if (!readWav(argv[a], pcm, fs) || fs != 8000) { printf("%s: not mono 16 bit 8 kHz PCM\n", argv[a]); continue; }
        audio_quality::TxAnalyzer tx;
        for (size_t i = 0; i + audio_quality::TxAnalyzer::FRAME <= pcm.size(); i += audio_quality::TxAnalyzer::FRAME) {
            tx.feed(&pcm[i], false);
        }
        audio_quality::TxResult r = tx.result();
        printf("%s\n", argv[a]);
        printf("  duration %.2f s, speech %.2f s, bad frames %.1f %%\n", r.durationS, r.speechS, r.badFramePct);
        if (r.noSpeech) {
            printf("  no speech; noise %.1f dBov, digital silence %.0f %% of frames\n", r.noiseDbov, r.digitalSilencePct);
            continue;
        }
        printf("  P.56 level %.2f dBov = %.2f dBm0, deviation %+.1f dB (%s)\n", r.levelDbov, r.levelDbm0, r.deviationDb,
               r.levelNormative ? "normative" : (r.nearCodecFloor ? "near digital silence limit, read with care" : "provisional, < 10 s speech"));
        printf("  peak %.1f dBov, crest %.1f dB, spread %.1f dB\n", r.peakDbov, r.crestDb, r.levelSpreadDb);
        printf("  noise %.1f dBov, SNR %.1f dB, digital silence %.0f %% of pauses\n", r.noiseDbov, r.snrDb, r.digitalSilencePct);
        printf("  onsets %d, hard onsets %d, first speech %.0f ms, onset overshoot %+.1f dB, pause rise %+.1f dB\n",
               r.onsets, r.hardOnsets, r.firstSpeechMs, r.onsetOvershootDb, r.pauseRiseDb);
        printf("  plosives %.1f /min, spectrum vs ITU-T P.50: bass %+.1f dB, treble %+.1f dB\n", r.plosivesPerMin, r.bassDevDb, r.trebleDevDb);
        printf("  1/3 oct");
        for (int b = 0; b < audio_quality::TxResult::NBANDS; b++) { printf(" %g:%+.0f", audio_quality::THIRD_OCT_HZ[b], r.bandDevDb[b]); }
        printf("\n");
    }
    return 0;
}
