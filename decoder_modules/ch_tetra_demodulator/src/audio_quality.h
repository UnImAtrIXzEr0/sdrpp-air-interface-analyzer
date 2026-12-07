#pragma once
// Reference-free analysis of decoded speech (8 kHz, 16 bit PCM after the speech
// decoder), per transmission.
//
// Normative part: active speech level according to ITU-T P.56 method B and the
// Nominal Sending Level of ETSI TS 100 392-16 V1.2.1 clause 7.4: -20 dBm0 +/- 4 dB
// (= -26.15 dBov) at the uniform PCM interface of the speech codec. The SwMI is
// lossless (clause 7.3.1), so the level at the decoder output of a receiver is
// the level at the encoder input of the sending terminal.
//
// Everything else (noise in pauses, digital silence, onsets, spectrum balance,
// plosives, AGC cues) is diagnostic and not covered by a norm; the limits for
// these values are empirical.
//
// Frames with BFI set (bad or stolen) are left out of every statistic; frames of
// digital silence (below -75 dBov) are left out of the P.56 level.
// No SDR++ dependencies, so it can be tested offline (e2e/audio).

#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <complex>

namespace audio_quality {

    constexpr double PI = 3.14159265358979323846;

    // dBov: 0 dBov = RMS of a full scale square wave (ITU-T G.100.1)
    constexpr double DBM0_TO_DBOV = -6.15;          // -20 dBm0 = -26.15 dBov (TS 100 392-16 7.4.2)
    constexpr double NOMINAL_DBM0 = -20.0;          // TS 100 392-16 7.4.2
    constexpr double TOLERANCE_DB = 4.0;            // TS 100 392-16 7.4.3
    constexpr double DIGITAL_SILENCE_DBOV = -75.0;  // silence through the TETRA codec decodes to about -83 dBov
    constexpr double MIN_SPEECH_S_NORMATIVE = 10.0; // the norm measures 10 s of P.50 artificial voice (7.7.2)
    constexpr double MIN_SPEECH_S_ANY = 1.0;        // below this no speech is reported at all (own choice, not from a norm)

    // ITU-T P.56 method B, running over any number of samples (full scale = 1.0)
    class P56Meter {
    public:
        explicit P56Meter(double fs = 8000.0) { reset(fs); }

        void reset(double fs = 8000.0) {
            g = std::exp(-1.0 / (fs * T));
            hangMax = (long)std::floor(H * fs + 0.5);
            p = q = 0.0; sq = 0.0; n = 0;
            for (int j = 0; j < NTHR; j++) {
                c[j] = std::ldexp(1.0, j - NTHR);   // 2^-15 ... 2^-1
                a[j] = 0; hang[j] = hangMax;        // no hangover before the first activity
            }
        }

        void feed(const float* x, int count) {
            for (int k = 0; k < count; k++) {
                double v = x[k];
                sq += v * v; n++;
                double av = v < 0 ? -v : v;
                p = g * p + (1.0 - g) * av;
                q = g * q + (1.0 - g) * p;
                for (int j = 0; j < NTHR; j++) {
                    if (q >= c[j]) { a[j]++; hang[j] = 0; }
                    else if (hang[j] < hangMax) { a[j]++; hang[j]++; }
                }
            }
        }

        long samples() const { return n; }

        // active speech level in dBov, NAN if there is no speech
        // activity: share of active samples (0..1)
        double activeLevel(double* activity = nullptr) const {
            if (activity) { *activity = 0.0; }
            if (n == 0 || a[0] == 0) { return NAN; }
            double A[NTHR], C[NTHR];
            for (int j = 0; j < NTHR; j++) {
                A[j] = a[j] ? 10.0 * std::log10(sq / (double)a[j] + 1e-20) : NAN;
                C[j] = 20.0 * std::log10(c[j]);
            }
            if (A[0] - C[0] < M) { return NAN; }
            for (int j = 1; j < NTHR; j++) {
                if (a[j] == 0) { break; }
                double d1 = A[j] - C[j];
                if (d1 <= M) {
                    // linear interpolation between threshold j-1 and j where A - C = M
                    double d0 = A[j - 1] - C[j - 1];
                    double t = (d0 == d1) ? 0.0 : (d0 - M) / (d0 - d1);
                    double lvl = A[j - 1] + t * (A[j] - A[j - 1]);
                    if (activity) {
                        double longTerm = 10.0 * std::log10(sq / (double)n + 1e-20);
                        *activity = std::pow(10.0, (longTerm - lvl) / 10.0);
                    }
                    return lvl;
                }
            }
            return NAN;
        }

    private:
        static constexpr double T = 0.03;   // envelope time constant [s]
        static constexpr double H = 0.20;   // hangover [s]
        static constexpr double M = 15.9;   // margin [dB]
        static constexpr int NTHR = 15;
        double g = 0, p = 0, q = 0, sq = 0;
        long n = 0, hangMax = 0;
        double c[NTHR];
        long a[NTHR];
        long hang[NTHR];
    };

    struct TxResult {
        double durationS = 0;       // all frames fed
        double goodS = 0;           // frames without BFI
        double badFramePct = 0;
        double speechS = 0;         // active speech (P.56 activity x time fed to P.56, i.e. good frames above digital silence)
        bool noSpeech = false;      // less than MIN_SPEECH_S_ANY of speech: no level and no speech values
        double levelDbov = NAN;     // P.56 active speech level
        double levelDbm0 = NAN;
        double deviationDb = NAN;   // level - (-20 dBm0)
        bool levelNormative = false;// enough speech for a normative statement
        bool nearCodecFloor = false;// level within 20 dB of the digital silence limit: quiet
                                    // speech frames may be taken for silence, read with care
        double peakDbov = NAN;
        double crestDb = NAN;       // peak - active level
        double noiseDbov = NAN;     // median level of frames below the P.56 threshold (active level - 15.9 dB)
        double snrDb = NAN;         // active level - noise
        double digitalSilencePct = NAN; // share of pause frames below -75 dBov
        int onsets = 0;             // pause -> speech transitions
        int hardOnsets = 0;         // onsets straight out of digital silence to near full level
        double firstSpeechMs = NAN; // time from first frame to first speech frame
        double onsetOvershootDb = NAN; // first 300 ms of speech relative to the active level (AGC attack)
        double pauseRiseDb = NAN;   // mean rise of the noise within pauses >= 600 ms, from 210 ms on (AGC release, "pumping")
        double levelSpreadDb = NAN; // 90th - 10th percentile of speech frame levels
        double plosivesPerMin = NAN;// low frequency bursts (popping) per minute of speech
        // Long-term spectrum of the speech in one-third octave bands (THIRD_OCT_HZ) compared
        // with the artificial voice of ITU-T P.50 (09/99) Table 1: deviation per band in dB,
        // aligned so that the mean deviation of the bands 315-2500 Hz is 0
        static constexpr int NBANDS = 16;
        double bandDevDb[NBANDS];
        // Terminals attenuate below about 300 Hz on purpose (sending filter), so a negative
        // bass value is normal; only a positive one (bass heavy, close talking) is a finding.
        double bassDevDb = NAN;     // mean deviation 125-250 Hz (positive: bass heavy)
        double trebleDevDb = NAN;   // mean deviation 2000-3150 Hz (negative: dull, positive: sharp)
    };

    // centre frequencies of the one-third octave bands (ISO 266), 100 Hz to 3.15 kHz
    // (the 4 kHz band reaches above the Nyquist frequency of 8 kHz sampling)
    constexpr double THIRD_OCT_HZ[TxResult::NBANDS] = {
        100, 125, 160, 200, 250, 315, 400, 500, 630, 800, 1000, 1250, 1600, 2000, 2500, 3150 };
    // ITU-T P.50 (09/99) Table 1, one-third octave sound pressure level of the artificial
    // voice [dBPa] for the bands above (normalised to -4.7 dBPa wideband)
    constexpr double P50_THIRD_OCT_DB[TxResult::NBANDS] = {
        -23.1, -19.2, -16.4, -14.4, -13.4, -13.0, -13.3, -14.1, -15.4, -17.0, -18.9, -21.0, -23.0, -25.1, -26.9, -28.6 };

    // Collects one transmission. feed() takes 30 ms frames (240 samples at 8 kHz).
    class TxAnalyzer {
    public:
        static constexpr int FRAME = 240;
        static constexpr double FS = 8000.0;
        static constexpr int NFFT = 1024;   // spectrum over the last 4 frames (120 ms), 7.8 Hz per bin
        static constexpr int NWIN = 4 * FRAME;
        // Frames kept for the per-frame statistics: 20 min. A longer transmission (a stuck
        // PTT, an open channel) still updates level, peak and frame counts, but the
        // statistics over the frames (pauses, onsets, spectrum, spread) cover the first
        // 20 min only, so the memory stays bounded (about 3 MB).
        static constexpr size_t MAX_FRAMES = 40000;

        TxAnalyzer() { reset(); }

        void reset() {
            p56.reset(FS);
            frames.clear();
            peak = 0.0; nBad = 0; nGood = 0; nFed = 0;
            histLen = 0;
        }

        void feed(const int16_t* pcm, bool bfi) {
            Frame f;
            f.bad = bfi;
            if (bfi) {
                nBad++;
                // the spectrum window must not join speech from both sides of a bad frame
                histLen = 0;
                if (frames.size() < MAX_FRAMES) { frames.push_back(f); }
                return;
            }
            nGood++;
            float x[FRAME];
            double e = 0.0;
            for (int i = 0; i < FRAME; i++) {
                x[i] = pcm[i] / 32768.0f;
                e += (double)x[i] * x[i];
                double av = std::fabs(x[i]);
                if (av > peak) { peak = av; }
            }
            f.levelDb = 10.0 * std::log10(e / FRAME + 1e-20);
            // Digital silence (a muted microphone path, a gate or noise suppression in the
            // sending terminal) contains no speech and is left out of the P.56 measurement.
            // With normal levels this changes the result by a few tenths of a dB; with very
            // quiet terminals P.56 would otherwise count the silence as speech (its threshold
            // lies 15.9 dB below the active level) and read several dB too low.
            if (f.levelDb >= DIGITAL_SILENCE_DBOV) { p56.feed(x, FRAME); nFed++; }
            // spectrum of the last 4 good frames (Hann, zero padded to 1024), only once 4 are
            // there; the band energies are kept per frame
            for (int i = 0; i < NWIN - FRAME; i++) { hist[i] = hist[i + FRAME]; }
            for (int i = 0; i < FRAME; i++) { hist[NWIN - FRAME + i] = x[i]; }
            if (histLen < 4) { histLen++; }
            if (histLen == 4) {
                std::vector<std::complex<double>> b(NFFT);
                for (int i = 0; i < NWIN; i++) { b[i] = hist[i] * (0.5 - 0.5 * std::cos(2.0 * PI * i / (NWIN - 1))); }
                fft(b.data());
                f.hasBands = true;
                double lo = 0, tot = 0;
                for (int k = 1; k <= NFFT / 2; k++) {
                    double fq = k * FS / NFFT, pw = std::norm(b[k]);
                    tot += pw;
                    if (fq < 200.0) { lo += pw; }
                    for (int j = 0; j < TxResult::NBANDS; j++) {
                        // band edges fc * 2^(+-1/6)
                        if (fq >= THIRD_OCT_HZ[j] * 0.8909 && fq < THIRD_OCT_HZ[j] * 1.1225) { f.band[j] += (float)pw; }
                    }
                }
                f.lowShare = tot > 0 ? lo / tot : 0.0;
            }
            if (frames.size() < MAX_FRAMES) { frames.push_back(std::move(f)); }
        }

        // convenience for the decoder tap: one slot = 2 frames with their BFI
        void feedSlot(const int16_t* pcm480, const int16_t* bfi) {
            feed(pcm480, bfi[0] != 0);
            feed(pcm480 + FRAME, bfi[1] != 0);
        }

        // running values for a live meter
        double liveLevelDbov(double* activity = nullptr) const { return p56.activeLevel(activity); }
        double lastFrameDbov() const {
            for (auto it = frames.rbegin(); it != frames.rend(); ++it) { if (!it->bad) { return it->levelDb; } }
            return NAN;
        }

        TxResult result() const {
            TxResult r;
            for (double& v : r.bandDevDb) { v = NAN; }
            const double fd = FRAME / FS;
            r.durationS = (nGood + nBad) * fd;
            r.goodS = nGood * fd;
            r.badFramePct = (nGood + nBad) == 0 ? 0.0 : 100.0 * nBad / (nGood + nBad);
            double act = 0;
            r.levelDbov = p56.activeLevel(&act);
            // P.56 only sees the frames above digital silence, so its activity refers to them
            if (!std::isnan(r.levelDbov)) { r.speechS = act * nFed * fd; }
            if (std::isnan(r.levelDbov) || r.speechS < MIN_SPEECH_S_ANY) {
                // e.g. PTT pressed without speaking: a few frames of noise passing a gate
                // would otherwise be reported as a (very quiet) speech level
                r.noSpeech = true;
                r.levelDbov = NAN;
                std::vector<double> lv;
                for (const Frame& f : frames) { if (!f.bad) { lv.push_back(f.levelDb); } }
                if (lv.size() >= 10) {
                    r.noiseDbov = percentile(lv, 0.5);
                    int sil = 0;
                    for (double v : lv) { if (v < DIGITAL_SILENCE_DBOV) { sil++; } }
                    r.digitalSilencePct = 100.0 * sil / lv.size();
                }
                r.peakDbov = 20.0 * std::log10(peak + 1e-20);
                return r;
            }
            r.levelDbm0 = r.levelDbov - DBM0_TO_DBOV;
            r.deviationDb = r.levelDbm0 - NOMINAL_DBM0;
            r.nearCodecFloor = r.levelDbov < DIGITAL_SILENCE_DBOV + 20.0;
            r.levelNormative = r.speechS >= MIN_SPEECH_S_NORMATIVE && !r.nearCodecFloor;
            r.peakDbov = 20.0 * std::log10(peak + 1e-20);
            r.crestDb = r.peakDbov - r.levelDbov;

            // frame classes relative to the active level
            const double actThr = r.levelDbov - 15.9;   // P.56 margin
            std::vector<double> pauseLv, speechLv;
            double sBand[TxResult::NBANDS] = {};
            int plos = 0, nSpeech = 0, nBandFrames = 0;
            bool prevPause = true, prevSilence = true, seenSpeech = false;
            double prevLevel = -200.0;
            int firstSpeech = -1, overshootN = 0;
            double overshootE = 0;
            // pauses: rise from their start to their end
            double riseSum = 0; int riseN = 0;
            std::vector<double> run;
            auto closeRun = [&]() {
                // skip the first 210 ms (decay of the last syllable, hangover)
                if (run.size() >= 20) {
                    double a0 = (run[7] + run[8] + run[9]) / 3.0;
                    size_t m = run.size();
                    double a1 = (run[m - 1] + run[m - 2] + run[m - 3]) / 3.0;
                    riseSum += a1 - a0; riseN++;
                }
                run.clear();
            };
            for (size_t i = 0; i < frames.size(); i++) {
                const Frame& f = frames[i];
                if (f.bad) { closeRun(); continue; }
                bool silence = f.levelDb < DIGITAL_SILENCE_DBOV;
                bool speech = f.levelDb >= actThr && !silence;
                bool pause = !speech;
                if (speech) {
                    speechLv.push_back(f.levelDb);
                    if (f.hasBands) {
                        for (int j = 0; j < TxResult::NBANDS; j++) { sBand[j] += f.band[j]; }
                        nBandFrames++;
                    }
                    nSpeech++;
                    // popping: sudden low frequency burst at speech level
                    if (f.hasBands && f.lowShare > 0.5 && f.levelDb >= r.levelDbov && f.levelDb - prevLevel >= 10.0) { plos++; }
                    if (prevPause && seenSpeech) {
                        r.onsets++;
                        if (prevSilence && f.levelDb >= r.levelDbov - 6.0) { r.hardOnsets++; }
                    }
                    if (firstSpeech < 0) { firstSpeech = (int)i; }
                    if (overshootN < 10) { overshootE += std::pow(10.0, f.levelDb / 10.0); overshootN++; }
                    seenSpeech = true;
                    closeRun();
                }
                if (pause) {
                    pauseLv.push_back(f.levelDb);
                    if (seenSpeech && !silence) { run.push_back(f.levelDb); } else { closeRun(); }
                }
                else if (!speech) { closeRun(); }
                prevPause = pause;
                prevSilence = silence;
                prevLevel = f.levelDb;
            }
            closeRun();
            if (firstSpeech >= 0) { r.firstSpeechMs = firstSpeech * fd * 1000.0; }
            if (overshootN >= 10 && r.speechS >= 2.0) {
                r.onsetOvershootDb = 10.0 * std::log10(overshootE / overshootN) - r.levelDbov;
            }
            if (riseN > 0) { r.pauseRiseDb = riseSum / riseN; }
            if (pauseLv.size() >= 10) {
                r.noiseDbov = percentile(pauseLv, 0.5);
                r.snrDb = r.levelDbov - r.noiseDbov;
                int sil = 0;
                for (double v : pauseLv) { if (v < DIGITAL_SILENCE_DBOV) { sil++; } }
                r.digitalSilencePct = 100.0 * sil / pauseLv.size();
            }
            if (speechLv.size() >= 10) {
                r.levelSpreadDb = percentile(speechLv, 0.9) - percentile(speechLv, 0.1);
            }
            if (nBandFrames >= 30) {   // at least about 1 s of speech
                double dev[TxResult::NBANDS];
                double ref = 0; int nRef = 0;
                for (int j = 0; j < TxResult::NBANDS; j++) {
                    dev[j] = 10.0 * std::log10(sBand[j] / nBandFrames + 1e-30) - P50_THIRD_OCT_DB[j];
                    if (THIRD_OCT_HZ[j] >= 315 && THIRD_OCT_HZ[j] <= 2500) { ref += dev[j]; nRef++; }
                }
                ref /= nRef;
                double bass = 0, treble = 0; int nb = 0, nt = 0;
                for (int j = 0; j < TxResult::NBANDS; j++) {
                    r.bandDevDb[j] = dev[j] - ref;
                    if (THIRD_OCT_HZ[j] >= 125 && THIRD_OCT_HZ[j] <= 250) { bass += r.bandDevDb[j]; nb++; }
                    if (THIRD_OCT_HZ[j] >= 2000) { treble += r.bandDevDb[j]; nt++; }
                }
                r.bassDevDb = bass / nb;
                r.trebleDevDb = treble / nt;
            }
            if (nSpeech > 0) {
                if (r.speechS > 0) { r.plosivesPerMin = plos * 60.0 / r.speechS; }
            }
            return r;
        }

    private:
        struct Frame {
            bool bad = false;
            double levelDb = -200.0;
            double lowShare = 0.0;          // share of the energy below 200 Hz
            bool hasBands = false;
            float band[TxResult::NBANDS] = {};
        };

        static double percentile(std::vector<double> v, double q) {
            std::sort(v.begin(), v.end());
            double pos = q * (v.size() - 1);
            size_t i = (size_t)pos;
            double t = pos - i;
            return (i + 1 < v.size()) ? v[i] * (1 - t) + v[i + 1] * t : v[i];
        }

        static void fft(std::complex<double>* a) {
            const int n = NFFT;
            for (int i = 1, j = 0; i < n; i++) {
                int bit = n >> 1;
                for (; j & bit; bit >>= 1) { j ^= bit; }
                j ^= bit;
                if (i < j) { std::swap(a[i], a[j]); }
            }
            for (int len = 2; len <= n; len <<= 1) {
                double ang = -2.0 * PI / len;
                std::complex<double> wl(std::cos(ang), std::sin(ang));
                for (int i = 0; i < n; i += len) {
                    std::complex<double> w(1.0);
                    for (int j = 0; j < len / 2; j++) {
                        std::complex<double> u = a[i + j], v = a[i + j + len / 2] * w;
                        a[i + j] = u + v; a[i + j + len / 2] = u - v;
                        w *= wl;
                    }
                }
            }
        }

        P56Meter p56;
        std::vector<Frame> frames;
        double peak = 0.0;
        long nBad = 0, nGood = 0, nFed = 0;
        float hist[NWIN] = {};
        int histLen = 0;
    };

}
