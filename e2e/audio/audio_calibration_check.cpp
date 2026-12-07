// Offline check of audio_calibration.h (calibration wizard of the view "Audio quality").
// Build: g++ -O2 -std=c++17 -Idecoder_modules/ch_tetra_demodulator/src e2e/audio/audio_calibration_check.cpp -o acal
// Use:   ./acal [--any] [--device TYPE] normal.wav distance.wav loud.wav soft.wav silent.wav noise.wav
//        (decoded speech, mono, 16 bit, 8 kHz, all frames error free; "-" skips a step;
//        --any: also use steps that the wizard would reject, e.g. less than 10 s of speech)
//        ./acal --selftest   (exit code 1 on failure)
#include "audio_calibration.h"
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

using namespace audio_quality;

static TxResult rated(const std::vector<int16_t>& pcm) {
    TxAnalyzer tx;
    for (size_t k = 0; k + TxAnalyzer::FRAME <= pcm.size(); k += TxAnalyzer::FRAME) { tx.feed(&pcm[k], false); }
    return tx.result();
}

static void print(const Calibration& c) {
    CalEval e = evaluate(c);
    for (int i = 0; i < CAL_STEPS; i++) {
        const CalStep& s = c.s[i];
        if (!s.done) { printf("  %-9s --\n", calStepInfo(i).csvName); continue; }
        printf("  %-9s level %7.1f dBm0 dev %+5.1f peak %6.1f noise %5.0f snr %4.0f digsil %4.0f %% speech %4.1f s\n", calStepInfo(i).csvName,
               s.r.levelDbm0, s.r.deviationDb, s.r.peakDbov, s.r.noiseDbov, s.r.snrDb, s.r.digitalSilencePct, s.r.speechS);
    }
    printf("findings:\n");
    for (auto& f : e.findings) { printf("  [%d] %s: %s %s\n", f.sev, f.label.c_str(), f.value.c_str(), f.note.c_str()); }
    printf("advice (gain %+.0f dB):\n", e.gainDb);
    for (auto& a : e.advice) { printf("  [%d] %s\n", a.sev, a.text.c_str()); if (!a.detail.empty()) { printf("      %s\n", a.detail.c_str()); } }
}

static TxResult mk(double dev, double peak, double snr, double speech) {
    TxResult r;
    for (double& b : r.bandDevDb) { b = 0.0; }
    r.durationS = speech * 1.5; r.speechS = speech; r.levelDbm0 = NOMINAL_DBM0 + dev; r.deviationDb = dev;
    r.levelNormative = speech >= MIN_SPEECH_S_NORMATIVE; r.peakDbov = peak; r.snrDb = snr; r.noiseDbov = r.levelDbm0 + DBM0_TO_DBOV - snr;
    r.digitalSilencePct = 40; r.bassDevDb = -15; r.trebleDevDb = 1;
    return r;
}

static int selftest() {
    int fail = 0;
    auto ok = [&](const char* what, bool c) { printf("%s %s\n", c ? "ok  " : "FAIL", what); if (!c) { fail++; } };
    // step checks
    ok("speech 12 s accepted", calCheck(CAL_NORMAL, mk(0, -10, 40, 12)).empty());
    ok("speech 7 s rejected", !calCheck(CAL_NORMAL, mk(0, -10, 40, 7)).empty());
    { TxResult r = mk(0, -10, 40, 12); r.badFramePct = 8; ok("8 % bad frames rejected", !calCheck(CAL_LOUD, r).empty()); }
    { TxResult r; r.noSpeech = true; r.durationS = 10; ok("silent 10 s accepted", calCheck(CAL_SILENT, r).empty());
      r.durationS = 4; ok("silent 4 s rejected", !calCheck(CAL_SILENT, r).empty()); }
    ok("speech in the silent step rejected", !calCheck(CAL_SILENT, mk(0, -10, 40, 3)).empty());
    // MXP660 without AGC (06.12.2026): normal -7.5, distance -12.8, loud -3.8 (peak -10.6), soft -10.7
    Calibration c; c.device = "MXP660";
    auto set = [&](int i, TxResult r) { c.s[i].done = true; c.s[i].r = r; };
    set(CAL_NORMAL, mk(-7.5, -12.7, 37, 12)); set(CAL_DISTANCE, mk(-12.8, -20.1, 37, 12));
    set(CAL_LOUD, mk(-3.8, -10.6, 35, 12)); set(CAL_SOFT, mk(-10.7, -15.0, 31, 12));
    { TxResult r; r.noSpeech = true; r.durationS = 10; r.digitalSilencePct = 98; r.noiseDbov = -81; set(CAL_SILENT, r); }
    set(CAL_NOISE, mk(-8.4, -16, 37, 12));
    CalEval e = evaluate(c);
    ok("no AGC: spread 9 dB", e.agc == 0 && std::fabs(e.spreadDb - 9.0) < 0.05);
    ok("gain +7 dB (normal to nominal, loud stays within +4)", e.gainDb == 7.0);
    // loud limits the gain: loud already +2 -> at most +2
    { Calibration d = c; d.s[CAL_LOUD].r = mk(2.0, -6.0, 35, 12); CalEval f = evaluate(d); ok("gain limited by loud (+2 dB)", f.gainDb == 2.0); }
    // overload limits the gain: loud peak -3 dBov -> at most +2
    { Calibration d = c; d.s[CAL_LOUD].r = mk(-3.8, -3.0, 35, 12); CalEval f = evaluate(d); ok("gain limited by the peak (+2 dB)", f.gainDb == 2.0); }
    // with AGC (spread 4.7 dB, normal in range): no change
    { Calibration d = c; d.s[CAL_NORMAL].r = mk(-1.6, -8, 40, 12); d.s[CAL_DISTANCE].r = mk(-3.0, -10, 38, 12);
      d.s[CAL_LOUD].r = mk(1.8, -5, 40, 12); d.s[CAL_SOFT].r = mk(-2.9, -10, 38, 12);
      CalEval f = evaluate(d); ok("AGC active, gain 0", f.agc == 1 && f.gainDb == 0.0); }
    // too loud: lower
    { Calibration d = c; d.s[CAL_NORMAL].r = mk(6.0, -3, 40, 12); d.s[CAL_LOUD].r = mk(9.0, -1.5, 40, 12);
      CalEval f = evaluate(d); ok("too loud: lower by 6 dB", f.gainDb == -6.0); }
    // live comparison: 11.4 dB below nominal with a calibration at -7.5 -> 3.9 dB below the calibration
    { TxResult r = mk(-11.4, -15, 37, 12); auto h = compareToCalibration(r, c);
      ok("comparison: level line", !h.empty() && h[0].topic == 1 && h[0].sev == 2 && h[0].text.find("3.9 dB below the calibration") != std::string::npos);
      ok("comparison: device part named", !h.empty() && h[0].device.find("+7 dB") != std::string::npos);
      ok("comparison: tone as calibrated", h.size() == 2 && h[1].sev == 1); }
    { TxResult r = mk(-8.0, -15, 37, 12); r.bandDevDb[14] = 9.0; auto h = compareToCalibration(r, c);
      ok("comparison: as calibrated, tone differs", !h.empty() && h[0].text.find("as calibrated") != std::string::npos && h.size() == 2 && h[1].sev == 2); }
    // wizard: ISSI from the first PTT, other ISSI ignored, short PTT rejected
    { CalWizard w; w.open("MXP660"); w.begin(0);
      w.onFinished(1, 2620598, mk(-7.5, -12, 37, 6)); ok("wizard: short PTT rejected", !w.stepValid() && w.statusSev == 3 && w.cal.issi == 2620598);
      w.onFinished(2, 2632609, mk(-7.5, -12, 37, 12)); ok("wizard: other ISSI ignored", !w.stepValid());
      w.onFinished(3, 2620598, mk(-7.5, -12, 37, 12)); ok("wizard: valid step", w.stepValid());
      w.next(); ok("wizard: next step", w.step == CAL_DISTANCE && !w.stepValid());
      for (int i = 1; i < CAL_STEPS; i++) { w.skip(); }
      ok("wizard: result after the last step", w.state == CalWizard::RESULT); }
    printf("%s\n", fail ? "SELFTEST FAILED" : "selftest ok");
    return fail ? 1 : 0;
}

int main(int argc, char** argv) {
    if (argc == 2 && !strcmp(argv[1], "--selftest")) { return selftest(); }
    Calibration c;
    bool any = false;
    int step = 0;
    for (int a = 1; a < argc; a++) {
        if (!strcmp(argv[a], "--any")) { any = true; continue; }
        if (!strcmp(argv[a], "--device") && a + 1 < argc) { c.device = argv[++a]; continue; }
        if (step >= CAL_STEPS) { break; }
        int i = step++;
        if (!strcmp(argv[a], "-")) { continue; }
        std::vector<int16_t> pcm; int fs = 0;
        if (!readWav(argv[a], pcm, fs) || fs != 8000) { printf("%s: not mono 16 bit 8 kHz PCM\n", argv[a]); continue; }
        TxResult r = rated(pcm);
        std::string why = calCheck(i, r);
        if (!why.empty()) { printf("%s (%s): %s\n", calStepInfo(i).csvName, argv[a], why.c_str()); if (!any) { continue; } }
        c.s[i].done = true; c.s[i].r = r;
    }
    print(c);
    return 0;
}
