#pragma once
// Guided audio calibration of one radio (view "Audio quality", softkey "Calibrate").
//
// The user speaks the same text six times with one PTT each: normal (5-10 cm),
// with distance (20-30 cm), loud, soft, a silent PTT and with background noise.
// Every transmission is rated by the audio quality rating (audio_quality.h, via
// Live); a step counts when the transmission has at least 10 s of speech (the
// measuring time of TS 100 392-16 7.7.2), less than 5 % bad frames and comes from
// the ISSI being calibrated. From the steps follow the findings (level against
// the nominal level of TS 100 392-16 7.4, gain control, drop with distance,
// loud / soft, pauses, background noise, tone) and a recommendation in direction
// and dB. The program does not know the codeplug steps of a radio, so it names
// the change in dB only.
//
// A saved calibration is kept per ISSI and audio profile name; one per ISSI is the
// reference of the live diagnosis, which then tells how much of a deviation comes
// from the speaking (against the calibration) and how much from the device.
//
// Only the level limits are from a norm; the limits marked "empirical" come from
// the calibration recordings of 06.12.2026 (MXP600, MXP660).
// No SDR++ or ImGui dependencies (offline test: e2e/audio).

#include "audio_quality_live.h"
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace audio_quality {

    enum CalStepId { CAL_NORMAL = 0, CAL_DISTANCE, CAL_LOUD, CAL_SOFT, CAL_SILENT, CAL_NOISE, CAL_STEPS };

    struct CalStepInfo {
        const char* title;        // English key of ui_text
        const char* shortTitle;   // for narrow tables
        const char* distance;
        const char* instruction;
        const char* csvName;
    };
    inline const CalStepInfo& calStepInfo(int i) {
        static const CalStepInfo s[CAL_STEPS] = {
            { "Speak normally", "Normal", "5-10 cm", "Microphone 5-10 cm from the mouth, normal voice as in a real call. Press PTT, wait a moment, then read the text.", "normal" },
            { "With distance", "Distance", "20-30 cm", "Hold the radio 20-30 cm away, same voice as before. Press PTT, wait a moment, then read the text.", "distance" },
            { "Speak loudly", "Loud", "5-10 cm", "Distance 5-10 cm as with \"normal\", clearly louder than usual, but do not shout. Press PTT, wait a moment, then read the text.", "loud" },
            { "Speak softly", "Soft", "5-10 cm", "Distance 5-10 cm, clearly more quietly than usual, but not whispering. Press PTT, wait a moment, then read the text.", "soft" },
            { "Silent (PTT without speech)", "Silent", "10 s", "Press PTT for about 10 s without speaking and without moving. This shows what the radio sends in speech pauses.", "silent" },
            { "With background noise", "Noise", "5-10 cm", "Switch on a noise source about 1 m from the radio (radio programme, fan, running water), about as loud as a normal conversation. Then speak normally at 5-10 cm.", "noise" } };
        return s[std::clamp(i, 0, CAL_STEPS - 1)];
    }
    // reading text (own text, about 15-20 s at a normal pace)
    inline const char* calReadingText() {
        return "This is a speech sample for the calibration. I am counting: one, two, three, four, five, six, seven, eight, nine, ten. "
               "Peter packs big boxes, Tina takes cold cups. Six sharp scissors cut short strings. "
               "At the foot of the hill a quiet brook flows through the green valley. End of the speech sample.";
    }

    constexpr double CAL_SILENT_MIN_S = 8.0;      // silent step: at least this long (10 s asked)
    constexpr double CAL_AGC_SPREAD_DB = 6.0;     // empirical: spread normal/distance/loud/soft with AGC 3-5 dB, without 9-12 dB
    constexpr double CAL_SNR_DROP_DB = 6.0;       // empirical: noise step clearly worse than normal
    constexpr double CAL_PEAK_MAX_DBOV = -1.0;    // headroom of the loudest step after a gain change
    constexpr double CAL_LEVEL_SAME_DB = 3.0;     // empirical: live level "as calibrated"
    constexpr double CAL_TONE_SAME_DB = 6.0;      // like LIM_TONE_DB: largest band difference "as calibrated"
    constexpr double CAL_GATE_PCT = 90.0;         // silent step: digital silence in at least this share of frames = muting

    struct CalStep {
        bool done = false;
        bool skipped = false;
        time_t at = 0;
        TxResult r;
    };

    struct Calibration {
        uint32_t issi = 0;
        std::string device;     // device type (as in the device list of the audio quality)
        std::string profile;    // name of the audio profile in the codeplug (free text)
        time_t at = 0;          // when it was saved (or the start)
        bool ref = false;       // reference of the live diagnosis for this ISSI
        CalStep s[CAL_STEPS];
        const TxResult* level(int i) const {
            if (i < 0 || i >= CAL_STEPS || !s[i].done || s[i].r.noSpeech || std::isnan(s[i].r.levelDbm0)) { return nullptr; }
            return &s[i].r;
        }
        bool complete() const {
            for (int i = 0; i < CAL_STEPS; i++) { if (!s[i].done) { return false; } }
            return true;
        }
    };

    // Is the transmission usable for the step? Empty: yes, otherwise the reason (text filled in).
    inline std::string calCheck(int step, const TxResult& r) {
        char b[256];
        if (r.badFramePct > LIM_BAD_FRAMES_PCT) {
            snprintf(b, sizeof(b), ui_text::T("%.0f %% bad frames (at most 5 %%): improve the reception and repeat."), r.badFramePct);
            return b;
        }
        if (step == CAL_SILENT) {
            if (r.durationS < CAL_SILENT_MIN_S) {
                snprintf(b, sizeof(b), ui_text::T("Too short: %.1f s, hold PTT for about 10 s."), r.durationS);
                return b;
            }
            if (!r.noSpeech) {
                snprintf(b, sizeof(b), ui_text::T("%.1f s of speech recognised: repeat without speaking."), r.speechS);
                return b;
            }
            return std::string();
        }
        if (r.noSpeech || std::isnan(r.levelDbm0)) { return ui_text::T("No speech recognised: speak the text into the microphone."); }
        if (r.speechS < MIN_SPEECH_S_NORMATIVE) {
            snprintf(b, sizeof(b), ui_text::T("Too short: %.1f s of speech, at least 10 s are needed (read the whole text)."), r.speechS);
            return b;
        }
        return std::string();
    }

    // one line of the findings table
    struct CalFinding {
        std::string label;   // English key
        std::string value;   // filled in
        std::string note;    // filled in
        int sev = 0;         // 0 note (grey), 1 fine (green), 2 finding (orange), 3 serious (red), 4 value (yellow)
    };
    struct CalAdvice {
        int sev = 0;
        std::string text;    // filled in
        std::string detail;  // filled in (grey line below), may be empty
    };
    struct CalEval {
        std::vector<CalFinding> findings;
        std::vector<CalAdvice> advice;
        double gainDb = NAN;    // recommended change of the microphone gain (rounded), NAN: none
        double spreadDb = NAN;  // spread of the levels normal/distance/loud/soft
        int agc = -1;           // -1 unknown, 0 not detectable, 1 active
    };

    inline std::string calFmt(double v, const char* fmt) {
        if (std::isnan(v)) { return "--"; }
        char b[48];
        snprintf(b, sizeof(b), fmt, v);
        return b;
    }

    inline CalEval evaluate(const Calibration& c) {
        CalEval e;
        char b[400], d[400];
        const TxResult* n = c.level(CAL_NORMAL);
        const TxResult* dist = c.level(CAL_DISTANCE);
        const TxResult* loud = c.level(CAL_LOUD);
        const TxResult* soft = c.level(CAL_SOFT);
        const TxResult* noisy = c.level(CAL_NOISE);
        const TxResult* sil = c.s[CAL_SILENT].done ? &c.s[CAL_SILENT].r : nullptr;
        auto add = [&](const char* label, const std::string& v, const std::string& note, int sev) {
            CalFinding f; f.label = label; f.value = v; f.note = note; f.sev = sev; e.findings.push_back(f);
        };

        // ---- level of "normal" against the nominal level ----
        if (n) {
            double dv = n->deviationDb;
            std::string note = ui_text::T("(TS 100 392-16, 7.4.3: +-4 dB)");
            if (!n->levelNormative) { note += std::string(" ") + ui_text::T("provisional"); }
            if (dv < -TOLERANCE_DB) { snprintf(b, sizeof(b), ui_text::T("%.1f dB below nominal"), -dv); add("Sending level normal", b, note, 3); }
            else if (dv > TOLERANCE_DB) { snprintf(b, sizeof(b), ui_text::T("%.1f dB above nominal"), dv); add("Sending level normal", b, note, 3); }
            else { snprintf(b, sizeof(b), ui_text::T("within nominal (%+.1f dB)"), dv); add("Sending level normal", b, note, 1); }
        }
        else { add("Sending level normal", ui_text::T("not measured"), "", 0); }

        // ---- gain control: spread of the four speaking steps ----
        {
            double lo = 1e9, hi = -1e9;
            int cnt = 0;
            for (const TxResult* p : { n, dist, loud, soft }) {
                if (p) { lo = (std::min)(lo, p->levelDbm0); hi = (std::max)(hi, p->levelDbm0); cnt++; }
            }
            if (cnt >= 3) {
                e.spreadDb = hi - lo;
                e.agc = e.spreadDb <= CAL_AGC_SPREAD_DB ? 1 : 0;
                snprintf(d, sizeof(d), ui_text::T("- spread normal/distance/loud/soft %.1f dB (measured with AGC 3-5 dB, without 9-12 dB; empirical)"), e.spreadDb);
                add("Gain control (AGC)", ui_text::T(e.agc ? "active" : "not detectable"), d, 4);
            }
            else { add("Gain control (AGC)", "--", ui_text::T("- needs three of the steps normal, distance, loud, soft"), 0); }
        }
        if (n && dist) { add("Drop with distance", calFmt(dist->levelDbm0 - n->levelDbm0, "%+.1f dB"), ui_text::T("at 20-30 cm"), 4); }
        if (n && (loud || soft)) {
            snprintf(b, sizeof(b), "%s / %s", calFmt(loud ? loud->levelDbm0 - n->levelDbm0 : NAN, "%+.1f").c_str(), calFmt(soft ? soft->levelDbm0 - n->levelDbm0 : NAN, "%+.1f dB").c_str());
            add("Loud / soft", b, ui_text::T("against normal"), 4);
        }
        // ---- pauses ----
        bool gate = false;
        if (sil && !std::isnan(sil->digitalSilencePct)) {
            gate = sil->digitalSilencePct >= CAL_GATE_PCT;
            snprintf(d, sizeof(d), ui_text::T("- silent: %.0f %% digital silence, noise %.0f dBov"), sil->digitalSilencePct, sil->noiseDbov);
            add("Pauses", ui_text::T(gate ? "muting" : "noise is sent"), d, 4);
        }
        else if (n && !std::isnan(n->digitalSilencePct)) {
            gate = n->digitalSilencePct > LIM_DIGSIL_PCT;
            snprintf(d, sizeof(d), ui_text::T("- normal: digital silence in %.0f %% of the pauses"), n->digitalSilencePct);
            add("Pauses", ui_text::T(gate ? "muting" : "noise is sent"), d, 4);
        }
        // ---- background noise ----
        bool noiseBad = false;
        if (noisy && n && !std::isnan(noisy->snrDb) && !std::isnan(n->snrDb)) {
            double drop = n->snrDb - noisy->snrDb;
            if (noisy->snrDb < LIM_SNR_DB) {
                noiseBad = true;
                snprintf(d, sizeof(d), ui_text::T("- speech to noise %.0f dB (normal %.0f dB, limit 20 dB)"), noisy->snrDb, n->snrDb);
                add("Background noise", ui_text::T("comes through"), d, 2);
            }
            else if (drop >= CAL_SNR_DROP_DB) {
                snprintf(d, sizeof(d), ui_text::T("- speech to noise %.0f dB (normal %.0f dB), still above 20 dB"), noisy->snrDb, n->snrDb);
                add("Background noise", ui_text::T("audible, acceptable"), d, 4);
            }
            else {
                snprintf(d, sizeof(d), ui_text::T("- speech to noise %.0f dB as with normal (%.0f dB): suppressed, or the noise source was too quiet"), noisy->snrDb, n->snrDb);
                add("Background noise", ui_text::T("no drop"), d, 1);
            }
        }
        // ---- tone ----
        bool toneBad = false;
        if (n && !std::isnan(n->trebleDevDb)) {
            toneBad = n->bassDevDb > LIM_TONE_DB || std::fabs(n->trebleDevDb) > LIM_TONE_DB;
            snprintf(d, sizeof(d), ui_text::T("- treble %+.1f dB, bass %+.1f dB (terminals filter below 300 Hz)"), n->trebleDevDb, n->bassDevDb);
            add("Tone (ITU-T P.50)", ui_text::T(toneBad ? "remarkable" : "unremarkable"), d, toneBad ? 2 : 1);
        }

        // ---- recommendation ----
        auto addA = [&](int sev, const std::string& t, const std::string& det) { CalAdvice a; a.sev = sev; a.text = t; a.detail = det; e.advice.push_back(a); };
        if (!n) {
            addA(0, ui_text::T("Without the step \"normal\" there is no level recommendation."), "");
        }
        else {
            double dv = n->deviationDb;
            double want = -dv;                      // gain that brings "normal" to -20 dBm0
            double cap = 1e9;                       // limits: "loud" within the tolerance, no overload
            const char* capWhy = nullptr;
            if (loud) {
                if (TOLERANCE_DB - loud->deviationDb < cap) { cap = TOLERANCE_DB - loud->deviationDb; capWhy = "loud"; }
                if (!std::isnan(loud->peakDbov) && CAL_PEAK_MAX_DBOV - loud->peakDbov < cap) { cap = CAL_PEAK_MAX_DBOV - loud->peakDbov; capWhy = "peak"; }
            }
            else if (!std::isnan(n->peakDbov) && CAL_PEAK_MAX_DBOV - n->peakDbov < cap) { cap = CAL_PEAK_MAX_DBOV - n->peakDbov; capWhy = "peak"; }
            double g = 0.0;
            bool inTol = std::fabs(dv) <= TOLERANCE_DB;
            if (!inTol) { g = (std::min)(want, cap); }
            else if (loud && loud->deviationDb > TOLERANCE_DB) { g = (std::max)(cap, -(TOLERANCE_DB + dv)); }   // loud too loud, normal fine: lower slightly
            // whole dB, without crossing the limit by the rounding
            g = (std::min)((double)std::lround(g), std::floor(cap));
            e.gainDb = g;
            // levels after the change
            std::string after;
            auto pred = [&](const TxResult* p, const char* nm) {
                if (!p) { return; }
                double v = p->levelDbm0 + g;
                char t[96];
                snprintf(t, sizeof(t), "%s %.1f dBm0 (%s)", ui_text::T(nm), v, ui_text::T(std::fabs(v - NOMINAL_DBM0) <= TOLERANCE_DB ? "in range" : "out of range"));
                if (!after.empty()) { after += ", "; }
                after += t;
            };
            pred(n, "normal"); pred(loud, "loud"); pred(soft, "soft"); pred(dist, "distance");
            if (loud && !std::isnan(loud->peakDbov)) {
                char t[96];
                snprintf(t, sizeof(t), ui_text::T("peak loud %.1f dBov"), loud->peakDbov + g);
                after += ", "; after += t;
            }
            if (g >= 1.0) {
                snprintf(b, sizeof(b), ui_text::T("Raise the microphone gain by about %+.0f dB."), g);
                snprintf(d, sizeof(d), "%s %s.", ui_text::T("Then:"), after.c_str());
                addA(2, b, d);
                if (want - g >= 1.0) {
                    snprintf(b, sizeof(b), ui_text::T("More gain would push %s; for the missing %.0f dB switch the Tx AGC on rather than raising the gain further."),
                             ui_text::T(capWhy && !strcmp(capWhy, "peak") ? "the loud speech into overload" : "the loud speech above the nominal range"), want - g);
                    addA(2, b, "");
                }
            }
            else if (g <= -1.0) {
                snprintf(b, sizeof(b), ui_text::T("Lower the microphone gain by about %.0f dB."), -g);
                snprintf(d, sizeof(d), "%s %s.", ui_text::T("Then:"), after.c_str());
                addA(2, b, d);
            }
            else {
                snprintf(d, sizeof(d), "%s.", after.c_str());
                addA(1, ui_text::T("The microphone gain fits: keep it."), d);
            }
            if (dist && dist->levelDbm0 + g < NOMINAL_DBM0 - TOLERANCE_DB) {
                snprintf(b, sizeof(b), ui_text::T("Keep 5-10 cm: at 20-30 cm you would be at %.1f dBm0, below the nominal range."), dist->levelDbm0 + g);
                addA(2, b, e.agc == 0 ? ui_text::T("A Tx AGC would hold the level at a distance (not detectable in this profile).") : "");
            }
            if (soft && soft->levelDbm0 + g < NOMINAL_DBM0 - TOLERANCE_DB) {
                snprintf(b, sizeof(b), ui_text::T("Do not speak too softly: soft speech would arrive at %.1f dBm0, below the nominal range."), soft->levelDbm0 + g);
                addA(2, b, "");
            }
            std::string dh = deviceHint(c.device, g >= 1.0 ? "low" : (g <= -1.0 ? "high" : ""));
            if (!dh.empty()) { addA(0, dh, ""); }
        }
        if (noiseBad) {
            addA(2, ui_text::T("Switch the noise suppression on, or choose a quieter place."), deviceHint(c.device, "noise"));
        }
        if (toneBad && n) {
            if (n->bassDevDb > LIM_TONE_DB) { addA(2, ui_text::T("Bass too strong: increase the distance a little (proximity effect)."), deviceHint(c.device, "tone")); }
            if (n->trebleDevDb < -LIM_TONE_DB) { addA(2, ui_text::T("Treble too weak: do not cover the microphone."), deviceHint(c.device, "tone")); }
            if (n->trebleDevDb > LIM_TONE_DB) { addA(2, ui_text::T("Treble too strong (sharp)."), deviceHint(c.device, "tone")); }
        }
        if (gate) {
            std::string g = deviceHint(c.device, "gate");
            addA(0, ui_text::T("Muting in speech pauses: typical for the device."), g.empty() ? ui_text::T("It cuts off soft word starts: wait briefly after pressing PTT.") : g);
        }
        return e;
    }

    // largest difference of the one-third octave bands 315-3150 Hz between two results
    inline double bandDiffMax(const TxResult& a, const TxResult& b) {
        double m = NAN;
        for (int j = 0; j < TxResult::NBANDS; j++) {
            if (THIRD_OCT_HZ[j] < 315 || std::isnan(a.bandDevDb[j]) || std::isnan(b.bandDevDb[j])) { continue; }
            double v = std::fabs(a.bandDevDb[j] - b.bandDevDb[j]);
            if (std::isnan(m) || v > m) { m = v; }
        }
        return m;
    }

    // live diagnosis against the reference calibration of the talker: the level line
    // (replaces the one of recommend(), topic 1) and a tone line
    inline std::vector<Hint> compareToCalibration(const TxResult& r, const Calibration& c) {
        std::vector<Hint> h;
        const TxResult* n = c.level(CAL_NORMAL);
        if (!n || r.noSpeech || std::isnan(r.levelDbm0)) { return h; }
        char a[200], b2[200], t[480];
        double dv = r.deviationDb, dc = r.levelDbm0 - n->levelDbm0;
        int sev = 1;
        if (dv < -TOLERANCE_DB) { snprintf(a, sizeof(a), ui_text::T("Level %.1f dB below nominal"), -dv); sev = 2; }
        else if (dv > TOLERANCE_DB) { snprintf(a, sizeof(a), ui_text::T("Level %.1f dB above nominal"), dv); sev = 2; }
        else { snprintf(a, sizeof(a), "%s", ui_text::T("Level within the nominal range")); }
        if (dc < -CAL_LEVEL_SAME_DB) { snprintf(b2, sizeof(b2), ui_text::T("%.1f dB below the calibration: spoken further away or more quietly than when calibrating"), -dc); sev = 2; }
        else if (dc > CAL_LEVEL_SAME_DB) { snprintf(b2, sizeof(b2), ui_text::T("%.1f dB above the calibration: spoken closer or louder than when calibrating"), dc); sev = 2; }
        else { snprintf(b2, sizeof(b2), ui_text::T("as calibrated (%+.1f dB)"), dc); }
        snprintf(t, sizeof(t), "%s; %s.", a, b2);
        Hint x; x.sev = sev; x.text = t; x.topic = 1;
        if (std::fabs(n->deviationDb) > TOLERANCE_DB) {
            CalEval e = evaluate(c);
            if (!std::isnan(e.gainDb) && std::fabs(e.gainDb) >= 1.0) {
                snprintf(t, sizeof(t), ui_text::T("The calibration itself lies %+.1f dB from nominal: that part comes from the device setting (recommended: microphone gain about %+.0f dB)."), n->deviationDb, e.gainDb);
            }
            else { snprintf(t, sizeof(t), ui_text::T("The calibration itself lies %+.1f dB from nominal: that part comes from the device setting."), n->deviationDb); }
            x.device = t;
        }
        h.push_back(x);
        double bd = bandDiffMax(r, *n);
        if (!std::isnan(bd)) {
            Hint y; y.topic = 2;
            if (bd > CAL_TONE_SAME_DB) {
                snprintf(t, sizeof(t), ui_text::T("Tone differs from the calibration (one-third octaves up to %.0f dB, treble %+.1f dB): microphone covered or held differently?"), bd,
                         std::isnan(r.trebleDevDb) || std::isnan(n->trebleDevDb) ? 0.0 : r.trebleDevDb - n->trebleDevDb);
                y.sev = 2;
            }
            else { snprintf(t, sizeof(t), ui_text::T("Tone as calibrated (one-third octaves within %.0f dB)."), bd); y.sev = 1; }
            y.text = t;
            h.push_back(y);
        }
        return h;
    }

    // ---- the wizard (state only; drawn by the module) ----
    class CalWizard {
    public:
        enum State { OFF = 0, SETUP, STEP, RESULT };
        State state = OFF;
        int step = 0;
        bool autoIssi = true;        // take the ISSI from the first transmission with speech
        uint32_t issiEntered = 0;
        Calibration cal;
        std::string status;          // last message of the current step (filled in)
        int statusSev = 0;
        bool returnToResult = false; // a single step repeated from the result page
        uint64_t seenSeq = 0;

        void open(const std::string& device) {
            state = SETUP;
            step = 0;
            cal = Calibration();
            cal.device = device;
            status.clear();
            returnToResult = false;
        }
        void begin(uint64_t seqNow) {
            cal.at = time(nullptr);
            if (!autoIssi) { cal.issi = issiEntered; }
            for (auto& s : cal.s) { s = CalStep(); }
            step = 0;
            state = STEP;
            status.clear();
            seenSeq = seqNow;
        }
        void close() { state = OFF; }
        bool active() const { return state != OFF; }
        bool stepValid() const { return state == STEP && cal.s[step].done; }

        // a finished transmission (from Live)
        void onFinished(uint64_t seq, uint32_t talker, const TxResult& r) {
            if (seq == seenSeq) { return; }
            seenSeq = seq;
            if (state != STEP || cal.s[step].done) { return; }
            char b[200];
            if (talker == 0) {
                status = ui_text::T("Transmission without a signalled ISSI: not used.");
                statusSev = 2;
                return;
            }
            if (cal.issi == 0) {
                // the first transmission with speech fixes the ISSI (or the silent step)
                if (r.noSpeech && step != CAL_SILENT) { status = ui_text::T("No speech recognised: speak the text into the microphone."); statusSev = 2; return; }
                cal.issi = talker;
            }
            if (talker != cal.issi) {
                snprintf(b, sizeof(b), ui_text::T("Transmission of %u ignored (another ISSI)."), talker);
                status = b;
                statusSev = 0;
                return;
            }
            std::string why = calCheck(step, r);
            if (!why.empty()) { status = why; statusSev = 3; return; }
            cal.s[step].done = true;
            cal.s[step].skipped = false;
            cal.s[step].at = time(nullptr);
            cal.s[step].r = r;
            status = ui_text::T("Valid. Continue with \"Next\".");
            statusSev = 1;
        }
        void repeat() {
            if (state == RESULT) { return; }
            cal.s[step] = CalStep();
            status.clear();
        }
        void repeatFromResult(int i) {
            step = std::clamp(i, 0, CAL_STEPS - 1);
            cal.s[step] = CalStep();
            state = STEP;
            returnToResult = true;
            status.clear();
        }
        void next() {
            if (state != STEP) { return; }
            status.clear();
            if (returnToResult || step >= CAL_STEPS - 1) { state = RESULT; returnToResult = false; return; }
            step++;
        }
        void skip() {
            if (state != STEP) { return; }
            cal.s[step] = CalStep();
            cal.s[step].skipped = true;
            next();
        }
    };

}
