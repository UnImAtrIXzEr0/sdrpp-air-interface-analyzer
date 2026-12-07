#pragma once
// Live audio quality rating of the call on the loudspeaker (see audio_quality.h).
//
// The decoder hands every decoded speech slot (2 x 30 ms, 8 kHz, with the BFI of
// both frames) to onSlot() in the DSP thread. The GUI thread calls update() every
// frame with what "Playing" shows: it takes the queued slots, cuts them into
// transmissions (one PTT: same timeslot, group and talker; a new talker or the end
// of the hang time closes it) and keeps the results per talker (ISSI).
//
// Only calls known to be clear are rated: speech of an encrypted call, or of a call
// whose encryption is unknown, decodes to noise.
// The device type per ISSI is entered by the user (it cannot be seen on the air
// interface); it only selects additional device hints.
// No SDR++ or ImGui dependencies (offline test: e2e/audio).

#include "audio_quality.h"
#include "iso_time.h"
#include "ui_text.h"
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace audio_quality {

    // basis of the device hints of a device type
    enum HintBasis { BASIS_FREE = -1, BASIS_GENERIC = 0, BASIS_MANUAL = 1, BASIS_MEASURED = 2 };

    struct DeviceType { const char* name; int basis; };
    // MXP600 / MXP660: codeplug fields from the CPS Plus help and the user guides,
    //                  confirmed by measurements (06.12.2026)
    // MXM600: user guide MN010948A01 section 25.6 (audio profiles, mic gain, Tx AGC,
    //         AI noise suppression high / low, basic, off)
    // MTP3550, MTP6550/6650/6750: product information manuals, "Audio Profiles"
    //         (mic gain offsets, AGC, RX/TX noise suppressor; no suppression levels)
    // others: the available documents name no audio profile parameters
    inline const std::vector<DeviceType>& deviceTypes() {
        static const std::vector<DeviceType> t = {
            { "MXP600", BASIS_MEASURED }, { "MXP660", BASIS_MEASURED },
            { "MXM600", BASIS_MANUAL }, { "MTP3550", BASIS_MANUAL }, { "MTP6550", BASIS_MANUAL },
            { "MTP6650", BASIS_MANUAL }, { "MTP6750", BASIS_MANUAL },
            { "MTM5x00", BASIS_GENERIC }, { "MTH800", BASIS_GENERIC }, { "MTM800", BASIS_GENERIC },
            { "MTP850", BASIS_GENERIC }, { "MTP8000Ex", BASIS_GENERIC } };
        return t;
    }
    inline int deviceBasis(const std::string& type) {
        if (type.empty()) { return BASIS_GENERIC; }
        for (const auto& d : deviceTypes()) { if (type == d.name) { return d.basis; } }
        return BASIS_FREE;
    }

    // one rating line: severity 0 note (grey), 1 fine (green), 2 finding (orange), 3 serious (red)
    struct Hint {
        int sev = 0;
        std::string text;     // English (key of ui_text), %-free, numbers already filled in
        std::string device;   // device hint below it (English key), empty if none
        int topic = 0;        // 1: the level line (replaced by the comparison with a calibration)
    };

    // limits of the findings (own choice from the calibration recordings 06.12.2026,
    // not from a norm - the level limit is the tolerance of TS 100 392-16 7.4.3)
    constexpr double LIM_TONE_DB = 6.0;          // bass / treble deviation from P.50
    constexpr double LIM_SNR_DB = 20.0;          // speech to pause noise
    constexpr double LIM_OVERSHOOT_DB = 6.0;     // first 300 ms above the active level
    constexpr double LIM_PAUSE_RISE_DB = 6.0;    // noise rising within pauses
    constexpr double LIM_PLOSIVES_MIN = 2.0;     // per minute of speech
    constexpr double LIM_BAD_FRAMES_PCT = 5.0;
    constexpr double LIM_DIGSIL_PCT = 50.0;
    constexpr double LIM_HARD_ONSET_SHARE = 0.25;  // hard onsets as a share of all onsets

    // device hint for a finding; the texts paraphrase the sources named at deviceTypes()
    inline std::string deviceHint(const std::string& type, const char* finding) {
        auto is = [&](const char* f) { return strcmp(finding, f) == 0; };
        bool mxp600 = type == "MXP600", mxp660 = type == "MXP660", mxm = type == "MXM600";
        bool mtp = type == "MTP3550" || type == "MTP6550" || type == "MTP6650" || type == "MTP6750";
        if (is("low")) {
            if (mxp660) { return ui_text::T("MXP660: switch Tx AGC on or select AI noise suppression in the audio profile; without AGC at 0 dB mic gain 7-11 dB were missing (measured)."); }
            if (mxp600) { return ui_text::T("MXP600: switch Tx AGC on in the audio profile; with AGC the radio was within the nominal range at 0 dB and +6 dB mic gain (measured)."); }
            if (mxm) { return ui_text::T("MXM600: raise the mic gain of the audio profile or switch Tx AGC on (according to the manual it normalises the level)."); }
            if (mtp) { return ui_text::T("Raise the mic gain offset of the user profile or switch AGC on (according to the manual)."); }
        }
        if (is("high")) {
            if (mxp600 || mxp660) { return ui_text::T("Lower the mic gain of the audio profile; keep Tx AGC on."); }
            if (mxm || mtp) { return ui_text::T("Lower the mic gain of the audio profile (according to the manual)."); }
        }
        if (is("gate")) {
            if (mxp600 || mxp660) { return ui_text::T("Muting in speech pauses is typical for this radio and stays with noise suppression off (measured); there is no codeplug field for it."); }
        }
        if (is("noise")) {
            if (mxp660) { return ui_text::T("MXP660: select AI noise suppression low or high in the audio profile."); }
            if (mxp600) { return ui_text::T("MXP600: noise suppression Advanced, with wind Advanced with Wind (needs the dual microphone feature; the AGC then overshoots more, measured)."); }
            if (mxm) { return ui_text::T("MXM600: select AI noise suppression high or low (according to the manual)."); }
            if (mtp) { return ui_text::T("Switch the TX noise suppressor of the user profile on (according to the manual)."); }
        }
        if (is("tone")) {
            if (mxp600 || mxp660) { return ui_text::T("There is no tone control for the built-in microphone: top microphone, 5-10 cm distance; strong noise suppression can damp the treble."); }
        }
        if (is("agc")) {
            if (mxp660) { return ui_text::T("With AI noise suppression the AI sets the level and Tx AGC is hidden; compare AI on and off."); }
            if (mxp600) { return ui_text::T("Noise suppression with wind raises the overshoot at the start of speech (measured +8.6 dB)."); }
        }
        return std::string();
    }

    // recommendations for one result (generic texts, device hints below them)
    inline std::vector<Hint> recommend(const TxResult& r, const std::string& type) {
        std::vector<Hint> h;
        char b[256];
        auto add = [&](int sev, const std::string& t, const char* finding, int topic = 0) {
            Hint x; x.sev = sev; x.text = t; x.topic = topic;
            if (finding) { x.device = deviceHint(type, finding); }
            h.push_back(x);
        };
        if (r.badFramePct > LIM_BAD_FRAMES_PCT) {
            snprintf(b, sizeof(b), ui_text::T("%.0f %% bad frames: not an audio problem, check the radio link (site, antenna); the audio values of this transmission are uncertain."), r.badFramePct);
            add(3, b, nullptr);
        }
        if (r.noSpeech) { add(0, ui_text::T("No speech in this transmission."), nullptr); return h; }
        if (r.nearCodecFloor) { add(3, ui_text::T("Level close to the codec floor: far too quiet, the values are unreliable."), "low", 1); }
        else if (r.deviationDb < -TOLERANCE_DB) {
            snprintf(b, sizeof(b), ui_text::T("Level %.1f dB below nominal: speak closer to the microphone (about 5 cm), towards it, or raise the microphone gain by about that much."), -r.deviationDb);
            add(2, b, "low", 1);
        }
        else if (r.deviationDb > TOLERANCE_DB) {
            snprintf(b, sizeof(b), ui_text::T("Level %.1f dB above nominal: keep some distance, do not shout, or lower the microphone gain."), r.deviationDb);
            add(2, b, "high", 1);
        }
        else { add(1, ui_text::T("Level within the nominal range: distance and gain are fine."), nullptr, 1); }
        // a share of the onsets, so that a long transmission is not flagged for a few cases
        if (r.hardOnsets >= 2 && r.hardOnsets >= LIM_HARD_ONSET_SHARE * r.onsets) {
            snprintf(b, sizeof(b), ui_text::T("%d of %d word starts straight out of digital silence (a muting in the radio cuts off soft starts): speak evenly and not too softly, after pressing PTT wait briefly; weaken a noise gate if it can be set."), r.hardOnsets, r.onsets);
            add(2, b, "gate");
        }
        else if (!std::isnan(r.digitalSilencePct) && r.digitalSilencePct > LIM_DIGSIL_PCT) {
            snprintf(b, sizeof(b), ui_text::T("Digital silence in %.0f %% of the pauses: the radio mutes in pauses. It sounds choppy but is typical for the device."), r.digitalSilencePct);
            add(0, b, "gate");
        }
        if (!std::isnan(r.snrDb) && r.snrDb < LIM_SNR_DB && !(r.digitalSilencePct > LIM_DIGSIL_PCT)) {
            snprintf(b, sizeof(b), ui_text::T("Background noise high (%.0f dB below the speech): choose a quieter place, speak closer, do not breathe straight into the microphone, switch noise suppression on."), r.snrDb);
            add(2, b, "noise");
        }
        if (!std::isnan(r.bassDevDb)) {
            if (r.bassDevDb > LIM_TONE_DB) {
                snprintf(b, sizeof(b), ui_text::T("Bass %.0f dB too strong: increase the distance (proximity effect)."), r.bassDevDb);
                add(2, b, "tone");
            }
            else if (r.bassDevDb < -10.0) { add(0, ui_text::T("Little bass below 300 Hz: normal, terminals filter it out."), nullptr); }
        }
        if (!std::isnan(r.trebleDevDb)) {
            if (r.trebleDevDb < -LIM_TONE_DB) {
                snprintf(b, sizeof(b), ui_text::T("Treble %.0f dB too weak (dull): do not cover the microphone (hand, clothing, bag)."), -r.trebleDevDb);
                add(2, b, "tone");
            }
            else if (r.trebleDevDb > LIM_TONE_DB) {
                snprintf(b, sizeof(b), ui_text::T("Treble %.0f dB too strong (sharp)."), r.trebleDevDb);
                add(2, b, "tone");
            }
        }
        if (!std::isnan(r.plosivesPerMin) && r.plosivesPerMin > LIM_PLOSIVES_MIN) {
            snprintf(b, sizeof(b), ui_text::T("Popping (%.0f per minute): speak past the microphone, increase the distance, use a wind screen."), r.plosivesPerMin);
            add(2, b, nullptr);
        }
        if ((!std::isnan(r.onsetOvershootDb) && r.onsetOvershootDb > LIM_OVERSHOOT_DB) || (!std::isnan(r.pauseRiseDb) && r.pauseRiseDb > LIM_PAUSE_RISE_DB)) {
            snprintf(b, sizeof(b), ui_text::T("Gain control at work (start of speech %+.0f dB, rise in pauses %+.0f dB): speak evenly; shown as a diagnosis, not as an error."),
                     std::isnan(r.onsetOvershootDb) ? 0.0 : r.onsetOvershootDb, std::isnan(r.pauseRiseDb) ? 0.0 : r.pauseRiseDb);
            add(0, b, "agc");
        }
        return h;
    }

    struct TalkerStats {
        uint32_t issi = 0;
        uint32_t lastGroup = 0;     // where the talker spoke last (information only)
        bool lastIndividual = false;
        int ptt = 0;               // transmissions (also without speech)
        double speechS = 0;        // speech of all transmissions with a level
        double energy = 0;         // sum of speech time x linear level (for the mean level)
        double trebleW = 0, trebleS = 0;
        double digsilW = 0, digsilS = 0;
        int hardOnsets = 0, onsets = 0;
        time_t last = 0;
        bool live = false;
        std::deque<std::pair<double, double>> recent;   // level dBm0 and speech time of the last PTTs
        TxResult lastResult;
        bool hasLast = false;
        TxResult lastRated;          // last transmission with speech (its diagnosis can be shown later)
        time_t lastRatedAt = 0;
        double levelDbm0() const { return speechS > 0 && energy > 0 ? 10.0 * std::log10(energy / speechS) : NAN; }
        double treble() const { return trebleS > 0 ? trebleW / trebleS : NAN; }
        double digsil() const { return digsilS > 0 ? digsilW / digsilS : NAN; }
    };

    class Live {
    public:
        static constexpr int RECENT = 20;
        static constexpr size_t MAX_QUEUE = 400;      // 12 s of slots
        static constexpr double RESULT_EVERY_S = 0.5;
        static constexpr double HANG_S = 2.0;          // like the hang time of "Playing"

        // ---- DSP thread ----
        void onSlot(const int16_t* pcm, int count, const int16_t* bfi, int tn) {
            if (count != 2 * TxAnalyzer::FRAME) { return; }
            std::lock_guard<std::mutex> lk(qMtx);
            if (!enabledFlag) { return; }
            Slot s;
            memcpy(s.pcm, pcm, sizeof(s.pcm));
            s.bfi[0] = bfi ? bfi[0] : 0;
            s.bfi[1] = bfi ? bfi[1] : 0;
            s.tn = tn;
            q.push_back(s);
            while (q.size() > MAX_QUEUE) { q.pop_front(); }
        }

        // ---- GUI thread ----
        void setEnabled(bool on) {
            std::lock_guard<std::mutex> lk(qMtx);
            enabledFlag = on;
            if (!on) { q.clear(); }
        }
        bool enabled() const { return enabledFlag; }

        // playValid/ts/group/talker: what "Playing" shows (group: called group, or the called ISSI
        // of an individual call; talker: the signalled transmitting party, 0 = not signalled);
        // clear: the call is known to be unencrypted; csvPath: file for one line per
        // transmission (empty: none). A transmission belongs to a talker only by the signalled
        // ISSI; the group is kept for information.
        void update(double now, bool playValid, int ts, uint32_t group, bool individual, uint32_t talker, bool clear, const std::string& csvPath) {
            std::deque<Slot> in;
            {
                std::lock_guard<std::mutex> lk(qMtx);
                in.swap(q);
            }
            csv = csvPath;
            // One transmission = speech on one timeslot without a gap longer than the hang time
            // of "Playing", ended early only by a different talker. The group shown by "Playing"
            // can change within a transmission (the latest channel allocation on the timeslot may
            // be addressed to the talker's ISSI), so a change of the group does not cut it.
            if (active && (!playValid || ts != curTs || now - lastSlotT > HANG_S || (talker && curTalker && talker != curTalker))) { finish(); }
            if (!clear && playValid) { notRatedEnc = true; }
            else if (!playValid) { notRatedEnc = false; }
            for (const Slot& s : in) {
                if (!enabledFlag || !playValid || !clear || s.tn != ts) { continue; }
                if (!active) { begin(ts, group, talker); curIndividual = individual; }
                cur.feedSlot(s.pcm, s.bfi);
                lastSlotT = now;
                dirty = true;
            }
            if (active) {
                if (talker && !curTalker) { curTalker = talker; stats[talker].live = true; }
                // keep the group, not the talker's own ISSI
                if (group && group != curTalker && group != curGroup) { curGroup = group; curIndividual = individual; }
            }
            if (active && dirty && now - lastCalc >= RESULT_EVERY_S) {
                curResult = cur.result();
                lastCalc = now;
                dirty = false;
            }
        }

        void resetAll() {
            if (active) { active = false; cur.reset(); }
            stats.clear();
            selected = 0;
            curResult = TxResult();
        }
        void resetTalker(uint32_t issi) {
            stats.erase(issi);
            if (selected == issi) { selected = 0; }
        }

        bool isActive() const { return active; }
        int curTimeslot() const { return curTs; }
        uint32_t curGroupSsi() const { return curGroup; }
        bool curIsIndividual() const { return curIndividual; }
        uint32_t curTalkerIssi() const { return curTalker; }
        double curStart() const { return curT0; }
        const TxResult& current() const { return curResult; }
        bool encryptedNotRated() const { return notRatedEnc; }
        // live values (cheap): running P.56 level and the last frame
        double liveLevelDbov() const { return active ? cur.liveLevelDbov() : NAN; }
        double lastFrameDbov() const { return active ? cur.lastFrameDbov() : NAN; }

        const std::map<uint32_t, TalkerStats>& talkers() const { return stats; }
        // the last finished transmission (calibration wizard): counter, talker, result
        uint64_t finishedSeq() const { return finSeq; }
        uint32_t finishedTalker() const { return finTalker; }
        const TxResult& finishedResult() const { return finResult; }
        uint32_t selected = 0;   // talker of the "level per transmission" strip (0: current / last)
        uint32_t lastTalker = 0;

        // device types per ISSI (user entries)
        std::map<uint32_t, std::string> deviceOf;
        std::string device(uint32_t issi) const {
            auto it = deviceOf.find(issi);
            return it == deviceOf.end() ? std::string() : it->second;
        }

        static std::string csvHeader() {
            std::string h = "time;timeslot;gssi;issi;device;duration_s;speech_s;bad_frames_pct;level_dbm0;deviation_db;provisional;"
                            "peak_dbov;noise_dbov;snr_db;digital_silence_pct;onsets;hard_onsets;onset_overshoot_db;pause_rise_db;"
                            "level_spread_db;plosives_per_min;bass_db;treble_db";
            for (int j = 0; j < TxResult::NBANDS; j++) {
                char b[24];
                snprintf(b, sizeof(b), ui_text::T(";band_%.0f_hz"), THIRD_OCT_HZ[j]);
                h += b;
            }
            return h;
        }
        static std::string csvLine(time_t t, int ts, uint32_t gssi, uint32_t issi, const std::string& dev, const TxResult& r) {
            auto f = [](double v, const char* fmt) {
                if (std::isnan(v)) { return std::string(); }
                char b[32];
                snprintf(b, sizeof(b), fmt, v);
                return std::string(b);
            };
            std::string d = dev;
            for (char& c : d) { if (c == ';' || c == '\n' || c == '\r') { c = ' '; } }
            std::string s = isoLocalTime(t) + ";" + std::to_string(ts) + ";" + std::to_string(gssi) + ";" + std::to_string(issi) + ";" + d + ";"
                            + f(r.durationS, "%.2f") + ";" + f(r.speechS, "%.2f") + ";" + f(r.badFramePct, "%.1f") + ";"
                            + f(r.levelDbm0, "%.2f") + ";" + f(r.deviationDb, "%.2f") + ";" + (r.noSpeech ? "" : (r.levelNormative ? "0" : "1")) + ";"
                            + f(r.peakDbov, "%.1f") + ";" + f(r.noiseDbov, "%.1f") + ";" + f(r.snrDb, "%.1f") + ";" + f(r.digitalSilencePct, "%.0f") + ";"
                            + (r.noSpeech ? "" : std::to_string(r.onsets)) + ";" + (r.noSpeech ? "" : std::to_string(r.hardOnsets)) + ";"
                            + f(r.onsetOvershootDb, "%.1f") + ";" + f(r.pauseRiseDb, "%.1f") + ";" + f(r.levelSpreadDb, "%.1f") + ";"
                            + f(r.plosivesPerMin, "%.1f") + ";" + f(r.bassDevDb, "%.1f") + ";" + f(r.trebleDevDb, "%.1f");
            for (int j = 0; j < TxResult::NBANDS; j++) { s += ";" + f(r.bandDevDb[j], "%.1f"); }
            return s;
        }

    private:
        struct Slot { int16_t pcm[2 * TxAnalyzer::FRAME]; int16_t bfi[2]; int tn; };

        void begin(int ts, uint32_t group, uint32_t talker) {
            cur.reset();
            active = true;
            curTs = ts; curGroup = group; curTalker = talker;
            curT0 = (double)time(nullptr);
            lastSlotT = 0;
            curResult = TxResult();
            lastCalc = -1e9;
            if (talker) { stats[talker].live = true; }
        }

        void finish() {
            TxResult r = cur.result();
            active = false;
            curResult = r;
            uint32_t k = curTalker;
            TalkerStats& s = stats[k];
            s.issi = k;
            s.live = false;
            s.lastGroup = curGroup;
            s.lastIndividual = curIndividual;
            s.ptt++;
            s.last = time(nullptr);
            s.lastResult = r;
            s.hasLast = true;
            if (!r.noSpeech && !std::isnan(r.levelDbm0)) {
                s.speechS += r.speechS;
                s.energy += r.speechS * std::pow(10.0, r.levelDbm0 / 10.0);
                if (!std::isnan(r.trebleDevDb)) { s.trebleW += r.speechS * r.trebleDevDb; s.trebleS += r.speechS; }
                if (!std::isnan(r.digitalSilencePct)) { s.digsilW += r.speechS * r.digitalSilencePct; s.digsilS += r.speechS; }
                s.hardOnsets += r.hardOnsets;
                s.onsets += r.onsets;
                s.recent.push_back({ r.levelDbm0, r.speechS });
                while ((int)s.recent.size() > RECENT) { s.recent.pop_front(); }
                s.lastRated = r;
                s.lastRatedAt = s.last;
            }
            lastTalker = k;
            finSeq++;
            finTalker = k;
            finResult = r;
            if (!csv.empty()) { writeCsv(r, k); }
            cur.reset();
        }

        void writeCsv(const TxResult& r, uint32_t issi) {
            if (r.durationS <= 0.0) { return; }
            FILE* f = fopen(csv.c_str(), "rb");
            bool fresh = f == nullptr;
            if (f) { fclose(f); }
            f = fopen(csv.c_str(), "ab");
            if (!f) { return; }
            if (fresh) { fprintf(f, "%s\n", csvHeader().c_str()); }
            fprintf(f, "%s\n", csvLine((time_t)curT0, curTs, curGroup, issi, device(issi), r).c_str());
            fclose(f);
        }

        std::mutex qMtx;
        std::deque<Slot> q;
        bool enabledFlag = true;
        TxAnalyzer cur;
        bool active = false, dirty = false, notRatedEnc = false, curIndividual = false;
        int curTs = 0;
        uint32_t curGroup = 0, curTalker = 0;
        double curT0 = 0, lastCalc = -1e9, lastSlotT = 0;
        TxResult curResult;
        std::map<uint32_t, TalkerStats> stats;
        std::string csv;
        uint64_t finSeq = 0;
        uint32_t finTalker = 0;
        TxResult finResult;
    };

}
