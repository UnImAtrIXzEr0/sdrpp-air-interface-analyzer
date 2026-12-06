// Test of the audio recording with the drive (voice_recorder.h): one WAV file
// per drive, pauses shortened to 0.5 s, lost bursts filled with their real
// length, frame 18 no gap, calls and transmissions (CSV) split by group,
// talker and gaps, GSSI filter, WAV header kept up to date.
//
// Speech slots are fed like the decoder does: 480 samples (2 x 30 ms) per TDMA
// frame 1..17 of the timeslot, frame 18 carries no traffic.
//
// Build and run (from the repository root; test_analyzer.py does this):
//   D=decoder_modules/ch_tetra_demodulator/src
//   g++ -std=c++17 -pthread -I$D e2e/gen/test_voice_recorder.cpp -o test_voice_recorder
//   ./test_voice_recorder <work dir> [real speech WAV, 8 kHz 16 bit mono]
// With a speech WAV its samples are fed instead of the test tone, and the
// recording must contain them bit-exact.

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "voice_recorder.h"

static int failures = 0;
#define CHECK(cond, what)                                                   \
    do {                                                                    \
        if (!(cond)) { printf("FAIL: %s (line %d)\n", what, __LINE__); failures++; } \
        else { printf("ok:   %s\n", what); }                               \
    } while (0)

static std::mutex ownMtx;
static std::map<int, VoiceRecorder::Owner> owners;
static void setOwner(int ts, uint32_t ssi, bool group, uint32_t talker) {
    std::lock_guard<std::mutex> l(ownMtx);
    owners[ts] = { ssi, group, talker };
}

// source of the speech samples: test tone or a real speech recording
static std::vector<int16_t> speech;
static size_t speechPos = 0;
static std::vector<int16_t> fed;   // everything fed, in order (for the bit-exact check)
static std::vector<int16_t> nextSlot() {
    std::vector<int16_t> s(480);
    for (int i = 0; i < 480; i++) {
        if (!speech.empty()) { s[i] = speech[speechPos % speech.size()]; }
        else { s[i] = (int16_t)(1000 + (speechPos % 97)); }   // never 0: silence is told apart
        speechPos++;
    }
    return s;
}

// TDMA position (multiframe 1..60, frame 1..18), advanced frame by frame
struct Clock {
    int mn = 1, fn = 1;
    void step(int frames = 1) {
        for (int i = 0; i < frames; i++) {
            if (++fn > 18) { fn = 1; if (++mn > 60) { mn = 1; } }
        }
    }
};

struct Feeder {
    VoiceRecorder& r;
    Clock c;
    int ts = 2;
    size_t slots = 0;
    // speech for 'n' traffic frames (frame 18 is skipped like on air)
    void talk(int n, VoiceRecorder::Quality q = VoiceRecorder::Q_OK) {
        for (int i = 0; i < n; i++) {
            if (c.fn == 18) { c.step(); }
            std::vector<int16_t> s = nextSlot();
            fed.insert(fed.end(), s.begin(), s.end());
            r.push(ts, c.mn, c.fn, s.data(), (int)s.size(), q);
            slots++;
            c.step();
        }
        settle();
    }
    // no speech for 'sec' seconds (in TDMA frames)
    void quiet(double sec) { c.step((int)(sec / VoiceRecorder::FRAME_S + 0.5)); }
    void settle() {
        for (int i = 0; i < 2000 && r.pending(); i++) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
    }
};

static std::vector<int16_t> readWav(const std::string& p, uint32_t& riff, uint32_t& data) {
    std::vector<int16_t> v;
    FILE* f = fopen(p.c_str(), "rb");
    if (!f) { return v; }
    uint8_t h[44];
    if (fread(h, 1, 44, f) != 44) { fclose(f); return v; }
    riff = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
    data = h[40] | (h[41] << 8) | (h[42] << 16) | ((uint32_t)h[43] << 24);
    int16_t s;
    while (fread(&s, 2, 1, f) == 1) { v.push_back(s); }
    fclose(f);
    return v;
}

static std::vector<std::vector<std::string>> readCsv(const std::string& p) {
    std::vector<std::vector<std::string>> rows;
    std::ifstream in(p);
    std::string line;
    while (std::getline(in, line)) {
        std::vector<std::string> f;
        std::stringstream ss(line);
        std::string x;
        while (std::getline(ss, x, ';')) { f.push_back(x); }
        if (!line.empty() && line.back() == ';') { f.push_back(""); }
        rows.push_back(f);
    }
    return rows;
}

// speech of the 16-bit WAV (canonical or with extra chunks), mono 8 kHz expected
static std::vector<int16_t> loadSpeech(const std::string& p) {
    std::vector<int16_t> v;
    std::ifstream in(p, std::ios::binary);
    std::vector<char> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t i = 12;
    while (i + 8 <= b.size()) {
        uint32_t n = (uint8_t)b[i + 4] | ((uint8_t)b[i + 5] << 8) | ((uint8_t)b[i + 6] << 16) | ((uint32_t)(uint8_t)b[i + 7] << 24);
        if (memcmp(&b[i], "data", 4) == 0) {
            for (size_t k = i + 8; k + 1 < b.size() && k < i + 8 + n; k += 2) { v.push_back((int16_t)((uint8_t)b[k] | ((uint8_t)b[k + 1] << 8))); }
            break;
        }
        i += 8 + n + (n & 1);
    }
    return v;
}

int main(int argc, char** argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    if (argc > 2) {
        speech = loadSpeech(argv[2]);
        printf("speech: %zu samples (%.1f s) from %s\n", speech.size(), speech.size() / 8000.0, argv[2]);
        if (speech.empty()) { printf("FAIL: no speech in %s\n", argv[2]); return 1; }
    }
    std::string base = dir + "/tetra_20261130_120000";
    const uint32_t G1 = 26267, G2 = 26200, A = 2620598, B = 2632609;
    const int SLOT = 480, PAUSE = 4000;

    VoiceRecorder r;
    r.setOwnerSource([](int ts) { std::lock_guard<std::mutex> l(ownMtx); return owners[ts]; });
    r.setContextSource([]() {
        VoiceRecorder::Context c;
        c.fix = true; c.lat = 50.1; c.lon = 8.6; c.levelValid = true; c.levelDbfs = -60.0f; c.calibrated = true; c.levelDbm = -80.0f;
        return c;
    });
    std::string err;
    CHECK(r.start(base, err), "start: WAV and CSV created");
    Feeder f { r, {} };

    // call 1, group G1: A talks 2 s with 3 lost bursts, short gap (1 s), A again, then B
    setOwner(2, G1, true, A);
    f.talk(20);
    f.c.step(3);                                  // 3 lost speech slots: filled with 3 x 480 samples of silence
    f.talk(14, VoiceRecorder::Q_CRC);
    f.quiet(1.0);                                 // 1 s pause inside the transmission hang time: 0.5 s
    f.talk(10);
    setOwner(2, G1, true, B);                     // talker change: new transmission after 0.5 s
    f.quiet(0.2);
    f.talk(17);
    f.quiet(4.0);                                 // pause > 2 s: new transmission, 0.5 s
    setOwner(2, G1, true, A);
    f.talk(8);
    // another group on timeslot 3 while G1 is quiet: new call (no filter yet)
    f.ts = 3;
    setOwner(3, G2, true, 0);
    f.quiet(1.0);
    f.talk(5, VoiceRecorder::Q_STOLEN);
    // filter G1 only: a call of G2 is not recorded at all
    r.setFilter({ G1 });
    f.quiet(3.0);
    size_t fedBefore = fed.size();
    f.talk(12);
    fed.resize(fedBefore);                        // not in the recording
    // back to G1 after 15 s: new call
    f.ts = 2;
    f.quiet(15.0);
    f.talk(6);
    // a pause of 40 s on the wall clock is not needed: the frame number alone decides
    r.stop();
    CHECK(!r.active(), "stopped");

    VoiceRecorder::Status st = r.status();
    uint32_t riff = 0, data = 0;
    std::vector<int16_t> w = readWav(base + "_audio.wav", riff, data);
    // expected: speech 20+14+10+17+8+5+6 = 80 slots, 3 lost slots, pauses: 1 s (A), talker change,
    // 4 s, new call G2, new call G1 = 5 x 0.5 s
    size_t expect = 80 * SLOT + 3 * SLOT + 5 * PAUSE;
    printf("WAV: %zu samples (expected %zu), header data %u, riff %u\n", w.size(), expect, data, riff);
    CHECK(w.size() == expect, "WAV length: speech + lost bursts + 5 pauses of 0.5 s");
    CHECK(data == w.size() * 2 && riff == data + 36, "WAV header sizes match the data");
    CHECK(st.calls == 3, "3 calls (G1, G2, G1 again)");

    // the speech in the file equals what was fed, bit-exact, with the silences in between
    std::vector<int16_t> nz;
    for (int16_t s : w) { if (s != 0 || speech.size()) { nz.push_back(s); } }
    if (speech.empty()) { CHECK(nz == fed, "test tone in the file bit-exact (silence removed)"); }
    {
        // known layout: 20 slots, 3 x 480 silence, 14 slots, 4000 silence, ...
        std::vector<int16_t> e;
        size_t p = 0;
        auto sp = [&](int slots) { e.insert(e.end(), fed.begin() + p, fed.begin() + p + slots * SLOT); p += slots * SLOT; };
        auto z = [&](size_t n) { e.insert(e.end(), n, 0); };
        sp(20); z(3 * SLOT); sp(14); z(PAUSE); sp(10); z(PAUSE); sp(17); z(PAUSE); sp(8); z(PAUSE); sp(5); z(PAUSE); sp(6);
        CHECK(e == w, "file layout: speech bit-exact, lost bursts and pauses as silence");
    }

    auto csv = readCsv(base + "_audio.csv");
    CHECK(csv.size() == 1 + 5, "CSV: header + 5 transmissions");
    if (csv.size() == 6) {
        auto& h = csv[0];
        auto c = [&](int row, const char* n) {
            for (size_t i = 0; i < h.size(); i++) { if (h[i] == n) { return i < csv[row].size() ? csv[row][i] : std::string("?"); } }
            return std::string("?");
        };
        CHECK(c(1, "offset_s") == "0.00" && c(1, "talker") == std::to_string(A) && c(1, "call") == "1", "1st: A from 0 s, call 1");
        // 1st transmission: 20 + 3 lost + 14 slots, 0.5 s pause, 10 slots = 47 x 0.06 + 0.5 = 3.32 s
        CHECK(c(1, "duration_s") == "3.32", "1st: duration incl. lost bursts and the shortened pause");
        CHECK(c(1, "slots_ok") == "30" && c(1, "slots_crc_error") == "14" && c(1, "crc_error_pct") == "31.8", "1st: 30 OK, 14 CRC error, 31.8 %");
        CHECK(c(2, "talker") == std::to_string(B) && c(2, "offset_s") == "3.82", "2nd: B after 0.5 s pause");
        CHECK(c(3, "talker") == std::to_string(A) && c(3, "call") == "1", "3rd: A again, same call");
        CHECK(c(4, "ssi") == std::to_string(G2) && c(4, "call") == "2" && c(4, "ts") == "3" && c(4, "slots_stolen") == "5" && c(4, "crc_error_pct") == "",
              "4th: G2 on TS 3, call 2, stolen slots only");
        CHECK(c(5, "ssi") == std::to_string(G1) && c(5, "call") == "3" && c(5, "is_group") == "1", "5th: G1 again, call 3");
        CHECK(c(5, "lat") == "50.100000" && c(5, "lon") == "8.600000" && c(5, "level_dbm") == "-80.0" && c(5, "level_dbfs") == "-60.0", "position and level");
    }

    // second drive: a new start writes new files, the WAV is valid while recording
    std::string base2 = dir + "/tetra_20261130_130000";
    CHECK(r.start(base2, err), "second drive started");
    r.setFilter({});
    setOwner(2, G1, true, A);
    Feeder f2 { r, {} };
    f2.talk(40);
    std::this_thread::sleep_for(std::chrono::milliseconds(2600));   // header update after 2 s (idle)
    w = readWav(base2 + "_audio.wav", riff, data);
    CHECK(data == 40 * SLOT * 2, "header up to date while the drive runs (crash safe)");
    r.stop();

    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
