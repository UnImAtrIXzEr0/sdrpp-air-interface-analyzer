#pragma once
// Audio recording during a drive test (optional, off by default).
//
// Records the decoded speech that comes out of the ETSI codec (8 kHz, 16 bit,
// mono, bit-exact - volume, mute and the audio sink have no influence) into
// one WAV file per drive (CSV log), next to the log: <log>_audio.wav, and one
// line per transmission (one PTT) into <log>_audio.csv with its position in
// the WAV file, the call, the talker, the position on the map and the share
// of speech slots with CRC error.
//
// Only one call at a time can be recorded: the ETSI codec has one state, so
// only the timeslot selected by "Listen to" is decoded (lower MAC,
// voice_slot_selected). With a GSSI filter only those groups are recorded.
//
// Pauses: a gap without speech of more than PAUSE_S (also between two calls)
// is written as exactly PAUSE_S of silence, so the drive plays as a fluent
// conversation. Shorter gaps (lost bursts) are filled with silence of their
// real length. A call (column "call" of the CSV) ends after CALL_GAP_S without
// speech or when another group / station speaks.
//
// Timing comes from the TDMA frame number of each speech slot, not from the
// wall clock: the decoder works on blocks of samples, so the wall-clock time
// of the callbacks jitters. The wall clock only resolves gaps longer than
// one multiframe cycle (60 multiframes = 61.2 s).
//
// The DSP thread only copies the samples into a bounded queue; a writer
// thread does all file work, so a slow disk costs audio, never bursts.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "iso_time.h"

class VoiceRecorder {
public:
    static constexpr int RATE = 8000;
    static constexpr double PAUSE_S = 0.5;       // pauses are shortened to this
    static constexpr double PTT_GAP_S = 2.0;     // hang time: same as "Listen to" (one transmission)
    static constexpr double CALL_GAP_S = 10.0;   // same as "Listen to" (one call)
    static constexpr uint64_t MAX_SAMPLES = 2000000000ull;   // WAV: 32-bit sizes (4 GB = 74 h)
    static constexpr double FRAME_S = 0.17 / 3.0;          // TDMA frame: 4 slots of 85/6 ms = 56.67 ms
    static constexpr int FRAMES_CYCLE = 18 * 60;           // frame number wraps after one hyperframe (61.2 s)
    static constexpr size_t MAX_QUEUE = 1200;              // speech slots (60 ms each): about 70 s

    // caller of the call on a timeslot: group (GSSI) or station, talker if known
    struct Owner { uint32_t ssi = 0; bool group = false; uint32_t talker = 0; };
    // position and level at the start of a transmission
    struct Context {
        bool fix = false;
        double lat = 0.0, lon = 0.0;
        bool levelValid = false;
        float levelDbfs = 0.0f;
        bool calibrated = false;
        float levelDbm = 0.0f;
    };
    // quality of one speech slot as it went through the codec
    enum Quality { Q_OK = 0, Q_CRC = 1, Q_STOLEN = 2 };

    struct Status {
        bool active = false;
        std::string file;            // <log>_audio.wav
        bool inCall = false;         // speech in the last CALL_GAP_S
        uint32_t calls = 0;
        uint32_t ptts = 0;           // transmissions (lines in the CSV)
        double seconds = 0.0;        // audio written (incl. the shortened pauses)
        uint64_t droppedSlots = 0;   // speech slots lost because the writer was too slow
        std::string error;
    };

    ~VoiceRecorder() { stop(); }

    void setOwnerSource(std::function<Owner(int ts)> f) { std::lock_guard<std::mutex> l(cfgMtx); ownerFn = f; }
    void setContextSource(std::function<Context()> f) { std::lock_guard<std::mutex> l(cfgMtx); ctxFn = f; }
    // groups to record (empty = every call that goes through the codec)
    void setFilter(const std::vector<uint32_t>& gssis) { std::lock_guard<std::mutex> l(cfgMtx); filter = gssis; }
    std::vector<uint32_t> getFilter() { std::lock_guard<std::mutex> l(cfgMtx); return filter; }

    // base = path of the CSV log without ".csv"
    bool start(const std::string& base, std::string& err) {
        stop();
        std::string wavPath = base + "_audio.wav";
        FILE* w = fopen(wavPath.c_str(), "wb");
        if (!w) { err = "Cannot write " + wavPath; setError(err); return false; }
        FILE* f = fopen((base + "_audio.csv").c_str(), "w");
        if (!f) { fclose(w); err = "Cannot write " + base + "_audio.csv"; setError(err); return false; }
        fprintf(f, "time;offset_s;duration_s;call;ts;ssi;is_group;talker;slots_ok;slots_crc_error;slots_stolen;"
                   "crc_error_pct;level_dbfs;level_dbm;lat;lon\n");
        fflush(f);
        {
            std::lock_guard<std::mutex> l(stMtx);
            st = Status();
            st.active = true;
            st.file = wavPath;
        }
        csv = f;
        wav = w;
        samples = 0;
        samplesInHeader = 0;
        full = false;
        writeHeader(0);
        lastHeader = std::chrono::steady_clock::now();
        cur = Call();
        ptt = Ptt();
        {
            std::lock_guard<std::mutex> l(qMtx);
            queue.clear();
            stopReq = false;
        }
        running = true;
        worker = std::thread(&VoiceRecorder::run, this);
        return true;
    }

    void stop() {
        if (!running) { return; }
        {
            std::lock_guard<std::mutex> l(qMtx);
            stopReq = true;
        }
        qCv.notify_all();
        if (worker.joinable()) { worker.join(); }
        running = false;
        std::lock_guard<std::mutex> l(stMtx);
        st.active = false;
        st.inCall = false;
    }

    bool active() { return running.load(); }

    Status status() { std::lock_guard<std::mutex> l(stMtx); return st; }
    // speech slots not handled yet by the writer (tests)
    size_t pending() { std::lock_guard<std::mutex> l(qMtx); return queue.size() + (busy ? 1 : 0); }

    // DSP thread: one speech slot (normally 480 samples = 2 x 30 ms) of timeslot tn
    // in TDMA frame fn (1..18) of multiframe mn (1..60)
    void push(int tn, int mn, int fn, const int16_t* data, int count, Quality q) {
        if (!running.load(std::memory_order_relaxed) || count <= 0) { return; }
        Block b;
        b.tn = tn;
        b.frame = ((mn - 1 + 60) % 60) * 18 + ((fn - 1 + 18) % 18);
        b.mono = std::chrono::steady_clock::now();
        b.wall = time(nullptr);
        b.q = q;
        b.pcm.assign(data, data + count);
        {
            std::lock_guard<std::mutex> l(qMtx);
            if (queue.size() >= MAX_QUEUE) {
                queue.pop_front();
                std::lock_guard<std::mutex> s(stMtx);
                st.droppedSlots++;
            }
            queue.push_back(std::move(b));
        }
        qCv.notify_one();
    }

private:
    struct Block {
        int tn = 0;
        int frame = 0;                                   // 0 .. FRAMES_CYCLE-1
        std::chrono::steady_clock::time_point mono;
        time_t wall = 0;
        Quality q = Q_OK;
        std::vector<int16_t> pcm;
    };
    struct Call {
        bool on = false;
        uint32_t n = 0;                                  // number of the call in this drive (1, 2, ...)
        uint32_t ssi = 0;
        bool group = false;
        int tn = 0;
        int lastFrame = 0;                               // last written speech slot
        std::chrono::steady_clock::time_point lastMono;
    };
    struct Ptt {
        bool open = false;
        time_t start = 0;
        uint64_t offset = 0;                             // first sample in the file
        uint64_t samples = 0;
        uint32_t talker = 0;
        uint32_t nOk = 0, nCrc = 0, nStolen = 0;
        Context ctx;
    };

    void setError(const std::string& e) { std::lock_guard<std::mutex> l(stMtx); st.error = e; }

    void run() {
        while (true) {
            Block b;
            bool have = false, quit = false;
            {
                std::unique_lock<std::mutex> l(qMtx);
                qCv.wait_for(l, std::chrono::milliseconds(500), [&] { return stopReq || !queue.empty(); });
                if (!queue.empty()) { b = std::move(queue.front()); queue.pop_front(); have = true; busy = true; }
                else if (stopReq) { quit = true; }
            }
            if (quit) { break; }
            if (have) {
                handle(b);
                std::lock_guard<std::mutex> l(qMtx);
                busy = false;
            }
            else { idle(); }
        }
        endCall();
        if (wav) { updateHeader(); fclose(wav); wav = nullptr; }
        if (csv) { fclose(csv); csv = nullptr; }
    }

    // seconds between the end of the last written slot and the start of this one
    // (0 for the next speech slot of an ongoing transmission)
    double gapS(const Block& b) {
        double wall = std::chrono::duration<double>(b.mono - cur.lastMono).count();
        if (wall > 30.0) { return wall; }
        int d = (b.frame - cur.lastFrame + FRAMES_CYCLE) % FRAMES_CYCLE;
        // frame 18 carries no traffic (control frame), its speech is spread over
        // frames 1..17: a step over frame 18 is no gap
        int missing = 0;
        for (int i = 1; i < d; i++) { if ((cur.lastFrame + i) % 18 != 17) { missing++; } }
        return missing * FRAME_S * 18.0 / 17.0;
    }

    void handle(const Block& b) {
        Owner o;
        Context c;
        std::vector<uint32_t> flt;
        {
            std::lock_guard<std::mutex> l(cfgMtx);
            if (ownerFn) { o = ownerFn(b.tn); }
            flt = filter;
        }
        if (!flt.empty()) {
            bool match = o.group && std::find(flt.begin(), flt.end(), o.ssi) != flt.end();
            if (!match) { return; }
        }
        if (full || !wav) { return; }
        double gap = cur.on ? gapS(b) : 0.0;
        // unknown owner (allocation not seen yet): stays with the call of this timeslot
        bool other = cur.on && ((o.ssi != 0 && (o.ssi != cur.ssi || o.group != cur.group)) || (o.ssi == 0 && b.tn != cur.tn));
        if (!cur.on || other || gap > CALL_GAP_S) {
            endCall();
            beginCall(b, o);
            gap = samples ? PAUSE_S : 0.0;   // pause to the previous call; none at the start of the file
        }
        bool talkerChange = ptt.open && o.talker && ptt.talker && o.talker != ptt.talker;
        if (ptt.open && (gap > PTT_GAP_S || talkerChange)) { endPtt(); }
        if (!ptt.open && samples && gap < PAUSE_S) { gap = PAUSE_S; }   // a new transmission always after a pause
        // pause: shortened to PAUSE_S, lost bursts: filled with their real length
        if (gap > 0.0) { writeSilence(gap > PAUSE_S ? PAUSE_S : gap); }
        if (!ptt.open) {
            ptt = Ptt();
            ptt.open = true;
            ptt.start = b.wall;
            ptt.offset = samples;
            std::lock_guard<std::mutex> l(cfgMtx);
            if (ctxFn) { ptt.ctx = ctxFn(); }
        }
        if (!ptt.talker && o.talker) { ptt.talker = o.talker; }
        if (b.q == Q_OK) { ptt.nOk++; } else if (b.q == Q_CRC) { ptt.nCrc++; } else { ptt.nStolen++; }
        writePcm(b.pcm.data(), b.pcm.size());
        ptt.samples = samples - ptt.offset;
        cur.lastFrame = b.frame;
        cur.lastMono = b.mono;
        if (std::chrono::steady_clock::now() - lastHeader > std::chrono::seconds(2)) { updateHeader(); }
        if (samples >= MAX_SAMPLES) {
            endCall();
            full = true;
            setError("Audio recording stopped at the 4 GB limit of a WAV file");
        }
    }

    // no speech slot for a while: close the transmission / call (wall clock)
    void idle() {
        if (samples != samplesInHeader) { updateHeader(); }
        if (!cur.on) { return; }
        double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - cur.lastMono).count();
        if (ptt.open && s > PTT_GAP_S + 1.0) { endPtt(); }
        if (s > CALL_GAP_S + 1.0) { endCall(); }
    }

    void beginCall(const Block& b, const Owner& o) {
        uint32_t n = cur.n + 1;
        cur = Call();
        cur.on = true;
        cur.n = n;
        cur.ssi = o.ssi;
        cur.group = o.group;
        cur.tn = b.tn;
        std::lock_guard<std::mutex> l(stMtx);
        st.calls = n;
        st.inCall = true;
    }

    void endCall() {
        if (ptt.open) { endPtt(); }
        cur.on = false;
        std::lock_guard<std::mutex> l(stMtx);
        st.inCall = false;
    }

    void endPtt() {
        ptt.open = false;
        if (!csv || ptt.samples == 0) { return; }
        uint32_t n = ptt.nOk + ptt.nCrc;
        char crc[16] = "";
        if (n) { snprintf(crc, sizeof(crc), "%.1f", 100.0 * ptt.nCrc / n); }
        char lvl[48] = ";";
        if (ptt.ctx.levelValid) {
            if (ptt.ctx.calibrated) { snprintf(lvl, sizeof(lvl), "%.1f;%.1f", ptt.ctx.levelDbfs, ptt.ctx.levelDbm); }
            else { snprintf(lvl, sizeof(lvl), "%.1f;", ptt.ctx.levelDbfs); }
        }
        char pos[48] = ";";
        if (ptt.ctx.fix) { snprintf(pos, sizeof(pos), "%.6f;%.6f", ptt.ctx.lat, ptt.ctx.lon); }
        fprintf(csv, "%s;%.2f;%.2f;%u;%d;%u;%d;%u;%u;%u;%u;%s;%s;%s\n",
                isoLocalTime(ptt.start).c_str(), (double)ptt.offset / RATE, (double)ptt.samples / RATE,
                cur.n, cur.tn, cur.ssi, cur.group ? 1 : 0, ptt.talker,
                ptt.nOk, ptt.nCrc, ptt.nStolen, crc, lvl, pos);
        fflush(csv);
        std::lock_guard<std::mutex> l(stMtx);
        st.ptts++;
    }

    void writePcm(const int16_t* d, size_t n) {
        // WAV is little endian; every target of this program is little endian
        fwrite(d, sizeof(int16_t), n, wav);
        samples += n;
        std::lock_guard<std::mutex> l(stMtx);
        st.seconds += (double)n / RATE;
    }

    void writeSilence(double s) {
        size_t n = (size_t)(s * RATE + 0.5);
        std::vector<int16_t> z(n, 0);
        writePcm(z.data(), n);
    }

    static void put32(uint8_t* p, uint32_t v) { p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff; }
    static void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }

    // canonical 44-byte header: PCM, mono, 8 kHz, 16 bit
    void writeHeader(uint64_t n) {
        uint32_t data = (uint32_t)(std::min)(n * 2, (uint64_t)0xffffffffull - 36);
        uint8_t h[44];
        memcpy(h, "RIFF", 4); put32(h + 4, 36 + data); memcpy(h + 8, "WAVE", 4);
        memcpy(h + 12, "fmt ", 4); put32(h + 16, 16); put16(h + 20, 1); put16(h + 22, 1);
        put32(h + 24, RATE); put32(h + 28, RATE * 2); put16(h + 32, 2); put16(h + 34, 16);
        memcpy(h + 36, "data", 4); put32(h + 40, data);
        fwrite(h, 1, sizeof(h), wav);
    }

    // sizes in the header kept up to date, so a file stays readable after a crash
    void updateHeader() {
        if (!wav) { return; }
        fflush(wav);
        fseek(wav, 0, SEEK_SET);
        writeHeader(samples);
        fseek(wav, 0, SEEK_END);
        fflush(wav);
        samplesInHeader = samples;
        lastHeader = std::chrono::steady_clock::now();
    }

    std::mutex cfgMtx;
    std::function<Owner(int)> ownerFn;
    std::function<Context()> ctxFn;
    std::vector<uint32_t> filter;

    std::mutex qMtx;
    std::condition_variable qCv;
    std::deque<Block> queue;
    bool stopReq = false;
    bool busy = false;                                   // the writer works on a slot taken from the queue

    std::mutex stMtx;
    Status st;

    std::atomic<bool> running { false };
    std::thread worker;
    // writer thread only
    FILE* csv = nullptr;
    FILE* wav = nullptr;
    uint64_t samples = 0;                                // written to the WAV file
    uint64_t samplesInHeader = 0;
    bool full = false;                                   // 4 GB limit reached
    std::chrono::steady_clock::time_point lastHeader;
    Call cur;
    Ptt ptt;
};
