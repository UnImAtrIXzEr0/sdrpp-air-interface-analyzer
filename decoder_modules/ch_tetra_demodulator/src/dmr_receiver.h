#pragma once
// DMR receiver in the program (operating mode "DMR"): own subscription to the analysis
// tap at the VFO (144 kS/s), receiver and evaluation (dmr_link.h) in a worker thread,
// speech decoded with mbelib to the audio output of the decoder; transmissions and
// transmitter values for the GUI.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <gui/gui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "dmr_link.h"
extern "C" {
#include <mbelib.h>
}

// one speech channel: vocoder frames of 72 bits (TS 102 361-1 figure 6.1) to 160 samples
class DmrVocoder {
public:
    DmrVocoder() { reset(); }
    void reset() { mbe_initMbeParms(&cur, &prev, &prevEnh); }
    // returns the bit errors in the code words of the frame (Golay (24,12) and (23,12))
    int decode(const uint8_t* bits, int16_t* pcm) {
        // interleaving within the frame: first bit of dibit i to c[W][X], second to c[Y][Z]
        static const int W[36] = { 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2 };
        static const int X[36] = { 23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2, 14, 1, 13, 0, 12, 10, 11, 9, 10, 8, 9, 7, 8, 6, 7, 5, 6, 4 };
        static const int Y[36] = { 0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3 };
        static const int Z[36] = { 5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9, 19, 8, 18, 7, 17, 6, 16, 5, 15, 4, 14, 3, 13, 2, 12, 1, 11, 0 };
        char fr[4][24] = {}, d[49] = {};
        for (int i = 0; i < 36; i++) {
            fr[W[i]][X[i]] = (char)bits[2 * i];
            fr[Y[i]][Z[i]] = (char)bits[2 * i + 1];
        }
        mbe_process_result res;
        mbe_initProcessResult(&res);
        short out[160] = {};
        mbe_processAmbe3600x2450Frame(out, &res, fr, d, &cur, &prev, &prevEnh);
        for (int i = 0; i < 160; i++) { pcm[i] = out[i]; }
        return res.total_errors;
    }

private:
    mbe_parms cur, prev, prevEnh;
};

class TetraDmrReceiver {
public:
    static constexpr double FS = dmr::Receiver::FS_IN;   // 144 kS/s from the tap

    struct LogEntry {
        time_t start = 0, end = 0;
        dmr::Transmission tx;
    };
    struct Call {                     // current or last transmission of a time slot
        bool valid = false;
        time_t start = 0;
        dmr::Transmission tx;
    };
    struct Snapshot {
        bool running = false;
        bool active = false;          // bursts are being received now
        time_t lastBurst = 0;
        Call call[3];                 // [0] slot not known (mobile station), [1], [2] time slots
        uint64_t playing = 0;         // id of the transmission played, 0: none
        std::deque<LogEntry> log;     // finished transmissions, newest last
        dmr::TxMeas m;                // transmitter measured last
        time_t mT = 0;
        dmr::ToneResult tone;         // last test tone
        time_t toneT = 0;
        // the newest transmission, active ones first
        const Call* newest() const {
            const Call* b = nullptr;
            for (const Call& c : call) { if (c.valid && (!b || (c.tx.active && !b->tx.active) || (c.tx.active == b->tx.active && c.tx.id > b->tx.id))) { b = &c; } }
            return b;
        }
    };

    ~TetraDmrReceiver() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    // decoded speech, 8 kHz 16 bit (called in the worker thread)
    void setAudioSink(std::function<void(const int16_t*, int)> f) { audio = std::move(f); }
    // speech output: off, or only of one time slot (0: the first one on the air)
    void setVoice(bool on, int slot) { voiceOn.store(on); slotFilter.store(slot); }

    void loop(bool enable, double freq) {
        bool sdr = gui::mainWindow.sdrIsRunning();
        double center = gui::waterfall.getCenterFrequency();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        double off = freq - center;
        if (!enable || !sdr || !(sr > 0) || std::fabs(off) > sr / 2.0 - 10000.0) { stop(); return; }
        if (!running) { start(off); }
        else if (std::fabs(off - curOffset) > 0.5) {
            curOffset = off;
            tap->setOffset(off);
            resetReq.store(true);   // retuned: the transmitter on the old frequency is gone
        }
    }
    void stop() {
        if (!running) { return; }
        {
            std::lock_guard<std::mutex> lck(cvMtx);
            stopFlag = true;
        }
        cv.notify_all();
        if (worker.joinable()) { worker.join(); }
        tap->unsubscribe(this);
        running = false;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = false;
        snap.active = false;
    }
    void clear() { clearReq.store(true); }
    Snapshot get() {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap;
    }
    bool getEye(fsk4::EyeData& out, uint64_t serial) {
        std::lock_guard<std::mutex> lck(resMtx);
        if (eyeSnap.serial == serial) { return false; }
        out = eyeSnap;
        return true;
    }
    bool recent(double sec) {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap.lastBurst != 0 && difftime(time(nullptr), snap.lastBurst) <= sec;
    }

private:
    void start(double off) {
        if (!tap) { return; }
        curOffset = off;
        {
            std::lock_guard<std::mutex> lck(inMtx);
            in.clear();
            breaksSeen = sigpath::iqStreamBreaks.load();
        }
        if (!tap->subscribe(this, true, handler, off)) { return; }
        {
            std::lock_guard<std::mutex> lck(cvMtx);
            stopFlag = false;
        }
        resetReq.store(true);
        worker = std::thread(&TetraDmrReceiver::work, this);
        running = true;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraDmrReceiver* _this = (TetraDmrReceiver*)ctx;
        std::lock_guard<std::mutex> lck(_this->inMtx);
        // more than 2 s backlog: drop (worker stalled)
        if (_this->in.size() > (size_t)(2.0 * FS)) { _this->gapReq.store(true); return; }
        // the source started again (file played from the start): not contiguous
        uint64_t br = sigpath::iqStreamBreaks.load();
        if (br != _this->breaksSeen) { _this->breaksSeen = br; _this->gapReq.store(true); _this->in.clear(); }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        dmr::Link link;
        std::map<uint64_t, DmrVocoder> voc;   // per transmission: both slots at the same time
        uint64_t playing = 0;
        link.setVoice([&](const dmr::Transmission& t, const uint8_t* bits, bool play) {
            DmrVocoder& v = voc[t.id];
            int16_t s[480];
            int e = 0;
            for (int f = 0; f < 3; f++) { e += v.decode(bits + 72 * f, s + 160 * f); }
            const int sf = slotFilter.load();
            const bool want = play && voiceOn.load() && (sf == 0 || t.slot == 0 || t.slot == sf);
            if (!want) { if (playing == t.id) { playing = 0; } return e; }
            // one output: the transmission that came first is played to its end
            if (playing == 0) { playing = t.id; }
            if (playing == t.id && audio) { audio(s, 480); }
            return e;
        });
        link.setEvents([&](const dmr::Transmission& t, int kind) {
            std::lock_guard<std::mutex> lck(resMtx);
            const time_t now = time(nullptr);
            if (kind == dmr::Link::EV_START) { starts[t.id] = now; }
            else {
                Call& c = snap.call[std::clamp(t.slot, 0, 2)];
                c.valid = true;
                c.start = starts[t.id];
                c.tx = t;
                snap.lastBurst = now;
            }
            if (kind == dmr::Link::EV_END) {
                // a transmission may have started before its slot was known
                for (Call& c : snap.call) { if (c.valid && c.tx.id == t.id) { c.tx.active = false; } }
                LogEntry e;
                e.start = starts[t.id];
                e.end = now;
                e.tx = t;
                e.tx.meas.trace.clear();
                snap.log.push_back(std::move(e));
                while (snap.log.size() > 200) { snap.log.pop_front(); }
                starts.erase(t.id);
                voc.erase(t.id);
                if (playing == t.id) { playing = 0; }
            }
        });
        link.setTone([&](const dmr::ToneResult& t) {
            std::lock_guard<std::mutex> lck(resMtx);
            snap.tone = t;
            snap.toneT = time(nullptr);
        });
        uint64_t eyeSerial = ~(uint64_t)0;
        const void* eyeOf = nullptr;
        std::vector<std::complex<float>> x;
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(20), [this] { return stopFlag; })) { break; }
            }
            if (resetReq.exchange(false) || gapReq.exchange(false)) { link.reset(); }
            if (clearReq.exchange(false)) {
                link.restart();
                std::lock_guard<std::mutex> lck(resMtx);
                snap.log.clear();
                for (Call& c : snap.call) { if (!c.tx.active) { c = Call(); } }
                snap.m = dmr::TxMeas();
                snap.mT = 0;
                snap.tone = dmr::ToneResult();
                snap.toneT = 0;
            }
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
            }
            if (x.empty()) { continue; }
            link.process(x.data(), (int)x.size());
            std::lock_guard<std::mutex> lck(resMtx);
            snap.active = link.active();
            snap.playing = playing;
            if (link.active()) { snap.lastBurst = time(nullptr); }
            // values and eye diagram once per block; the last ones stay after the end
            const fsk4::EyeData* e = link.eye();
            if (e && (e != eyeOf || e->serial != eyeSerial)) {
                eyeOf = e;
                eyeSerial = e->serial;
                const uint64_t keep = eyeSnap.serial;
                eyeSnap = *e;
                eyeSnap.serial = keep + 1;
                snap.m = link.measured();
                snap.mT = time(nullptr);
            }
        }
        link.reset();
    }

    TetraAnalysisTap* tap = nullptr;
    std::function<void(const int16_t*, int)> audio;
    bool running = false;
    double curOffset = 0.0;
    std::mutex inMtx, cvMtx, resMtx;
    std::condition_variable cv;
    bool stopFlag = false;
    std::vector<std::complex<float>> in;
    uint64_t breaksSeen = 0;
    std::atomic<bool> resetReq{ false }, gapReq{ false }, clearReq{ false };
    std::atomic<bool> voiceOn{ true };
    std::atomic<int> slotFilter{ 0 };
    std::thread worker;
    std::map<uint64_t, time_t> starts;
    Snapshot snap;
    fsk4::EyeData eyeSnap;
};
