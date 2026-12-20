#pragma once
// M17 receiver in the program (operating mode "M17"): own subscription to the
// analysis tap at the VFO (144 kS/s), 4FSK receiver (m17_rx.h) and link layer
// (m17_link.h) in a worker thread, Codec 2 speech (3200 or 1600 bit/s) to the
// audio output of the decoder; transmissions and their values for the GUI.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
// Linux / macOS: <codec2/codec2.h> (the include directory of codec2 has a version.h that
// would shadow the program's); Windows build: headers directly in the include directory
#if __has_include(<codec2/codec2.h>)
#include <codec2/codec2.h>
#else
#include <codec2.h>
#endif
#include <gui/gui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "m17_link.h"

class TetraM17Receiver {
public:
    static constexpr double FS = m17::Receiver::FS_IN;   // 144 kS/s from the tap

    struct LogEntry {
        time_t start = 0, end = 0;
        m17::Transmission tx;
    };
    struct Snapshot {
        bool running = false;
        bool active = false;          // a transmission is being received now
        time_t lastFrame = 0;         // wall time of the last decoded frame
        m17::Transmission cur;        // current or last transmission
        bool hasCur = false;
        time_t curStart = 0;
        std::deque<LogEntry> log;     // finished transmissions, newest last
        int lsfOk = 0, streamFrames = 0;
        m17::ToneResult tone;         // last calibration tone (1.3)
        time_t toneT = 0;             // wall time of its last block
    };

    ~TetraM17Receiver() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    // decoded speech, 8 kHz 16 bit (called in the worker thread)
    void setAudioSink(std::function<void(const int16_t*, int)> f) { audio = std::move(f); }
    // speech output: off, or only transmissions with this channel access number (-1: all)
    void setVoice(bool on, int can) { voiceOn.store(on); canFilter.store(can); }
    bool isRunning() const { return running; }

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
            resetReq.store(true);   // retuned: the transmission on the old frequency is gone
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
    // eye diagram / histogram of the current or last transmission; false if unchanged since 'serial'
    bool getEye(m17::EyeData& out, uint64_t serial) {
        std::lock_guard<std::mutex> lck(resMtx);
        if (eyeSnap.serial == serial) { return false; }
        out = eyeSnap;
        return true;
    }
    // a frame decoded in the last 'sec' seconds
    bool recent(double sec) {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap.lastFrame != 0 && difftime(time(nullptr), snap.lastFrame) <= sec;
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
        worker = std::thread(&TetraM17Receiver::work, this);
        running = true;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraM17Receiver* _this = (TetraM17Receiver*)ctx;
        std::lock_guard<std::mutex> lck(_this->inMtx);
        // the worker takes the samples every 20 ms; more than 2 s backlog: drop (worker stalled)
        if (_this->in.size() > (size_t)(2.0 * FS)) { _this->gapReq.store(true); return; }
        // the source started again (file played from the start): not contiguous
        uint64_t br = sigpath::iqStreamBreaks.load();
        if (br != _this->breaksSeen) { _this->breaksSeen = br; _this->gapReq.store(true); _this->in.clear(); }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        m17::Receiver rx;
        m17::Link link;
        struct CODEC2* c32 = codec2_create(CODEC2_MODE_3200);
        struct CODEC2* c16 = codec2_create(CODEC2_MODE_1600);
        int16_t last[320] = {};
        int fade = 0;   // substitute frames since the last received one
        link.setVoice([&](const uint8_t* p, int rate) {
            int16_t s[320];
            if (p) {
                if (rate == 1600) { codec2_decode(c16, s, p); }
                else { codec2_decode(c32, s, p); codec2_decode(c32, s + 160, p + 8); }
                memcpy(last, s, sizeof(s));
                fade = 0;
            }
            else {
                // lost frame (3.2.4): the last frame faded out once, then silence;
                // substitute audio only goes to the loudspeaker
                fade++;
                float g = fade == 1 ? 0.5f : 0.0f;
                for (int i = 0; i < 320; i++) { s[i] = (int16_t)(last[i] * g * (1.0f - (float)i / 320.0f)); }
            }
            // filters of the settings page "M17": the display still shows every transmission
            const m17::Transmission& t = link.current();
            if (!voiceOn.load()) { return; }
            int can = canFilter.load();
            if (can >= 0 && (!t.lsfValid || t.lsf.can != can)) { return; }
            if (audio) { audio(s, 320); }
        });
        uint64_t eyeLinkSerial = ~(uint64_t)0;
        link.setEvents([&](const m17::Transmission& t, int kind) {
            std::lock_guard<std::mutex> lck(resMtx);
            time_t now = time(nullptr);
            if (kind == m17::Link::EV_LATE) {
                // results of a finished transmission that come later (end of transmission
                // marker, switching off): into its log entry
                for (auto it = snap.log.rbegin(); it != snap.log.rend(); ++it) {
                    if (it->tx.id == t.id) { it->tx = t; break; }
                }
                if (snap.hasCur && snap.cur.id == t.id && !snap.cur.active) { snap.cur = t; }
                return;
            }
            if (kind == m17::Link::EV_START) { snap.curStart = now; }
            snap.cur = t;
            snap.hasCur = true;
            snap.active = t.active;
            if (t.frames > 0 || kind != m17::Link::EV_UPDATE) { snap.lastFrame = now; }
            if (kind == m17::Link::EV_END) {
                // a transmission without a single decoded frame (LSF only) is kept as well
                LogEntry e;
                e.start = snap.curStart;
                e.end = now;
                e.tx = t;
                snap.log.push_back(e);
                while (snap.log.size() > 200) { snap.log.pop_front(); }
            }
            snap.lsfOk = link.lsfOk;
            snap.streamFrames = link.streamFrames;
            if (link.eye().serial != eyeLinkSerial) {
                eyeLinkSerial = link.eye().serial;
                uint64_t keep = eyeSnap.serial;
                eyeSnap = link.eye();
                eyeSnap.serial = keep + 1;
            }
        });
        m17::ToneMeter toneMeter;
        rx.setToneCallback([&](const m17::ToneBlock& b) {
            if (!toneMeter.add(b)) { return; }
            std::lock_guard<std::mutex> lck(resMtx);
            snap.tone = toneMeter.result();
            snap.toneT = time(nullptr);
        });
        rx.setCallback([&](const m17::RxFrame& f) { link.onFrame(f, rx); });
        rx.setRfCallback([&](uint64_t id, const m17::RfResult& r) { link.onRf(id, r); });
        std::vector<std::complex<float>> x;
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(20), [this] { return stopFlag; })) { break; }
            }
            if (resetReq.exchange(false) || gapReq.exchange(false)) { link.reset(); rx.reset(); }
            if (clearReq.exchange(false)) {
                std::lock_guard<std::mutex> lck(resMtx);
                snap.log.clear();
                if (!snap.active) { snap.hasCur = false; }
                snap.tone = m17::ToneResult();
                snap.toneT = 0;
                toneMeter.reset();
            }
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
            }
            if (!x.empty()) { rx.process(x.data(), (int)x.size()); }
        }
        link.reset();
        codec2_destroy(c32);
        codec2_destroy(c16);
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
    std::atomic<int> canFilter{ -1 };
    std::thread worker;
    Snapshot snap;
    m17::EyeData eyeSnap;
};
