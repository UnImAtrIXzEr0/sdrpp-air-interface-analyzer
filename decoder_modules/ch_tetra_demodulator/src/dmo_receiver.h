#pragma once
// TETRA direct mode (DMO) receiver in the program: own subscription to the
// analysis tap at the TETRA VFO (144 kS/s, DSP only), burst receiver
// (dmo_rx.h) and DM-MAC (dmo_mac.h) in a worker thread. Speech slots go to
// the built-in decoder, which runs the EN 300 395-2 codec in its own thread
// (one codec state, see osmotetra_dec.h); calls, messages and DM-SDS are kept
// for the GUI.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <gui/gui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "dmo_mac.h"

class TetraDmoReceiver {
public:
    static constexpr double FS = dmo::FS;

    struct LogEntry {
        time_t wall = 0;
        dmo::Event ev;
    };
    struct Snapshot {
        bool running = false;
        dmo::Status st;
        time_t lastBurst = 0;       // wall time of the last DM burst, 0 = none yet
        double noiseDb = -200.0;
        std::deque<LogEntry> log;   // calls and messages, newest last
        std::deque<LogEntry> sds;   // DM-SDS, newest last
    };

    ~TetraDmoReceiver() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    // speech slot (decoder thread of the caller must be safe to call from the worker)
    void setVoiceSink(std::function<void(const uint8_t*, int)> f) { voiceSink = f; }
    bool isRunning() const { return running; }

    // paused: subscribed (no change of the SDR++ signal chain), the input is dropped
    // (Auto mode while the decoder is locked to a cell)
    void setPaused(bool p) {
        if (p == paused.load()) { return; }
        paused.store(p);
        if (!p) { rxResetReq.store(true); }
    }

    void loop(bool enable, double freq) {
        bool sdr = gui::mainWindow.sdrIsRunning();
        double center = gui::waterfall.getCenterFrequency();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        double off = freq - center;
        if (!enable || !sdr || !(sr > 0) || std::fabs(off) > sr / 2.0 - 20000.0) { stop(); return; }
        if (!running) { start(off); }
        else if (std::fabs(off - curOffset) > 0.5) {
            curOffset = off;
            tap->setOffset(off);
            if (std::fabs(off - resetOffset) > 2000.0) { resetOffset = off; resetReq.store(true); }   // retuned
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
        snap.st.call = false;
        snap.st.speech = false;
    }

    void clear() { clearReq.store(true); }

    Snapshot get() {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap;
    }

    // MAC status only (without the logs)
    dmo::Status status() {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap.st;
    }

    // DM bursts seen within the last 'sec' seconds
    bool recent(double sec) {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap.lastBurst != 0 && difftime(time(nullptr), snap.lastBurst) <= sec;
    }

private:
    void start(double off) {
        if (!tap) { return; }
        curOffset = off;
        resetOffset = off;
        {
            std::lock_guard<std::mutex> lck(inMtx);
            in.clear();
        }
        if (!tap->subscribe(this, true, handler, off)) { return; }
        {
            std::lock_guard<std::mutex> lck(cvMtx);
            stopFlag = false;
        }
        resetReq.store(true);
        worker = std::thread(&TetraDmoReceiver::work, this);
        running = true;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraDmoReceiver* _this = (TetraDmoReceiver*)ctx;
        if (_this->paused.load()) { return; }
        std::lock_guard<std::mutex> lck(_this->inMtx);
        // the worker takes the samples every 20 ms; more than 2 s backlog: drop (worker stalled)
        if (_this->in.size() > (size_t)(2.0 * FS)) { return; }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        dmo::BurstReceiver rx;
        dmo::Mac mac;
        rx.setCallback([&](const dmo::Burst& b) {
            // only a burst that decodes (CRC of DSB / STCH / SCH/F) or carries traffic of a
            // call set up by such a burst counts as DM burst: a preamble match alone also
            // happens on other signals (TMO uplink, noise) and must not switch Auto to DMO
            auto good = [&]() { const dmo::Status& s = mac.status(); return s.dsbOk + s.stchOk + s.schfOk + s.tch; };
            uint64_t before = good();
            mac.burst(b);
            if (good() == before) { return; }
            std::lock_guard<std::mutex> lck(resMtx);
            snap.lastBurst = time(nullptr);
        });
        mac.setVoiceCallback([this](const uint8_t* t4, int stolen) { if (voiceSink) { voiceSink(t4, stolen); } });
        mac.setEventCallback([this](const dmo::Event& e) {
            LogEntry le;
            le.wall = time(nullptr);
            le.ev = e;
            std::lock_guard<std::mutex> lck(resMtx);
            if (e.kind == dmo::Event::SDS) {
                snap.sds.push_back(le);
                while (snap.sds.size() > 50) { snap.sds.pop_front(); }
                return;
            }
            // the DSBs repeat the messages of a transmission (DM-SETUP, DM-OCCUPIED, ...
            // alternately): each message once per transmission, again after a call
            // start, a call end or DM-TX CEASED
            if (e.kind == dmo::Event::MESSAGE) {
                uint64_t key = ((uint64_t)(e.msgType & 0x1f) << 48) | ((uint64_t)e.src << 24) | e.dst;
                for (uint64_t k : seenMsg) { if (k == key) { return; } }
                seenMsg.push_back(key);
            }
            if (e.kind != dmo::Event::MESSAGE || e.msgType == dmo::MSG_TX_CEASED) { seenMsg.clear(); }
            snap.log.push_back(le);
            while (snap.log.size() > 100) { snap.log.pop_front(); }
        });
        std::vector<std::complex<float>> x;
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(20), [this] { return stopFlag; })) { return; }
            }
            if (resetReq.exchange(false)) { rx.reset(); mac.reset(); }
            if (rxResetReq.exchange(false)) {   // after a pause: the samples are not contiguous
                rx.reset();
                std::lock_guard<std::mutex> lck(inMtx);
                in.clear();
            }
            if (clearReq.exchange(false)) {
                std::lock_guard<std::mutex> lck(resMtx);
                seenMsg.clear();
                snap.log.clear();
                snap.sds.clear();
            }
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
            }
            if (!x.empty()) { rx.process(x.data(), (int)x.size()); }
            std::lock_guard<std::mutex> lck(resMtx);
            snap.st = mac.status();
            snap.noiseDb = rx.noiseFloorDb();
            snap.running = true;
        }
    }

    TetraAnalysisTap* tap = nullptr;
    std::function<void(const uint8_t*, int)> voiceSink;
    bool running = false;
    double curOffset = 0.0, resetOffset = 0.0;
    std::mutex inMtx;
    std::vector<std::complex<float>> in;
    std::thread worker;
    std::mutex cvMtx;
    std::condition_variable cv;
    bool stopFlag = false;
    std::atomic<bool> resetReq{ false }, clearReq{ false }, rxResetReq{ false }, paused{ false };
    std::mutex resMtx;
    Snapshot snap;
    std::vector<uint64_t> seenMsg;   // messages logged in this transmission (under resMtx)
};
