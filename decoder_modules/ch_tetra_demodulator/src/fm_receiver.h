#pragma once
// Analogue FM in the program (operating mode "FM"): own subscription to the analysis
// tap at the VFO (144 kS/s), receiver and measurements (fm_meas.h) in a worker thread,
// speech to the audio output of the decoder; transmissions and values for the GUI.
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
#include <gui/gui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "fm_meas.h"

class TetraFmReceiver {
public:
    struct LogEntry {
        time_t start = 0;
        fm::Transmission tx;          // without the course
    };
    struct Snapshot {
        bool running = false;
        time_t last = 0;              // wall time of the last value
        fm::Transmission cur;         // current or last transmission
        bool hasCur = false;
        std::deque<LogEntry> log;     // finished transmissions, newest last
    };

    ~TetraFmReceiver() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    // speech, 8 kHz 16 bit (called in the worker thread)
    void setAudioSink(std::function<void(const int16_t*, int)> f) { audio = std::move(f); }
    void setVoice(bool on) { voiceOn.store(on); }
    void setRaster(int r) { raster.store(r); }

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
        snap.cur.active = false;
    }
    void clear() { clearReq.store(true); }
    Snapshot get() {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap;
    }
    // audio frequency spectrum; false if unchanged since out.serial
    bool getSpectrum(fm::Spectrum& out) {
        std::lock_guard<std::mutex> lck(resMtx);
        if (spec.serial == out.serial) { return false; }
        out = spec;
        return true;
    }
    // a carrier in the last 'sec' seconds
    bool recent(double sec) {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap.cur.active || (snap.last != 0 && difftime(time(nullptr), snap.last) <= sec);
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
        worker = std::thread(&TetraFmReceiver::work, this);
        running = true;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraFmReceiver* _this = (TetraFmReceiver*)ctx;
        std::lock_guard<std::mutex> lck(_this->inMtx);
        // the worker takes the samples every 20 ms; more than 2 s backlog: drop (worker stalled)
        if (_this->in.size() > (size_t)(2.0 * fm::FS_IN)) { _this->resetReq.store(true); return; }
        // the source started again (file played from the start): not contiguous
        uint64_t br = sigpath::iqStreamBreaks.load();
        if (br != _this->breaksSeen) { _this->breaksSeen = br; _this->resetReq.store(true); _this->in.clear(); }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        fm::Receiver rx;
        fm::Speech speech;
        std::vector<int16_t> pcm;
        time_t startT = 0;
        rx.setCallback([&](const fm::Transmission& t, int kind) {
            time_t now = time(nullptr);
            std::lock_guard<std::mutex> lck(resMtx);
            if (kind == fm::Receiver::EV_START) { startT = now; speech.reset(); }
            snap.cur = t;
            snap.hasCur = true;
            snap.last = now;
            if (kind == fm::Receiver::EV_UPDATE && rx.spectrum().serial != rxSerial) {
                rxSerial = rx.spectrum().serial;
                spec.hz = rx.spectrum().hz;
                spec.serial++;
            }
            // carriers of less than 0.1 s (nothing measured) are not listed
            if (kind == fm::Receiver::EV_END && t.blocks > 0) {
                LogEntry e;
                e.start = startT;
                e.tx = t;
                e.tx.trace.clear();
                snap.log.push_back(e);
                while (snap.log.size() > 200) { snap.log.pop_front(); }
            }
        });
        rx.setAudio([&](const float* a, int n) {
            if (!voiceOn.load() || !audio) { return; }
            pcm.clear();
            speech.process(a, n, fm::mpfdHz(rx.getRaster()), pcm);
            if (!pcm.empty()) { audio(pcm.data(), (int)pcm.size()); }
        });
        std::vector<std::complex<float>> x;
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(20), [this] { return stopFlag; })) { break; }
            }
            if (raster.load() != rx.getRaster()) { rx.setRaster(raster.load()); }
            if (resetReq.exchange(false)) { rx.reset(); }
            if (clearReq.exchange(false)) {
                rx.restart();
                std::lock_guard<std::mutex> lck(resMtx);
                snap.log.clear();
                if (!snap.cur.active) { snap.hasCur = false; }
                else { snap.cur = rx.current(); }
            }
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
            }
            if (!x.empty()) { rx.process(x.data(), (int)x.size()); }
        }
        rx.reset();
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
    std::atomic<bool> resetReq{ false }, clearReq{ false };
    std::atomic<bool> voiceOn{ true };
    std::atomic<int> raster{ 0 };
    std::thread worker;
    Snapshot snap;
    fm::Spectrum spec;
    uint64_t rxSerial = 0;
};
