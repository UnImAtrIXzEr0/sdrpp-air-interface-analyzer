#pragma once
// NXDN receiver in the program (operating mode "NXDN"): own subscription to the analysis
// tap at the VFO (144 kS/s), receiver and evaluation (nxdn_link.h) in a worker thread,
// unencrypted speech decoded with mbelib to the audio output of the decoder; transmissions
// and transmitter values for the GUI.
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
#include <gui/gui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "nxdn_link.h"
#include "ysf_vocoder.h"

class TetraNxdnReceiver {
public:
    static constexpr double FS = nxdn::Receiver::FS_IN;   // 144 kS/s from the tap

    struct LogEntry {
        time_t start = 0, end = 0;
        nxdn::Transmission tx;
    };
    struct Snapshot {
        bool running = false;
        bool active = false;          // a transmission is being received now
        bool playing = false;         // its speech goes to the audio output
        time_t lastFrame = 0;
        bool hasCur = false;          // cur valid (current or last transmission)
        time_t curStart = 0;
        nxdn::Transmission cur;
        std::deque<LogEntry> log;     // finished transmissions, newest last
        nxdn::ToneResult tone[2][2];  // deviation test patterns: rate, low / high
        time_t toneT[2][2] = {};      // time of the values
    };

    ~TetraNxdnReceiver() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    // decoded speech, 8 kHz 16 bit (called in the worker thread)
    void setAudioSink(std::function<void(const int16_t*, int)> f) { audio = std::move(f); }
    void setVoice(bool on) { voiceOn.store(on); }

    void loop(bool enable, double freq) {
        bool sdr = gui::mainWindow.sdrIsRunning();
        double center = gui::waterfall.getCenterFrequency();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        double off = freq - center;
        rfFreq.store(freq);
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
        worker = std::thread(&TetraNxdnReceiver::work, this);
        running = true;
        std::lock_guard<std::mutex> lck(resMtx);
        snap.running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraNxdnReceiver* _this = (TetraNxdnReceiver*)ctx;
        std::lock_guard<std::mutex> lck(_this->inMtx);
        // more than 2 s backlog: drop (worker stalled)
        if (_this->in.size() > (size_t)(2.0 * FS)) { _this->gapReq.store(true); return; }
        // the source started again (file played from the start): not contiguous
        uint64_t br = sigpath::iqStreamBreaks.load();
        if (br != _this->breaksSeen) { _this->breaksSeen = br; _this->gapReq.store(true); _this->in.clear(); }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        nxdn::Link link;
        ysf::Vocoder voc;
        link.setVoice([&](const nxdn::Transmission& t, const uint8_t* bits, int count) {
            int e = 0;
            bool known = t.modeKnown();
            const int size = t.fullRate() ? 144 : 72;
            for (int f = 0; f < count; f++) {
                int16_t s[160] = {};                     // frames not received or encrypted: silence
                if (bits && known) {
                    const int n = voc.decode(t.fullRate() ? ysf::V_IMBE144 : ysf::V_AMBE72, bits + size * f, s);
                    if (n < 0) { known = false; } else { e += n; }
                }
                if (!t.clear()) { std::fill(s, s + 160, (int16_t)0); }   // also until the call is known
                if (voiceOn.load() && audio) { audio(s, 160); }
            }
            return bits && known ? e : -1;
        });
        link.setTone([&](int rate, bool high, const nxdn::ToneResult& r) {
            std::lock_guard<std::mutex> lck(resMtx);
            snap.tone[rate][high] = r;
            snap.toneT[rate][high] = time(nullptr);
        });
        link.setEvents([&](const nxdn::Transmission& t, int kind) {
            std::lock_guard<std::mutex> lck(resMtx);
            const time_t now = time(nullptr);
            if (kind == nxdn::Link::EV_LATE) {
                // switching off analysed after the end: into the log and the display
                for (LogEntry& e : snap.log) { if (e.tx.id == t.id) { e.tx.rf = t.rf; } }
                if (snap.hasCur && snap.cur.id == t.id) { snap.cur.rf = t.rf; }
                return;
            }
            if (kind == nxdn::Link::EV_START) { voc.reset(); snap.curStart = now; }
            snap.hasCur = true;
            snap.cur = t;
            snap.lastFrame = now;
            if (kind == nxdn::Link::EV_END) {
                LogEntry e;
                e.start = snap.curStart;
                e.end = now;
                e.tx = t;
                e.tx.meas.trace.clear();
                snap.log.push_back(std::move(e));
                while (snap.log.size() > 200) { snap.log.pop_front(); }
            }
        });
        uint64_t eyeSerial = ~(uint64_t)0;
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
                for (int q = 0; q < 4; q++) { snap.tone[q / 2][q % 2] = nxdn::ToneResult(); snap.toneT[q / 2][q % 2] = 0; }
                if (!link.active()) { snap.hasCur = false; snap.cur = nxdn::Transmission(); }
                else { snap.cur = link.current(); }
            }
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
            }
            if (x.empty()) { continue; }
            link.setFrequency(rfFreq.load());
            link.process(x.data(), (int)x.size());
            std::lock_guard<std::mutex> lck(resMtx);
            snap.active = link.active();
            const nxdn::Transmission& t = link.current();
            snap.playing = link.active() && voiceOn.load() && t.voiceFrames > 0 && t.modeKnown() && t.clear();
            if (link.active()) { snap.lastFrame = time(nullptr); }
            // eye diagram once per block; the last one stays after the end
            if (link.eyeSerial() != eyeSerial) {
                eyeSerial = link.eyeSerial();
                link.eye(eyeSnap);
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
    std::atomic<double> rfFreq{ 0.0 };
    std::thread worker;
    Snapshot snap;
    fsk4::EyeData eyeSnap;
};
