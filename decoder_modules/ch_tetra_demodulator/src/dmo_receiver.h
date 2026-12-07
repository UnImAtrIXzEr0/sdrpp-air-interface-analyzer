#pragma once
// TETRA direct mode (DMO) receiver in the program: own subscription to the
// analysis tap at the TETRA VFO (288 kS/s, DSP only; decimated to 144 kS/s in
// the worker), burst receiver (dmo_rx.h) and DM-MAC (dmo_mac.h) in a worker
// thread; transmitter measurements dmo_vem.h (144 kS/s) and dmo_mask.h (time
// mask from 144 kS/s, adjacent power and switching transients from 288 kS/s). Speech slots go to
// the built-in decoder, which runs the EN 300 395-2 codec in its own thread
// (one codec state, see osmotetra_dec.h); calls, messages and DM-SDS are kept
// for the GUI.

#include <algorithm>
#include <atomic>
#include <cmath>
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
#include "dmo_vem.h"
#include "dmo_mask.h"
#include "analysis_tap_dsp.h"

class TetraDmoReceiver {
public:
    static constexpr double FS = dmo::FS;
    static constexpr double FS2 = 2.0 * dmo::FS;   // input of the tap

    struct LogEntry {
        time_t wall = 0;
        dmo::Event ev;
    };
    // modulation accuracy of one kind of bursts (EN 300 396-2 6.6.1.2): each limit in any burst
    struct VeAgg {
        int n = 0;
        double rmsSum = 0.0, rmsMax = 0.0, peakMax = 0.0, c0Max = 0.0;
        void add(const dmo_vem::Meas& m) {
            n++;
            rmsSum += m.fit.rmsVe;
            rmsMax = (std::max)(rmsMax, m.fit.rmsVe);
            peakMax = (std::max)(peakMax, m.fit.peakVe);
            c0Max = (std::max)(c0Max, m.fit.residualCarrier);
        }
    };
    // measured values of one DM transmitter (by its address)
    struct Sender {
        uint32_t ssi = 0;
        time_t last = 0;
        VeAgg chk;                  // ideal symbols from CRC-checked blocks: judged against the limits
        VeAgg dec;                  // ideal symbols from the decisions (speech): indicative
        int nFreq = 0;              // frequency error: every measured burst (7.4: every transmission within the limit)
        double freqSum = 0.0, freqMaxAbs = 0.0, freqMin = 0.0, freqMax = 0.0;
        double snrSum = 0.0;        // over the measured bursts with a known noise floor
        int nSnr = 0;
        double noiseVeMax = 0.0;    // largest receiver noise share of the vector error
        int overload = 0;           // bursts not judged: receiver overdriven
        int rejected = 0;           // bursts not measured: decisions unlike the burst
        dmo_vem::Meas lastMeas;     // last measured burst
        double lastFreqErr = 0.0;
        // synchronisation to the master when sending as slave or idle DM-MS (EN 300 396-2 7.5)
        int nSync = 0, syncBad = 0;
        uint32_t syncMaster = 0;    // master of the last slave burst
        double syncDf = NAN, syncDt = NAN;     // last slave burst: frequency (Hz) and timing (symbols) vs. the master
        double syncDfMaxAbs = 0.0, syncDtMaxAbs = 0.0;
        bool syncFine = false;      // last slave burst judged against +-100 Hz / 1/4 symbol (else +-250 Hz / 1/2 symbol)
        bool hasMask = false;       // time mask, adjacent power, switching transients (EN 300 396-2 6.4.6, 6.4.3.2)
        dmo_mask::Result mask;
    };
    // a measured burst for the per-burst CSV (taken by the GUI thread)
    struct BurstRow {
        time_t wall = 0;
        uint32_t ssi = 0;
        dmo_vem::Meas m;
        double freqErr = 0.0;       // vs. the channel
        double channelHz = 0.0;
        double levelDb = 0.0, peakDbfs = 0.0;
        dmo_mask::Close close;      // adjacent power of this burst (ok = false: not measured)
        uint32_t masterSsi = 0;     // slave burst: master it is compared with (0 = not a slave burst)
        double dfMaster = NAN, dtMaster = NAN;
    };
    struct Snapshot {
        bool running = false;
        dmo::Status st;
        time_t lastBurst = 0;       // wall time of the last DM burst, 0 = none yet
        double noiseDb = -200.0;
        std::deque<LogEntry> log;   // calls and messages, newest last
        std::deque<LogEntry> sds;   // DM-SDS, newest last
        std::vector<Sender> senders;   // measured DM transmitters, most recent first
        double channelHz = 0.0;        // channel the frequency error refers to
        double tunedHz = 0.0;          // tuned frequency (TETRA VFO)
        double lastOverloadT = -1e9;   // steady clock (s) of the last burst with an input peak above -3 dBFS
        double lastOverloadPeak = -200.0;
    };
    // channel raster: TETRA carriers are on 25 kHz with offsets of 0, +-6.25 or
    // +12.5 kHz, so the nominal channel is the tuned frequency on the 6.25 kHz grid
    static double channelOf(double tuned) { return std::round(tuned / 6250.0) * 6250.0; }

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
        tuned.store(freq);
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
    void clearMeasurements() { clearMeasReq.store(true); }
    // measured bursts since the last call (for the CSV; kept only while 'want' is set)
    std::vector<BurstRow> takeRows(bool want) {
        wantRows.store(want);
        std::lock_guard<std::mutex> lck(resMtx);
        std::vector<BurstRow> r;
        r.swap(rows);
        return r;
    }

    Snapshot get() {
        std::lock_guard<std::mutex> lck(resMtx);
        return snap;
    }

    // last DM burst above -3 dBFS (steady clock seconds) and its peak
    double lastOverload(double& peak) {
        std::lock_guard<std::mutex> lck(resMtx);
        peak = snap.lastOverloadPeak;
        return snap.lastOverloadT;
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
            breaks.clear();
            breaksSeen = sigpath::iqStreamBreaks.load();
        }
        if (!tap->subscribe(this, false, handler, off)) { return; }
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
        if (_this->in.size() > (size_t)(2.0 * FS2)) { _this->gapReq.store(true); return; }
        // a break reported by the source (file played again from the start): the samples
        // from here on may not follow the earlier ones
        uint64_t br = sigpath::iqStreamBreaks.load();
        if (br != _this->breaksSeen) {
            _this->breaksSeen = br;
            _this->breaks.push_back(_this->in.size());
        }
        _this->in.insert(_this->in.end(), data, data + count);
    }

    void work() {
        dmo::BurstReceiver rx;
        dmo::Mac mac;
        tetra_tap::Decim2 dec;
        dmo_mask::Tracker mask;
        dmo_vem::SlaveSync sync;   // slave synchronisation (EN 300 396-2 7.5)
        // time mask / emissions results of the transmitters with a new burst (under resMtx)
        auto updateMask = [&]() {
            for (uint32_t k : mask.takeFinished()) {
                for (Sender& x : snap.senders) {
                    if (x.ssi == k) { x.mask = mask.result(k); x.hasMask = true; }
                }
            }
        };
        rx.setCallback([&](const dmo::Burst& b) {
            // only a burst that decodes (CRC of DSB / STCH / SCH/F) or carries traffic of a
            // call set up by such a burst counts as DM burst: a preamble match alone also
            // happens on other signals (TMO uplink, noise) and must not switch Auto to DMO
            if (b.peakDbfs > dmo_vem::OVERLOAD_DBFS) {
                // receiver overdriven by a DM burst (decoded or not): for the overload warning
                std::lock_guard<std::mutex> lck(resMtx);
                snap.lastOverloadT = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
                snap.lastOverloadPeak = b.peakDbfs;
            }
            auto good = [&]() { const dmo::Status& s = mac.status(); return s.dsbOk + s.stchOk + s.schfOk + s.tch; };
            uint64_t before = good();
            const uint64_t msgBefore = mac.status().msgCount;
            mac.burst(b);
            const int burstMsg = mac.status().msgCount != msgBefore ? mac.status().lastMsg : -1;
            if (good() == before) {
                // not a DM burst for the measurement, but a neighbour of the others (time mask)
                mask.burst(b.sn1, b.y, b.t1, NAN, b.freqHz, false, 0);
                std::lock_guard<std::mutex> lck(resMtx);
                updateMask();
                return;
            }
            // modulation accuracy and frequency error (EN 300 396-2 6.6.1.2, 7.4)
            dmo_vem::Meas m = dmo_vem::measure(b, mac.trafficColourCode(), mac.fragmentColourCode());
            const uint32_t ssi = mac.status().burstSrc;
            // time mask, adjacent power, switching transients (EN 300 396-2 6.4.6, 6.4.3.2):
            // measured bursts of a known transmitter that do not overdrive the receiver
            const bool forMask = m.ok && !m.overload && ssi != 0;
            mask.burst(b.sn1, b.y, forMask ? m.t1 : b.t1, std::isfinite(b.snrDb) ? std::pow(10.0, -b.snrDb / 10.0) : NAN,
                       forMask ? m.freqHz : b.freqHz, forMask, ssi);
            const double tf = tuned.load(), ch = channelOf(tf);
            const double err = tf + m.freqHz - ch;
            // slave synchronisation (7.5): SN1 and frequency against the master's
            dmo_vem::SyncResult sy;
            if (m.ok && !m.overload) { sy = sync.burst(ssi, burstMsg, b.sn1, (double)b.sn1 + (m.t1 - b.t1), m.freqHz); }
            std::lock_guard<std::mutex> lck(resMtx);
            updateMask();
            snap.lastBurst = time(nullptr);
            snap.tunedHz = tf;
            snap.channelHz = ch;
            if (ssi == 0 && !m.ok) { return; }
            Sender* sd = nullptr;
            for (Sender& x : snap.senders) { if (x.ssi == ssi) { sd = &x; break; } }
            if (!sd) {
                if (snap.senders.size() >= 16) { snap.senders.pop_back(); }
                snap.senders.insert(snap.senders.begin(), Sender());
                sd = &snap.senders.front();
                sd->ssi = ssi;
            }
            else if (sd != &snap.senders.front()) {
                // most recent first
                Sender t = *sd;
                snap.senders.erase(snap.senders.begin() + (sd - snap.senders.data()));
                snap.senders.insert(snap.senders.begin(), t);
                sd = &snap.senders.front();
            }
            sd->last = snap.lastBurst;
            if (!m.ok) { sd->rejected++; return; }
            if (m.overload) { sd->overload++; }
            else {
                if (m.src == dmo_vem::SRC_CRC) { sd->chk.add(m); } else { sd->dec.add(m); }
                if (sd->nFreq == 0) { sd->freqMin = sd->freqMax = err; }
                sd->nFreq++;
                sd->freqSum += err;
                sd->freqMin = (std::min)(sd->freqMin, err);
                sd->freqMax = (std::max)(sd->freqMax, err);
                sd->freqMaxAbs = (std::max)(sd->freqMaxAbs, std::fabs(err));
                if (std::isfinite(m.snrDb)) {
                    sd->snrSum += m.snrDb;
                    sd->nSnr++;
                    sd->noiseVeMax = (std::max)(sd->noiseVeMax, m.noiseVe);
                }
            }
            sd->lastMeas = m;
            sd->lastFreqErr = err;
            if (sy.master != 0) {
                sd->nSync++;
                if (!sy.pass) { sd->syncBad++; }
                sd->syncMaster = sy.master;
                sd->syncDf = sy.df;
                sd->syncDt = sy.dt;
                sd->syncFine = sy.fine;
                sd->syncDfMaxAbs = (std::max)(sd->syncDfMaxAbs, std::fabs(sy.df));
                sd->syncDtMaxAbs = (std::max)(sd->syncDtMaxAbs, std::fabs(sy.dt));
            }
            if (wantRows.load() && rows.size() < 20000) {
                BurstRow r;
                r.wall = snap.lastBurst;
                r.ssi = ssi;
                r.m = m;
                r.freqErr = err;
                r.channelHz = ch;
                r.levelDb = b.levelDb;
                r.peakDbfs = b.peakDbfs;
                r.close = mask.lastClose();
                r.masterSsi = sy.master;
                r.dfMaster = sy.df;
                r.dtMaster = sy.dt;
                rows.push_back(r);
            }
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
        std::vector<std::complex<float>> x, half;
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(20), [this] { return stopFlag; })) { return; }
            }
            if (resetReq.exchange(false)) { rx.reset(); mac.reset(); dec.reset(); mask.reset(rx.samples()); sync.reset(); }
            if (gapReq.exchange(false)) {   // samples dropped (worker too slow): the stream has a gap
                rx.reset();
                sync.reset();
                dec.reset();
                mask.gap(rx.samples());
            }
            if (rxResetReq.exchange(false)) {   // after a pause: the samples are not contiguous
                rx.reset();
                sync.reset();
                dec.reset();
                mask.gap(rx.samples());
                std::lock_guard<std::mutex> lck(inMtx);
                in.clear();
                breaks.clear();
            }
            if (clearMeasReq.exchange(false)) {
                mask.clearResults();
                std::lock_guard<std::mutex> lck(resMtx);
                snap.senders.clear();
            }
            if (clearReq.exchange(false)) {
                std::lock_guard<std::mutex> lck(resMtx);
                seenMsg.clear();
                snap.log.clear();
                snap.sds.clear();
            }
            std::vector<size_t> brk;
            {
                std::lock_guard<std::mutex> lck(inMtx);
                x.swap(in);
                in.clear();
                brk.swap(breaks);
            }
            // the source reports a break before its samples have passed the signal chain: the
            // samples from the report on for BREAK_SKIP are dropped, so that the jump itself
            // lies in the dropped part, then the stream counts as interrupted (gap)
            brk.push_back(x.size());
            size_t done = 0;
            for (size_t k = 0; k < brk.size(); k++) {
                size_t e = (std::min)(brk[k], x.size());
                if (skip > 0 && done < e) {
                    size_t d = (std::min)((size_t)skip, e - done);
                    done += d;
                    skip -= d;
                    if (skip == 0) { rx.reset(); dec.reset(); sync.reset(); mask.gap(rx.samples()); }
                }
                if (e > done) {
                    // 288 kS/s kept for the emissions close to the carrier, 144 kS/s to the burst receiver
                    mask.feed288(x.data() + done, (int)(e - done));
                    half.clear();
                    dec.process(x.data() + done, (int)(e - done), half);
                    if (!half.empty()) { rx.process(half.data(), (int)half.size()); }
                    mask.poll(rx.samples());
                    done = e;
                }
                if (k + 1 < brk.size()) { skip = (uint64_t)(BREAK_SKIP_S * FS2); }   // break in the stream at e
            }
            std::lock_guard<std::mutex> lck(resMtx);
            updateMask();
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
    std::vector<size_t> breaks;      // positions in 'in' after a break of the I/Q stream (under inMtx)
    uint64_t breaksSeen = 0;         // sigpath::iqStreamBreaks already handled (under inMtx)
    uint64_t skip = 0;               // samples still to drop after a break (worker)
    static constexpr double BREAK_SKIP_S = 0.5;
    std::thread worker;
    std::mutex cvMtx;
    std::condition_variable cv;
    bool stopFlag = false;
    std::atomic<bool> resetReq{ false }, clearReq{ false }, rxResetReq{ false }, paused{ false }, clearMeasReq{ false }, wantRows{ false }, gapReq{ false };
    std::atomic<double> tuned{ 0.0 };
    std::vector<BurstRow> rows;      // measured bursts for the CSV (under resMtx)
    std::mutex resMtx;
    Snapshot snap;
    std::vector<uint64_t> seenMsg;   // messages logged in this transmission (under resMtx)
};
