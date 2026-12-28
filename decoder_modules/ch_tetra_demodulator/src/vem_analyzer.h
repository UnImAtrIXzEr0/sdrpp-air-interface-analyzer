#pragma once
// Modulation accuracy of the downlink per TS 100 394-1 10.1.3 (see etsi_vem.h):
// own tap at the TETRA VFO (144 kS/s, DSP only), TETRA filter, slot grid from
// the training sequences, exact ideal symbols from CRC-checked bursts,
// statistics over the last 200 bursts (10.1.3 b).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <imgui.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include "analysis_tap.h"
#include "ui_text.h"
#include "tetra_colors.h"
#include "tetra_layout.h"
#include "etsi_vem.h"

using TetraVemResult = etsi_vem::Stats;

class TetraVemAnalyzer {
public:
    static constexpr double FS = etsi_vem::FS;

    ~TetraVemAnalyzer() { stop(); }
    void setTap(TetraAnalysisTap* t) { tap = t; }
    bool isRunning() const { return running; }
    std::string status;

    // freq: TETRA VFO; mcc/mnc/cc of the cell from the decoder (0: learn from BSCH);
    // nominal: downlink frequency announced in SYSINFO (0: unknown)
    void loop(bool enable, double freq, uint16_t mcc, uint16_t mnc, uint8_t cc, double nominal = 0.0) {
        bool sdr = gui::mainWindow.sdrIsRunning();
        double center = gui::waterfall.getCenterFrequency();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        double off = freq - center;
        status.clear();
        if (!enable) { stop(); return; }
        if (!sdr) { status = "SDR stopped"; stop(); return; }
        if (!(sr > 0) || std::fabs(off) > sr / 2.0 - 20000.0) { status = "TETRA VFO outside the SDR span"; stop(); return; }
        scrReq.store((mcc || mnc) ? ::tetra_scramb_get_init(mcc, mnc, cc) : 0u);
        tunedReq.store(freq);
        nominalReq.store(nominal);
        if (!running) { start(off); }
        else if (std::fabs(off - curOffset) > 0.5) {
            curOffset = off;
            tap->setOffset(off);
            if (std::fabs(off - resetOffset) > 2000.0) { resetOffset = off; resetReq.store(true); }   // retuned, not AFC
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
        res = TetraVemResult();
    }

    void reset() { resetReq.store(true); }

    TetraVemResult get() {
        std::lock_guard<std::mutex> lck(resMtx);
        return res;
    }

    // ---- GUI; 'etsiOk' / 'why' from the module (gain held, reference) ----
    bool draw(const std::string& id, float width, bool& run, bool gainHeld, int freqRef) {
        bool changed = false;
        ImVec4 val = tc::val(), good = tc::good(), bad = tc::bad(), warn = tc::warn();
        if (tw::Toggle(("Modulation accuracy (TS 100 394-1, 10.1.3)##_vem_run_" + id).c_str(), &run)) { changed = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Vector error per burst as in the conformance test: TETRA filter (root raised\n"
                              "cosine 0.35, 33 symbols), one frequency / phase / timing / amplitude /\n"
                              "origin offset per burst, no tracking loops. An amplitude change over the\n"
                              "burst is part of the vector error (TS 100 392-2 6.6.1.2). Ideal symbols are\n"
                              "exact: only bursts whose blocks pass the CRC are used and coded again bit\n"
                              "by bit (speech bursts are left out). Vector error: normal downlink bursts\n"
                              "with training sequence 1 only (10.1.2), last 200; frequency: every burst.\n"
                              "Limits (7.3.1.2): RMS < 10 %% in any burst, peak < 30 %%, residual carrier < 5 %%."));
        }
        if (!run) { return changed; }
        if (!status.empty()) { tw::TextColored(warn, "%s", status.c_str()); return changed; }
        TetraVemResult r = get();
        if (!r.gridValid) { tw::TextDisabled(ui_text::T("looking for the slot grid...")); return changed; }
        if (!r.cellKnown) { tw::TextDisabled(ui_text::T("waiting for a synchronisation burst (cell identity)...")); }
        tw::Text("Bursts:"); tw::SameTextColored(r.n >= etsi_vem::Stats::TARGET ? good : val, "%d/%d", r.n, etsi_vem::Stats::TARGET);
        tw::SameTextDisabled(ui_text::T("(left out: %llu speech/CRC, %llu other, %llu not NDB TS1, %llu at stream breaks)"), (unsigned long long)(r.rejTraffic + r.rejCrc),
                             (unsigned long long)r.rejOther, (unsigned long long)r.otherType, (unsigned long long)r.rejBreak);
        if (r.gridJumps > 0) {
            tw::TextColored(warn, ui_text::T("I/Q stream gaps: %llu (slot grid jumped, last %.2f ms)"), (unsigned long long)r.gridJumps, r.lastJumpMs);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("The slot grid of the cell jumped between two bursts: samples were lost before\n"
                                  "the analysis (SDR overflow, USB, or already in the recording). A transmitter\n"
                                  "cannot do this, so the burst before the jump is left out of the statistics."));
            }
        }
        if (r.n == 0) { return changed; }
        auto lim = [&](double v, double l) { return v < l ? good : bad; };
        tw::Text(ui_text::T("RMS vector error:")); tw::SameTextColored(val, "%.2f %%", r.rmsMean * 100.0);
        tw::SameText(" max"); tw::SameTextColored(lim(r.rmsMax, 0.10), "%.2f %%", r.rmsMax * 100.0); tw::SameTextDisabled("(< 10 %%)");
        tw::Text(ui_text::T("Peak vector error:")); tw::SameTextColored(lim(r.peakMax, 0.30), "%.1f %%", r.peakMax * 100.0); tw::SameTextDisabled("(< 30 %%)");
        tw::Text(ui_text::T("Residual carrier:")); tw::SameTextColored(val, "%.2f %%", r.c0Mean * 100.0);
        tw::SameText(" max"); tw::SameTextColored(lim(r.c0Max, 0.05), "%.2f %%", r.c0Max * 100.0); tw::SameTextDisabled("(< 5 %%)");
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Origin offset of the constellation relative to the signal amplitude\n"
                              "(carrier leakage of the transmitter), %.1f dB."), 20.0 * std::log10((std::max)(r.c0Mean, 1e-6)));
        }
        if (!std::isnan(r.errMaxAbs)) {
            // TS 100 394-1 7.3.2.2: the limit applies to every burst (10.2.2: 200 bursts)
            tw::Text(ui_text::T("Frequency error:")); tw::SameTextColored(val, "%+.1f Hz", r.errMean);
            tw::SameText(" max"); tw::SameTextColored(freqRef == 0 ? val : lim(r.errMaxAbs, r.errLimitHz + 1e-9), "%.1f Hz", r.errMaxAbs);
            tw::SameTextDisabled(ui_text::T("(+-%.0f Hz; %d of %d bursts outside)"), r.errLimitHz, r.errOut, r.nFreq);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Frequency of every burst against the nominal frequency announced in SYSINFO\n"
                                  "(TS 100 394-1 10.2.2). Limit (7.3.2.2): +-0.2 ppm in any burst, +-0.1 ppm above\n"
                                  "520 MHz. Includes the error of the SDR: judged only with a frequency reference."));
            }
        }
        else { tw::Text("Frequency (fit):"); tw::SameTextColored(val, "%+.1f Hz", r.freqMean); tw::SameTextDisabled(ui_text::T("+-%.1f Hz vs. the TETRA VFO (%d bursts)"), r.freqStd, r.nFreq); }
        if (!std::isnan(r.clockPpm)) {
            tw::Text(ui_text::T("Sample clock:")); tw::SameTextColored(std::fabs(r.clockPpm) > 50.0 ? warn : val, "%+.0f ppm", r.clockPpm);
            tw::SameTextDisabled(ui_text::T("vs. symbol rate (compensated)"));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Difference between the SDR's sample clock and the symbol rate of the cell,\n"
                                  "fitted per burst and taken out of the vector error (the test system of the\n"
                                  "standard is locked to the transmitter; an SDR is not). More than 50 ppm:\n"
                                  "check the SDR clock / sample rate."));
            }
        }
        if (r.paDevBursts > 0) {
            tw::TextColored(warn, ui_text::T("Phase adjustment bits unlike TS 100 392-2 9.4.4.3.6 in %d of %d bursts"), r.paDevBursts, r.n);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("The base station sets the phase adjustment bits differently from equation 9.14.\n"
                                  "This is a coding matter, not modulation accuracy: the bits as sent are used\n"
                                  "for the ideal symbols, so the vector error is not affected."));
            }
        }
        // status of the method
        std::string why;
        if (r.n < etsi_vem::Stats::TARGET) { why += "fewer than 200 bursts; "; }
        if (!gainHeld) { why += "receiver gain not held; "; }
        if (freqRef == 0) { why += "no frequency reference (frequency only); "; }
        if (why.empty()) { tw::TextColored(good, "Measured as in TS 100 394-1 10.1.3"); }
        else {
            why.resize(why.size() - 2);
            tw::TextColored(warn, "Indicative:"); tw::SameTextDisabled("%s", why.c_str());
        }
        if (tw::SameSmallButton(("Reset##_vem_rst_" + id).c_str())) { reset(); }
        return changed;
    }

private:
    static constexpr size_t RING = 1 << 20;

    void start(double off) {
        if (!tap) { return; }
        curOffset = off;
        resetOffset = off;
        {
            std::lock_guard<std::mutex> lck(ringMtx);
            ring.assign(RING, std::complex<float>(0.0f, 0.0f));
            wIdx = 0;
            breaks.clear();
            breaksSeen = sigpath::iqStreamBreaks.load();
        }
        if (!tap->subscribe(this, true, handler, off)) { return; }
        {
            std::lock_guard<std::mutex> lck(cvMtx);
            stopFlag = false;
        }
        resetReq.store(true);
        worker = std::thread(&TetraVemAnalyzer::work, this);
        running = true;
    }

    static void handler(const std::complex<float>* data, int count, void* ctx) {
        TetraVemAnalyzer* _this = (TetraVemAnalyzer*)ctx;
        std::lock_guard<std::mutex> lck(_this->ringMtx);
        // a break reported by the source: the samples from here on may follow it
        uint64_t b = sigpath::iqStreamBreaks.load();
        if (b != _this->breaksSeen) {
            _this->breaksSeen = b;
            _this->breaks.push_back(_this->wIdx);
            if (_this->breaks.size() > 64) { _this->breaks.pop_front(); }
        }
        for (int i = 0; i < count; i++) {
            _this->ring[(size_t)(_this->wIdx & (RING - 1))] = data[i];
            _this->wIdx++;
        }
    }

    void work() {
        etsi_vem::Engine eng;
        const size_t WIN = eng.window(0.3);
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(300), [this] { return stopFlag; })) { return; }
            }
            std::vector<std::complex<float>> x;
            std::vector<uint64_t> br;
            uint64_t end;
            {
                std::lock_guard<std::mutex> lck(ringMtx);
                end = wIdx;
                if (end < WIN) { continue; }
                x.resize(WIN);
                for (size_t i = 0; i < WIN; i++) { x[i] = ring[(size_t)((end - WIN + i) & (RING - 1))]; }
                for (uint64_t b : breaks) { if (b + etsi_vem::Engine::BREAK_GUARD + WIN >= end) { br.push_back(b); } }
            }
            if (resetReq.exchange(false)) { eng.reset(); }
            eng.setCellScrambling(scrReq.load());
            eng.setFrequencies(tunedReq.load(), nominalReq.load());
            eng.process(x, end - WIN, br);
            std::lock_guard<std::mutex> lck(resMtx);
            res = eng.stats();
        }
    }

    TetraAnalysisTap* tap = nullptr;
    bool running = false;
    double curOffset = 0.0, resetOffset = 0.0;
    std::atomic<double> tunedReq{ 0.0 }, nominalReq{ 0.0 };
    std::mutex ringMtx;
    std::vector<std::complex<float>> ring;
    uint64_t wIdx = 0;
    std::deque<uint64_t> breaks;   // tap index of each break of the I/Q stream (ringMtx)
    uint64_t breaksSeen = 0;
    std::thread worker;
    std::mutex cvMtx;
    std::condition_variable cv;
    bool stopFlag = false;
    std::atomic<bool> resetReq { false };
    std::atomic<uint32_t> scrReq { 0 };
    std::mutex resMtx;
    TetraVemResult res;
};
