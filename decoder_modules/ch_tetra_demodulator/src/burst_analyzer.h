#pragma once
// Burst power analysis of TETRA mobile stations (uplink) or of any other
// burst transmitter: power versus time through a 25 kHz channel filter,
// burst detection, averaged burst profile with ramp-up / ramp-down time,
// burst length, ripple of the useful part and power outside the burst,
// compared with a user-set time mask.
// The tap is a DSP-only VFO of the IQ front end (144 kS/s, 8 samples per
// symbol); the DSP thread only copies samples, the analysis runs in a worker.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <imgui.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include <dsp/sink/handler_sink.h>
#include "const_view.h"
#include "tetra_colors.h"
#include "ui_text.h"
#include "tetra_layout.h"
#include "burst_dsp.h"
#include "tetra_sigproc.h"
#include <deque>
#include <ctime>

struct TetraBurstSettings {
    int source = 0;            // 0 uplink from SYSINFO, 1 manual frequency, 2 TETRA VFO frequency
    double manualMHz = 430.0;
    int averages = 200;        // TS 100 394-1 8.1.1.1 b1 / 8.1.1.2 b1: average power vs. time over 200 bursts
    float maskRippleDb = 1.0f; // useful part within +-ripple of the burst power
    float maskOffDbc = -40.0f; // before the ramp-up and after the ramp-down
    float maskRampSym = 5.0f;  // max. ramp time (-20 dBc ... -1 dBc) in symbols
    float linStepDb = 10.0f;   // linearity check: added attenuation in front of the SDR
    bool overloadCheck = false; // receiver overload check: 2nd tap on the downlink (TETRA VFO)
    bool transients = true;    // spectrum during the ramps
    int floorSpan = 0;         // history of the uplink noise: 0 10 min, 1 1 h, 2 6 h, 3 24 h
    bool stdMask = true;       // time mask of TS 100 392-2 6.4.5 (table 6.8) instead of the user mask
    int station = 0;           // 0 mobile station (uplink), 1 base station in discontinuous mode
    bool msClass4 = false;     // MS power class 4 / 4L (transient limit -45 dBc instead of -50 dBc)
    bool msPowerKnown = false; // transmit power of the station known (absolute limits -36 dBm need it; MS or BS, name kept for the config)
    float msPowerDbm = 30.0f;  // transmit power of the station at its antenna connector, dBm
    int page = 0;              // instrument view: 0 time mask, 1 switching transients, 2 modulation & frequency
};

// frequency reference for the uplink frequency error (TS 100 394-1 10.2.1)
struct TetraBurstFreqRef {
    int freqRef = 0;           // SDR reference: 0 internal, 1 external 10 MHz, 2 calibrated
    bool dlValid = false;      // downlink carrier error of the cell measured
    double dlErrHz = 0.0;      // received downlink carrier - nominal DL frequency (BS + SDR error)
    double dlFreqHz = 0.0;     // nominal downlink frequency
};

class TetraBurstAnalyzer {
public:
    static constexpr double FS = TetraBurstDsp::FS;
    static constexpr double SYM = TetraBurstDsp::SYM;
    static constexpr double TAP_BW = 125000.0;   // wide tap: own channel and +-50 kHz

    ~TetraBurstAnalyzer() { stop(); }

    bool isRunning() const { return running; }
    bool hasDlTap() const { return dlvfo != nullptr; }
    std::string status;   // why it is not running (GUI)

    // every GUI frame: run at absolute frequency 'freq' if it is inside the SDR
    // span; dlFreq > 0 adds a sample-aligned tap on the downlink for the overload check
    void loop(bool enable, double freq, double dlFreq) {
        bool sdr = gui::mainWindow.sdrIsRunning();
        double center = gui::waterfall.getCenterFrequency();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        double off = freq - center;
        double dlOff = dlFreq - center;
        status.clear();
        if (!enable) { stop(); return; }
        if (freq < 1e6) { status = ui_text::T("no frequency (uplink not known yet - needs SYSINFO)"); stop(); return; }
        if (!sdr) { status = ui_text::T("SDR stopped"); stop(); return; }
        double lim = sr / 2.0 - TAP_BW / 2.0;
        if (!(sr > 0) || std::fabs(off) > lim) {
            char b[200];
            snprintf(b, sizeof(b), ui_text::T("%.4f MHz is outside the usable SDR span (%.4f MHz +- %.2f MHz)"), freq / 1e6, center / 1e6, (std::max)(0.0, lim) / 1e6);
            status = b;
            stop();
            return;
        }
        bool wantDl = dlFreq > 1e6 && std::fabs(dlOff) <= lim && std::fabs(dlFreq - freq) > 50000.0;
        if (dlFreq > 1e6 && !wantDl) { status = ui_text::T("downlink outside the SDR span (or too close to the burst frequency): no overload check"); }
        if (running && wantDl != (dlvfo != nullptr)) { stop(); }
        if (!running) { start(off, wantDl ? dlOff : NAN); }
        else {
            if (std::fabs(off - curOffset) > 0.5) {
                curOffset = off;
                rxvfo->setOffset(off);
                resetReq.store(true);
            }
            if (dlvfo && std::fabs(dlOff - curDlOffset) > 0.5) {
                curDlOffset = dlOff;
                dlvfo->setOffset(dlOff);
            }
        }
        // uplink noise history (once per second)
        time_t now = time(nullptr);
        if (now != lastHist) {
            lastHist = now;
            TetraBurstResult r = get();
            if (!std::isnan(r.gapDbfs)) {
                floorHist.push_back({ now, r.gapDbfs });
                while (floorHist.size() > 24 * 3600) { floorHist.pop_front(); }
            }
        }
    }

    void setAverages(int n) { avgReq.store(std::clamp(n, 1, 500)); }
    void setTransients(bool t) { transReq.store(t); }
    void reset() { resetReq.store(true); }

    TetraBurstResult get() {
        std::lock_guard<std::mutex> lck(resMtx);
        TetraBurstResult r = res;
        // on a continuous carrier (e.g. the locked downlink on the TETRA VFO)
        // the power "between bursts" is the carrier itself, not noise
        if (knownCarrier.load() && r.continuous) { r.gapDbfs = NAN; }
        return r;
    }
    // modulation accuracy and frequency error of the bursts (TS 100 394-1 10.1.3,
    // 10.2.1): mcc/mnc/cc of the cell for the scrambling code (0/0: not known,
    // ideal symbols from the decisions only); sps: samples per symbol of the
    // SDR (sample clock), <= 0 = nominal
    void setUlVem(bool on, uint16_t mcc, uint16_t mnc, uint8_t cc, double sps) {
        vemOnReq.store(on);
        vemScrReq.store((mcc || mnc) ? ::tetra_scramb_get_init(mcc, mnc, cc) : 0u);
        vemSpsReq.store(sps > 0.0 ? sps : 8.0);
    }
    // set while the tap sits on a carrier the decoder is locked to
    void setKnownCarrier(bool c) { knownCarrier.store(c); }

    void stop() {
        if (!running) { return; }
        {
            std::lock_guard<std::mutex> lck(cvMtx);
            stopFlag = true;
        }
        cv.notify_all();
        if (worker.joinable()) { worker.join(); }
        sink.stop();
        sigpath::iqFrontEnd.removeVFO(name);
        if (dlvfo) {
            dlSink.stop();
            sigpath::iqFrontEnd.removeVFO(name + " DL");
            dlvfo = nullptr;
        }
        rxvfo = nullptr;
        running = false;
        std::lock_guard<std::mutex> lck(resMtx);
        res = TetraBurstResult();
    }

    void setName(const std::string& n) { name = n; }

    // ---- GUI ----
    // returns true when a setting was changed (to be saved)
    bool draw(const std::string& id, float width, const TetraConstellationView::Palette& pal, TetraBurstSettings& st,
              double ulFreq, double vfoFreq, float levelCal, bool gainHeld, bool& run, bool inst = false,
              const TetraBurstFreqRef& fref = TetraBurstFreqRef()) {
        // inst: instrument view - run / overload check / ramp spectrum are softkeys there
        bool changed = false;
        ImVec4 val = tc::val(), good = tc::good(), bad = tc::bad(), warn = tc::warn();
        if (!inst && tw::Toggle(ui_text::L("Run burst analysis", "_ba_run_" + id).c_str(), &run)) { changed = true; }
        if (!inst && ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power versus time of TETRA bursts (mobile stations on the uplink,\n"
                              "or a base station in discontinuous mode) through a 25 kHz filter.\n"
                              "Separate tap, not shown on the waterfall. The frequency must be\n"
                              "inside the SDR bandwidth."));
        }
        // DMO / TETRA VFO: bursts on the frequency of the TETRA VFO (direct mode, or a
        // base station in discontinuous mode); a cell's downlink there is continuous
        std::string srcNames = std::string(ui_text::T("Uplink (SYSINFO)")) + '\0' + ui_text::T("Manual frequency") + '\0' +
                               ui_text::T("DMO (TETRA VFO)") + '\0' + '\0';
        const char* srcTips[3] = {
            ui_text::T("Mobile stations of the cell: uplink frequency from SYSINFO and the duplex table."),
            ui_text::T("Transmit frequency of the station under test, any frequency inside the\nSDR bandwidth: for a mobile station its uplink frequency, for a base\nstation in discontinuous mode its downlink frequency."),
            ui_text::T("Bursts on the frequency of the TETRA VFO: direct mode (DMO),\nor a base station in discontinuous mode.")
        };
        if (tw::Segmented(("_ba_src_" + id).c_str(), &st.source, srcNames.c_str(), srcTips)) { changed = true; reset(); }
        if (st.source == 1) {
            tw::SameNext();
            ImGui::SetNextItemWidth((std::min)(width, 120.0f * style::uiScale));
            if (ImGui::InputDouble(("MHz##_ba_mhz_" + id).c_str(), &st.manualMHz, 0.0125, 0.1, "%.4f")) { changed = true; reset(); }
            if (ImGui::IsItemHovered()) {
                if (ulFreq > 1e6) { ImGui::SetTooltip(ui_text::T("Mobile station: uplink frequency. Uplink of the cell (SYSINFO): %.4f MHz"), ulFreq / 1e6); }
                else { ImGui::SetTooltip("%s", ui_text::T("Mobile station: uplink frequency.")); }
            }
            tw::SameTextDisabled("%s", ui_text::T("transmit frequency of the station under test (MS: uplink)"));
        }
        double f = st.source == 0 ? ulFreq : st.source == 1 ? st.manualMHz * 1e6 : vfoFreq;
        // manual frequency: the field shows it already
        if (f > 1e6 && st.source != 1) { tw::Text("%s", ui_text::T("Frequency:")); tw::SameTextColored(val, "%.4f MHz", f / 1e6); }
        if (st.source == 2 && knownCarrier.load() && get().continuous) {
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
            ImGui::TextColored(warn, "%s", ui_text::T("Continuous carrier on the TETRA VFO (downlink of the cell): no bursts here. For mobile stations of the cell choose Uplink (SYSINFO)."));
            ImGui::PopTextWrapPos();
        }
        if (!run) {
            tw::TextDisabled("%s", ui_text::T("Ramp-up/down, burst length, ripple and power outside\nthe burst, averaged over the last bursts, with a time mask."));
            return changed;
        }
        if (!status.empty()) { tw::TextColored(warn, "%s", status.c_str()); }
        ImGui::SetNextItemWidth((std::min)(width * 0.5f, 110.0f * style::uiScale));
        if (ImGui::InputInt(ui_text::L("Averages", "_ba_avg_" + id).c_str(), &st.averages, 5, 20)) { st.averages = std::clamp(st.averages, 1, 500); changed = true; }
        tw::SameNext();
        if (tw::SameButtonOrFull(ui_text::L("Reset", "_ba_rst_" + id).c_str())) { reset(); }
        setAverages(st.averages);
        setTransients(st.transients);
        if (!inst) {
            std::string l0 = ui_text::L("Overload check", "_ba_ovl_" + id), l1 = ui_text::L("Ramp spectrum", "_ba_tr_" + id);
            tw::CheckRow row;
            row.add(l0.c_str(), &st.overloadCheck);
            row.add(l1.c_str(), &st.transients);
            if (row.draw(ui_text::T("Also:")) >= 0) { changed = true; reset(); }
        }

        TetraBurstResult r = get();
        if (r.state == 0) { tw::TextDisabled("%s", ui_text::T("waiting for samples...")); return changed; }
        if (!inst) {
            drawFloorLine(r, levelCal);
            drawFloorHistory(id, width, pal, st, levelCal, changed);
        }
        bool cal = levelCal != 0.0f;
        // floor and peak of the tap (instrument view: page "transients & noise")
        auto floorPeak = [&]() {
            tw::Text("%s", ui_text::T("Floor:")); tw::SameTextColored(val, cal ? "%.1f dBm" : "%.1f dBFS", r.floorDbfs + levelCal);
            tw::SameText("%s", ui_text::T(" peak")); tw::SameTextColored(val, cal ? "%.1f dBm" : "%.1f dBFS", r.topDbfs + levelCal);
        };
        if (!inst) { floorPeak(); }
        if (r.state == 1) {
            tw::TextColored(warn, r.continuous ? ui_text::T("No bursts: continuous carrier or noise only") : ui_text::T("No bursts detected (waiting for a transmission)"));
        }
        tw::Text("%s", ui_text::T("Bursts:")); tw::SameTextColored(val, ui_text::T("%llu full slot"), (unsigned long long)r.nFull);
        tw::SameTextColored(val, ui_text::T(" %llu half slot"), (unsigned long long)r.nHalf);
        tw::SameTextColored(val, "(%.1f/s)", r.burstsPerSec);   // one segment: wraps as a whole
        if (r.state == 2 && hasDlTap()) {
            tw::Text("%s", ui_text::T("Overload check:"));
            if (!r.desenseValid) { tw::SameTextDisabled("%s", ui_text::T("collecting bursts...")); }
            else if (r.desenseDb > 1.0f) {
                tw::SameTextColored(bad, ui_text::T("RECEIVER OVERLOADED - results invalid"));
                tw::TextColored(bad, ui_text::T("Downlink drops %.1f dB during the bursts. Increase the distance,\nadd an attenuator or use a coupler and dummy load."), r.desenseDb);
            }
            else { tw::SameTextColored(good, "OK"); tw::SameTextDisabled(ui_text::T("(downlink %+.1f dB during bursts)"), -r.desenseDb); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("The downlink of the cell is continuous. If it gets weaker while a burst\n"
                                  "is received, the strong burst compresses the receiver (analog, before\n"
                                  "the ADC - lowering the gain in the software may not be enough).\n"
                                  "Limit: 1 dB, averaged over the last 20 bursts."));
            }
        }
        if (r.state == 2) { drawLinearity(id, width, r, st, gainHeld, changed); }
        // instrument view: the results in pages instead of one long list (no scroll bar)
        bool pgMask = true, pgTrans = true, pgMod = true;
        if (inst) {
            std::string pgNames = std::string(ui_text::T("Time mask")) + '\0' + ui_text::T("Transients & noise") + '\0' +
                                  ui_text::T("Modulation & frequency") + '\0' + '\0';
            const char* pgTips[3] = {
                ui_text::T("Power versus time: burst power, length, ramps, ripple, power outside\nthe burst, time mask (TS 100 392-2 6.4.5)."),
                ui_text::T("Peak at +-25 kHz during the ramps (TS 100 394-1 8.4), ramp spectrum,\nnoise between the bursts and its history."),
                ui_text::T("Modulation accuracy and frequency error of the uplink bursts\n(TS 100 394-1 10.1.3, 10.2.1).")
            };
            st.page = std::clamp(st.page, 0, 2);
            if (tw::Segmented(("_ba_pg_" + id).c_str(), &st.page, pgNames.c_str(), pgTips)) { changed = true; }
            pgMask = st.page == 0;
            pgTrans = st.page == 1;
            pgMod = st.page == 2;
        }
        if (r.profileDbc.empty()) { return changed; }

        auto mark = [&](bool ok) { return ok ? good : bad; };
        if (pgMask) {
            tw::Text("%s", ui_text::T("Burst power:")); tw::SameTextColored(val, cal ? "%.1f dBm" : "%.1f dBFS", r.powerDbfs + levelCal);
            tw::SameTextDisabled(r.fromHalf ? ui_text::T("(avg. of %d half-slot bursts)") : ui_text::T("(avg. of %d bursts)"), r.averaged);
            const double nominal = r.fromHalf ? 103.0 : 231.0;   // control / normal uplink burst, symbols
            tw::Text("%s", ui_text::T("Length (-3 dB):"));
            if (!std::isnan(r.lengthSym)) {
                tw::SameTextColored(val, ui_text::T("%.1f sym = %.2f ms"), r.lengthSym, r.lengthSym / SYM * 1e3);
                tw::SameTextDisabled(ui_text::T("(nominal %.0f sym)"), nominal);
            }
            if (st.stdMask) { drawStdMask(id, r, st, levelCal); }
            tw::Text("%s", ui_text::T("Ramp up:"));
            if (!std::isnan(r.riseSym)) { tw::SameTextColored(mark(r.riseSym <= st.maskRampSym), ui_text::T("%.1f sym (%.0f us)"), r.riseSym, r.riseSym / SYM * 1e6); }
            else { tw::SameTextDisabled("--"); }
            tw::SameText("%s", ui_text::T(" down:"));
            if (!std::isnan(r.fallSym)) { tw::SameTextColored(mark(r.fallSym <= st.maskRampSym), ui_text::T("%.1f sym (%.0f us)"), r.fallSym, r.fallSym / SYM * 1e6); }
            else { tw::SameTextDisabled("--"); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Time from -20 dBc to -1 dBc (ramp up) and from -1 dBc to -20 dBc (ramp down).")); }
            tw::Text("%s", ui_text::T("Ripple (useful part):"));
            if (!std::isnan(r.ripplePosDb)) {
                bool ok = r.ripplePosDb <= st.maskRippleDb && -r.rippleNegDb <= st.maskRippleDb;
                tw::SameTextColored(mark(ok), "%+.2f / %+.2f dB", r.ripplePosDb, r.rippleNegDb);
            }
            tw::Text("%s", ui_text::T("Outside the burst:"));
            if (!std::isnan(r.offBeforeDbc)) {
                bool limited = !std::isnan(r.floorDbc) && r.offBeforeDbc < r.floorDbc + 3.0f;
                tw::SameTextColored(limited ? val : mark(r.offBeforeDbc <= st.maskOffDbc), ui_text::T("%.1f dBc before"), r.offBeforeDbc);
                if (!std::isnan(r.offAfterDbc)) { tw::SameTextColored(limited ? val : mark(r.offAfterDbc <= st.maskOffDbc), ui_text::T("%.1f dBc after"), r.offAfterDbc); }
                if (limited) { tw::SameTextDisabled("%s", ui_text::T("(at the floor)")); }
            }
            if (inst) {
                // the settings above the graph; the graph takes the height that is left
                drawMaskSettings(id, st, changed);
                float hAvail = ImGui::GetContentRegionAvail().y - ImGui::GetStyle().ItemSpacing.y;
                drawProfile(id, width, pal, r, st, std::clamp(hAvail, 60.0f * style::uiScale, 200.0f * style::uiScale));
            }
            else { drawProfile(id, width, pal, r, st, 200.0f * style::uiScale); }
        }
        if (pgTrans) {
            if (inst) { floorPeak(); drawFloorLine(r, levelCal); }
            if (st.transients) { drawModAcp(r, st, f); drawTransientPeak(r, st); drawTransients(id, width, r); }
            else if (inst) { tw::TextDisabled("%s", ui_text::T("Ramp spectrum is off (softkey).")); }
            if (inst) { drawFloorHistory(id, width, pal, st, levelCal, changed); }
        }
        if (pgMod) {
            if (inst && !r.ulVem.on) { tw::TextDisabled("%s", ui_text::T("Measured for mobile stations only (Time mask settings: Station).")); }
            drawUlVem(r, f, fref);
        }
        if (!inst) { drawMaskSettings(id, st, changed); }
        return changed;
    }

private:
    // settings of the time mask (user mask, standard mask, station, transmit power)
    void drawMaskSettings(const std::string& id, TetraBurstSettings& st, bool& changed) {
        if (ImGui::TreeNode(ui_text::L("Time mask settings", "_ba_mask_" + id).c_str())) {
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(ui_text::L("Ripple +- dB", "_ba_mr_" + id).c_str(), &st.maskRippleDb, 0.1f, 0.5f, "%.1f")) { st.maskRippleDb = std::clamp(st.maskRippleDb, 0.1f, 10.0f); changed = true; }
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(ui_text::L("Outside dBc", "_ba_mo_" + id).c_str(), &st.maskOffDbc, 1.0f, 5.0f, "%.0f")) { st.maskOffDbc = std::clamp(st.maskOffDbc, -90.0f, -10.0f); changed = true; }
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(ui_text::L("Ramp max. sym", "_ba_mrs_" + id).c_str(), &st.maskRampSym, 0.5f, 2.0f, "%.1f")) { st.maskRampSym = std::clamp(st.maskRampSym, 0.5f, 40.0f); changed = true; }
            tw::TextDisabled("%s", ui_text::T("User mask (ripple, outside level, -20/-1 dBc ramp time)."));
            if (tw::Toggle(ui_text::L("Check against TS 100 392-2 6.4.5", "_ba_std_" + id).c_str(), &st.stdMask)) { changed = true; }
            std::string staNames = std::string(ui_text::T("Mobile station (uplink)")) + '\0' + ui_text::T("Base station, discontinuous") + '\0' + '\0';
            ImGui::SetNextItemWidth(200.0f * style::uiScale);
            if (ImGui::Combo(ui_text::L("Station", "_ba_sta_" + id).c_str(), &st.station, staNames.c_str())) { changed = true; }
            if (tw::Toggle(ui_text::L("MS power class 4 / 4L", "_ba_c4_" + id).c_str(), &st.msClass4)) { changed = true; }
            if (tw::Toggle(ui_text::L("Transmit power known", "_ba_pk_" + id).c_str(), &st.msPowerKnown)) { changed = true; }
            if (st.msPowerKnown) {
                tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
                ImGui::SetNextItemWidth(90.0f * style::uiScale);
                if (ImGui::InputFloat(("dBm##_ba_pw_" + id).c_str(), &st.msPowerDbm, 1.0f, 3.0f, "%.1f")) { st.msPowerDbm = std::clamp(st.msPowerDbm, -30.0f, 50.0f); changed = true; }
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Output power of the mobile or base station at its antenna (e.g. 12.6 dBm for\n"
                                  "18 mW, 32.6 dBm for 1.8 W). Over the air the received level depends on the path,\n"
                                  "so the absolute limit of TS 100 394-1 7.1.1.2 / 7.1.2.2 / 7.1.4.2 (no requirement\n"
                                  "below -36 dBm: power outside the burst, switching transients) can only be\n"
                                  "converted to dBc with this value."));
            }
            ImGui::TreePop();
        }
    }

    static const size_t RING = 1 << 18;   // 1.8 s

    // modulation accuracy (TS 100 394-1 10.1.1 / 10.1.3, limits 7.3.1.2) and frequency error
    // (10.2.1, limit 7.3.2.2) of the uplink bursts, model of TS 100 392-2 6.6.1.2
    void drawUlVem(const TetraBurstResult& r, double tapHz, const TetraBurstFreqRef& fref) {
        const TetraBurstResult::UlVem& u = r.ulVem;
        if (!u.on) { return; }
        ImVec4 val = tc::val(), good = tc::good(), bad = tc::bad(), warn = tc::warn();
        auto mark = [&](bool ok) { return ok ? good : bad; };
        tw::Text("%s", ui_text::T("Modulation accuracy (TS 100 394-1 10.1.3):"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Vector error of every uplink burst (TS 100 392-2 6.6.1.2): symbol time,\n"
                              "frequency, residual carrier C0 and amplitude C1 are removed, amplitude\n"
                              "changes over the burst stay in the error. Limits (TS 100 394-1 7.3.1.2):\n"
                              "RMS 10 %% in every burst, peak 30 %% in every symbol, C0 5 %%.\n"
                              "Statistics over the last %d bursts (10.1.3: 200 bursts). The standard\n"
                              "measures normal uplink bursts with training sequence 1 (10.1.1); other\n"
                              "bursts (training sequence 2, control bursts) are shown apart, no verdict.\n"
                              "The standard measures bursts with known content (test mode); over the\n"
                              "air the ideal symbols S(k) come from the decoded blocks (CRC checked)\n"
                              "or, e.g. for speech, from the symbol decisions. Bursts with decisions\n"
                              "are shown separately: a wrong decision hides a part of the error."),
                              TetraBurstResult::UlVem::TARGET);
        }
        if (u.n == 0) {
            tw::TextDisabled("%s", ui_text::T("  waiting for uplink bursts with training sequence..."));
            if (u.rejected > 0) { tw::SameTextDisabled(ui_text::T("(%llu rejected)"), (unsigned long long)u.rejected); }
            return;
        }
        tw::Text("%s", ui_text::T("  Bursts:")); tw::SameTextColored(val, "%d/%d", u.n, TetraBurstResult::UlVem::TARGET);
        tw::SameTextDisabled("NUB %d (TS1 %d, TS2 %d) CB %d", u.nNub1 + u.nNub2, u.nNub1, u.nNub2, u.nCb);
        if (u.rejected > 0) { tw::SameTextDisabled(ui_text::T("| %llu rejected"), (unsigned long long)u.rejected); }
        if (!u.cellKnown) { tw::TextColored(warn, ui_text::T("  Cell not decoded yet: S(k) from symbol decisions only.")); }
        auto part = [&](const TetraBurstResult::UlVem::Part& p, const char* name, bool verdict) {
            tw::Text("  %s", name); tw::SameTextColored(val, "%d", p.n);
            if (p.n == 0) { return; }
            ImVec4 cr = verdict ? mark(p.rmsMax < 0.10) : val, cp = verdict ? mark(p.peakMax < 0.30) : val, cc = verdict ? mark(p.c0Max < 0.05) : val;
            tw::Text("    RMS"); tw::SameTextColored(val, "%.1f %%", p.rmsMean * 100.0); tw::SameTextDisabled("%s", ui_text::T("mean,"));
            tw::SameTextColored(cr, "%.1f %%", p.rmsMax * 100.0); tw::SameTextDisabled(ui_text::T("max (< 10 %%)"));
            tw::Text("%s", ui_text::T("    peak")); tw::SameTextColored(cp, "%.1f %%", p.peakMax * 100.0); tw::SameTextDisabled(ui_text::T("at SN %d (< 30 %%)"), p.peakMaxSym);
            tw::SameText(" C0"); tw::SameTextColored(cc, "%.1f %%", p.c0Max * 100.0); tw::SameTextDisabled(ui_text::T("max (< 5 %%)"));
        };
        part(u.chk, ui_text::T("NUB TS1, S(k) CRC-checked:"), true);
        part(u.dec, ui_text::T("NUB TS1, S(k) from decisions:"), false);
        if (u.dec.n > 0) { tw::TextDisabled("%s", ui_text::T("    indicative (e.g. speech, partly decoded blocks), no verdict")); }
        part(u.oth, ui_text::T("Other bursts (TS2, CB):"), false);
        if (u.oth.n > 0) { tw::TextDisabled("%s", ui_text::T("    not measured by 10.1.1, no verdict")); }
        if (u.decisionOver > 0) {
            tw::TextColored(warn, ui_text::T("    %d burst(s) from decisions with a peak above 30 %%: decisions uncertain"), u.decisionOver);
        }

        tw::Text("%s", ui_text::T("Frequency error (TS 100 394-1 10.2.1):"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("df of every burst from the fitted frequency, relative to the analysed\n"
                              "uplink frequency, every burst type. Limit for a mobile station\n"
                              "(7.3.2.2): +-100 Hz in any burst, against the signals received from the\n"
                              "base station (TS 100 392-2 7.8 a): the mobile station follows the cell.\n"
                              "Against the nominal frequency the errors of the base station and of the\n"
                              "SDR are included: shown only.\n"
                              "MS vs. BS: the downlink of the cell is received with the same SDR, so\n"
                              "its error, scaled to the uplink frequency, is subtracted. What remains\n"
                              "is the error of the MS relative to the base station; the errors of the\n"
                              "SDR cancel, no external reference is needed. This value is judged."));
        }
        const bool ref = fref.freqRef != 0;
        tw::Text(ui_text::T("  vs. %.4f MHz:"), tapHz / 1e6);
        tw::SameTextColored(val, "%+.1f Hz", u.freqMean); tw::SameTextDisabled("%s", ui_text::T("mean, std"));
        tw::SameTextColored(val, "%.1f Hz", u.freqStd); tw::SameTextDisabled("%s", ui_text::T(", max |df|"));
        tw::SameTextColored(val, "%.1f Hz", u.freqMaxAbs);
        if (ref) { tw::SameTextDisabled("%s", ui_text::T("(includes the error of the base station)")); }
        else { tw::SameTextDisabled("%s", ui_text::T("(indicative: SDR internal reference)")); }
        if (fref.dlValid && fref.dlFreqHz > 1e6 && tapHz > 1e6) {
            double sdr = fref.dlErrHz * tapHz / fref.dlFreqHz;
            double worst = (std::max)(std::fabs(u.freqHi - sdr), std::fabs(u.freqLo - sdr));   // any burst
            tw::Text("%s", ui_text::T("  MS vs. BS:")); tw::SameTextColored(val, "%+.1f Hz", u.freqMean - sdr);
            tw::SameTextDisabled("%s", ui_text::T(", max |df|")); tw::SameTextColored(mark(worst <= 100.0), "%.1f Hz", worst);
            tw::SameTextDisabled(ui_text::T("(+-100 Hz; downlink error %+.1f Hz removed)"), fref.dlErrHz);
        }
        else { tw::TextDisabled("%s", ui_text::T("  MS vs. BS: needs the downlink of the cell in the SDR span (limit +-100 Hz).")); }
    }

    // time mask of TS 100 392-2 V3.10.1 6.4.5 (figure 6.3, table 6.8) on the
    // averaged profile (TS 100 394-1 V4.1.1 8.1.1.1 b1 / 8.1.1.2 b1: average power
    // vs. time over the bursts)
    void drawStdMask(const std::string& id, const TetraBurstResult& r, const TetraBurstSettings& st, float levelCal) {
        (void)id;
        ImVec4 val = tc::val(), good = tc::good(), bad = tc::bad();
        const auto& p = r.profileDbc;
        const int n = (int)p.size();
        if (n < 100) { return; }
        const double s8 = r.fs / SYM;
        // durations in symbols: t1, t2, t3
        int t1 = 16, t2 = r.fromHalf ? 103 : 231, t3 = 15;
        if (st.station == 1) { t1 = 7; t2 = 246; t3 = 7; }
        // -3 dB points of the averaged profile, burst centre, SN0 / SNmax
        int a = (int)std::lround(r.preS * r.fs);
        a = std::clamp(a, 1, n - 2);
        int b = n - 1;
        while (b > a && p[b] < -3.0f) { b--; }
        if (b <= a + 20) { return; }
        double c = 0.5 * (a + b);
        double sn0 = c - 0.5 * t2 * s8, snmax = c + 0.5 * t2 * s8;
        // mobile station: SN0 from the training sequences of the averaged bursts
        // (symbol time); without a decoded burst, and for a base station, the
        // useful part is centred between the -3 dB points
        const bool symTimed = st.station == 0 && !std::isnan(r.sn0S);
        if (symTimed) { sn0 = r.sn0S * r.fs; snmax = sn0 + t2 * s8; }
        int i1 = (int)std::floor(sn0 - t1 * s8), i3 = (int)std::ceil(snmax + t3 * s8);
        // Lmin: BS -40 dBc, MS -70 dBc (TS 100 392-2 6.4.5.1 / 6.4.5.2); TS 100 394-1
        // 7.1.1.2 / 7.1.2.2: no requirement below -36 dBm, for MS and BS (needs dBm).
        // Over the air the received level says nothing about the output power
        // (path loss), so the -36 dBm rule takes the transmit power entered by the user.
        (void)levelCal;
        float lmin = st.station == 1 ? -40.0f : -70.0f;
        if (st.msPowerKnown) { lmin = (std::max)(lmin, -36.0f - st.msPowerDbm); }
        float pkT1 = -200.0f, pkT3 = -200.0f, outBefore = -200.0f, outAfter = -200.0f;
        for (int k = 0; k < n; k++) {
            if (k < i1) { outBefore = (std::max)(outBefore, p[k]); }
            else if (k < (int)sn0) { pkT1 = (std::max)(pkT1, p[k]); }
            else if (k > (int)snmax && k <= i3) { pkT3 = (std::max)(pkT3, p[k]); }
            else if (k > i3) { outAfter = (std::max)(outAfter, p[k]); }
        }
        bool haveAfter = i3 < n - 1, haveBefore = i1 > 0;
        float fl = std::isnan(r.floorDbc) ? -200.0f : r.floorDbc;
        bool floorLimited = fl + 3.0f > lmin;
        tw::Text("%s", ui_text::T("Time mask (TS 100 392-2 6.4.5):"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Table 6.8 / figure 6.3: ramp-up within t1 = %d symbols before SN0, ramp-down\n"
                              "within t3 = %d symbols after SNmax (useful part t2 = %d symbols). During t1\n"
                              "at most +6 dBc, during t3 at most +3 dBc, outside the mask at most Lmin\n"
                              "(%s). Averaged power profile through the TETRA filter."),
                              t1, t3, t2, st.station == 1 ? ui_text::T("BS: -40 dBc or -36 dBm, whichever is greater;\n"
                              "-36 dBm is applied to the transmit power entered under Time mask settings") :
                              ui_text::T("MS: -70 dBc or -36 dBm, whichever is greater;\n"
                              "-36 dBm is applied to the transmit power entered under Time mask settings"));
        }
        bool okT1 = pkT1 <= 6.0f, okT3 = pkT3 <= 3.0f;
        tw::Text("%s", ui_text::T("  during t1:")); tw::SameTextColored(okT1 ? good : bad, "%+.1f dBc", pkT1); tw::SameTextDisabled("%s", ui_text::T("(<= +6)"));
        tw::SameText(" t3:"); tw::SameTextColored(okT3 ? good : bad, "%+.1f dBc", pkT3); tw::SameTextDisabled("%s", ui_text::T("(<= +3)"));
        tw::Text("%s", ui_text::T("  outside:"));
        auto out = [&](bool have, float v, const char* what) {
            if (!have) { tw::SameTextDisabled("%s --", what); return; }
            if (floorLimited && v <= fl + 3.0f) { tw::SameTextColored(val, "%s %.1f dBc", what, v); tw::SameTextDisabled("%s", ui_text::T("(floor)")); }
            else { tw::SameTextColored(v <= lmin ? good : bad, "%s %.1f dBc", what, v); }
        };
        out(haveBefore, outBefore, ui_text::T("before"));
        out(haveAfter, outAfter, ui_text::T(" after"));
        tw::SameTextDisabled("(Lmin %.0f dBc)", lmin);
        if (st.station == 0 && !st.msPowerKnown) {
            tw::TextDisabled("%s", ui_text::T("  Lmin -70 dBc: enter the transmit power (Time mask settings) for the -36 dBm rule."));
        }
        if (st.station == 0 && !symTimed) {
            tw::TextDisabled("%s", ui_text::T("  No burst decoded: SN0 / SNmax estimated from the -3 dB points."));
        }
        if (floorLimited) {
            tw::TextDisabled(ui_text::T("  Measurement floor %.0f dBc is above Lmin: 'outside' can only be checked down to the floor."), fl);
        }
    }

    // Linearity check without a downlink reference: the averaged burst power has to
    // drop by exactly the attenuation added in front of the SDR (receiver gain held).
    // A smaller drop means the receiver was compressed at the higher level.
    static constexpr int LIN_MIN_BURSTS = 20;
    int linState = 0;          // 0 idle, 1 reference taken, 2 collecting after the change, 3 result
    float linRef = NAN, linDelta = NAN;
    bool linSawReset = false;

    void drawLinearity(const std::string& id, float width, const TetraBurstResult& r, TetraBurstSettings& st, bool gainHeld, bool& changed) {
        (void)width;
        ImVec4 good = tc::good(), bad = tc::bad(), warn = tc::warn(), val = tc::val();
        tw::Text("%s", ui_text::T("Linearity check:"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Shows whether the receiver is overloaded by the bursts (over the air there is\n"
                              "no downlink reference): note the burst power, add the attenuation step in\n"
                              "front of the SDR (external attenuator), then the power has to drop by the\n"
                              "same amount within +-0.5 dB. A smaller drop: the receiver was compressed\n"
                              "at the higher level - keep the attenuation and check again.\n"
                              "The receiver gain must stay held and the mobile must not change its power\n"
                              "(power control) during the check."));
        }
        if (!gainHeld) {
            tw::SameTextColored(warn, ui_text::T("hold the receiver gain first"));
            linState = 0;
            return;
        }
        bool enough = r.averaged >= (std::min)(LIN_MIN_BURSTS, st.averages);
        switch (linState) {
        case 0:
            if (!enough) { tw::SameTextDisabled(ui_text::T("collecting bursts (%d/%d)"), r.averaged, (std::min)(LIN_MIN_BURSTS, st.averages)); break; }
            if (tw::SameSmallButton(ui_text::L("Note level", "_ba_lin0_" + id).c_str())) { linRef = r.powerDbfs; linState = 1; }
            break;
        case 1:
            tw::SameTextDisabled(ui_text::T("reference %.1f dBFS"), linRef);
            tw::TextDisabled("%s", ui_text::T("  Add"));
            ImGui::SameLine();
            ImGui::SetNextItemWidth(80.0f * style::uiScale);
            if (ImGui::InputFloat(("dB##_ba_linstep_" + id).c_str(), &st.linStepDb, 1.0f, 5.0f, "%.1f")) { st.linStepDb = std::clamp(st.linStepDb, 3.0f, 30.0f); changed = true; }
            tw::SameTextDisabled("%s", ui_text::T("in front of the SDR, then:"));
            if (ImGui::SmallButton(ui_text::L("Attenuator added", "_ba_lin1_" + id).c_str())) { reset(); linState = 2; linSawReset = false; }
            if (tw::SameSmallButton(ui_text::L("Cancel", "_ba_linc_" + id).c_str())) { linState = 0; }
            break;
        case 2:
            // the reset is done by the worker: wait until the average has restarted
            if (r.averaged < (std::min)(LIN_MIN_BURSTS, st.averages)) { linSawReset = true; }
            if (!linSawReset || r.averaged < (std::min)(LIN_MIN_BURSTS, st.averages)) {
                tw::SameTextDisabled(ui_text::T("collecting bursts (%d/%d)"), r.averaged, (std::min)(LIN_MIN_BURSTS, st.averages));
                if (tw::SameSmallButton(ui_text::L("Cancel", "_ba_linc2_" + id).c_str())) { linState = 0; }
                break;
            }
            linDelta = linRef - r.powerDbfs;
            linState = 3;
            [[fallthrough]];
        case 3: {
            float e = linDelta - st.linStepDb;
            if (std::fabs(e) <= 0.5f) {
                tw::SameTextColored(good, ui_text::T("OK - linear"));
                tw::SameTextDisabled(ui_text::T("(dropped %.1f dB for %.1f dB)"), linDelta, st.linStepDb);
            }
            else if (e < 0.0f) {
                tw::SameTextColored(bad, ui_text::T("RECEIVER COMPRESSED"));
                tw::TextColored(bad, ui_text::T("  The power dropped only %.1f dB for %.1f dB: the level before was too high.\n"
                                     "  Keep the attenuation and check again with one more step."), linDelta, st.linStepDb);
            }
            else {
                tw::SameTextColored(warn, ui_text::T("not conclusive"));
                tw::TextColored(warn, ui_text::T("  The power dropped %.1f dB for %.1f dB: the mobile changed its power\n"
                                      "  (power control) or the attenuator value is wrong - repeat."), linDelta, st.linStepDb);
            }
            tw::Text("%s", ui_text::T("  now:")); tw::SameTextColored(val, "%.1f dBFS", r.powerDbfs);
            if (tw::SameSmallButton(ui_text::L("Check again", "_ba_lin3_" + id).c_str())) { linState = 0; }
            break;
        }
        }
    }

    // peak at +-25 kHz over the ramps: TS 100 394-1 V4.1.1 8.4 (peak of each burst,
    // averaged over the bursts) is judged against the limit of 7.1.4.2; the
    // maximum hold of TS 100 392-2 V3.10.1 6.4.2.2.2 is shown as well
    void drawTransientPeak(const TetraBurstResult& r, const TetraBurstSettings& st) {
        if (!r.transPeakValid) { return; }
        ImVec4 good = tc::good(), bad = tc::bad(), warn = tc::warn(), val = tc::val();
        float lim = (st.station == 0 && st.msClass4) ? -45.0f : -50.0f;
        if (st.msPowerKnown) { lim = (std::max)(lim, -36.0f - st.msPowerDbm); }
        float fl = r.transPeakFloorDbc;
        tw::Text("%s", ui_text::T("Switching transients (peak, +-25 kHz):"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Peak power through the TETRA filter at -25 / +25 kHz over the ramp-up and\n"
                              "ramp-down periods, relative to the channel power of the useful part.\n"
                              "First line: peak of each burst, averaged over the bursts (TS 100 394-1 8.4),\n"
                              "judged against the limit. Second line: maximum hold since the last reset\n"
                              "(TS 100 392-2 6.4.2.2.2), above the limit marked as a warning.\n"
                              "Limit (TS 100 394-1 7.1.4.2): -45 dBc for MS power classes 4 / 4L, -50 dBc\n"
                              "otherwise (never stricter than -36 dBm: applied to the transmit power\n"
                              "entered under Time mask settings)."));
        }
        auto cell = [&](float v, const ImVec4& over) {
            bool atFloor = !std::isnan(fl) && v <= fl + 3.0f;
            tw::SameTextColored(atFloor ? val : (v <= lim ? good : over), "%.1f", v);
        };
        tw::Text("%s", ui_text::T("  mean up:")); cell(r.transPeakAvgDbc[0][0], bad); tw::SameText("/"); cell(r.transPeakAvgDbc[0][1], bad);
        tw::SameText("%s", ui_text::T(" down:")); cell(r.transPeakAvgDbc[1][0], bad); tw::SameText("/"); cell(r.transPeakAvgDbc[1][1], bad);
        tw::SameTextDisabled(ui_text::T("dBc (limit %.0f, floor %.0f)"), lim, std::isnan(fl) ? 0.0f : fl);
        tw::Text("%s", ui_text::T("  max hold up:")); cell(r.transPeakDbc[0][0], warn); tw::SameText("/"); cell(r.transPeakDbc[0][1], warn);
        tw::SameText("%s", ui_text::T(" down:")); cell(r.transPeakDbc[1][0], warn); tw::SameText("/"); cell(r.transPeakDbc[1][1], warn);
        tw::SameTextDisabled("dBc");
    }

    void drawFloorLine(const TetraBurstResult& r, float levelCal) {
        bool cal = levelCal != 0.0f;
        tw::Text("%s", ui_text::T("Noise between bursts:"));
        if (!std::isnan(r.gapDbfs)) { tw::SameTextColored(tc::val(), cal ? "%.1f dBm" : "%.1f dBFS", r.gapDbfs + levelCal); }
        else { tw::SameTextDisabled(knownCarrier.load() && r.continuous ? ui_text::T("-- (continuous carrier, no gaps)") : "--"); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power in the 25 kHz channel while nobody transmits (1 ms away from all\n"
                              "bursts). On the uplink of a repeater this is its receive noise and\n"
                              "interference - a rise means something disturbs the repeater's receiver.\n"
                              "Limited by the noise of the SDR; set an alarm under Alarms."));
        }
    }

    void drawFloorHistory(const std::string& id, float width, const TetraConstellationView::Palette& pal,
                          TetraBurstSettings& st, float levelCal, bool& changed) {
        if (floorHist.size() < 2) { return; }
        if (ImGui::TreeNode(ui_text::L("Noise history", "_ba_fh_" + id).c_str())) {
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::Combo(ui_text::L("Span", "_ba_fhs_" + id).c_str(), &st.floorSpan, "10 min\0" "1 h\0" "6 h\0" "24 h\0")) { changed = true; }
            static const int spans[4] = { 600, 3600, 6 * 3600, 24 * 3600 };
            int span = spans[std::clamp(st.floorSpan, 0, 3)];
            const float h = 110.0f * style::uiScale, lm = 40.0f * style::uiScale;
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            width = (std::min)(width, ImGui::GetContentRegionAvail().x);   // indented by the tree node
            ImGui::InvisibleButton(("##_ba_fhp_" + id).c_str(), ImVec2(width, h));
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(p0, ImVec2(p0.x + width, p0.y + h), pal.bg);
            dl->AddRect(p0, ImVec2(p0.x + width, p0.y + h), pal.border);
            ImRect pr(ImVec2(p0.x + lm, p0.y + 4), ImVec2(p0.x + width - 4, p0.y + h - 16.0f * style::uiScale));
            time_t now = time(nullptr);
            double t0 = (double)now - span, t1 = (double)now;
            int cols = (std::max)(1, (int)pr.GetWidth());
            std::vector<float> mx(cols, -INFINITY), mean(cols, 0.0f);
            std::vector<int> n(cols, 0);
            for (auto it = floorHist.rbegin(); it != floorHist.rend() && (double)it->first >= t0; ++it) {
                int k = (int)(((double)it->first - t0) / (t1 - t0) * cols);
                if (k < 0 || k >= cols) { continue; }
                mx[k] = (std::max)(mx[k], it->second);
                mean[k] += it->second;
                n[k]++;
            }
            float lo = INFINITY, hi = -INFINITY;
            for (int k = 0; k < cols; k++) { if (n[k]) { mean[k] /= n[k]; lo = (std::min)(lo, mean[k]); hi = (std::max)(hi, mx[k]); } }
            if (lo <= hi) {
                lo = std::floor((lo + levelCal - 2.0f) / 5.0f) * 5.0f - levelCal;
                hi = std::ceil((hi + levelCal + 2.0f) / 5.0f) * 5.0f - levelCal;
                auto Y = [&](float v) { return pr.Max.y - (v - lo) / (hi - lo) * pr.GetHeight(); };
                char buf[32];
                float step = (hi - lo) > 20.0f ? 10.0f : 5.0f;
                for (float v = lo; v <= hi + 0.01f; v += step) {
                    dl->AddLine(ImVec2(pr.Min.x, Y(v)), ImVec2(pr.Max.x, Y(v)), pal.grid);
                    snprintf(buf, sizeof(buf), "%.0f", v + levelCal);
                    dl->AddText(ImVec2(p0.x + 3, Y(v) - ImGui::GetFontSize() * 0.5f), pal.text, buf);
                }
                for (int i = 0; i <= 4; i++) {
                    time_t t = (time_t)(t0 + (t1 - t0) * i / 4);
                    struct tm lt;
#ifdef _WIN32
                    localtime_s(&lt, &t);
#else
                    localtime_r(&t, &lt);
#endif
                    strftime(buf, sizeof(buf), "%H:%M", &lt);
                    float tx = pr.Min.x + pr.GetWidth() * i / 4 - ImGui::CalcTextSize(buf).x * 0.5f;
                    dl->AddText(ImVec2(std::clamp(tx, pr.Min.x, pr.Max.x - ImGui::CalcTextSize(buf).x), pr.Max.y + 1), pal.text, buf);
                }
                dl->PushClipRect(pr.Min, pr.Max, true);
                ImU32 lc = ImGui::GetColorU32(ImGuiCol_PlotLines);
                ImU32 mc = (pal.dotBad & 0x00FFFFFF) | 0xA0000000;
                ImVec2 prev;
                bool have = false;
                for (int k = 0; k < cols; k++) {
                    if (!n[k]) { continue; }
                    float x = pr.Min.x + k + 0.5f;
                    if (mx[k] > mean[k] + 0.2f) { dl->AddLine(ImVec2(x, Y(mean[k])), ImVec2(x, Y(mx[k])), mc); }
                    ImVec2 pt(x, Y(mean[k]));
                    if (have && pt.x - prev.x < 4.0f) { dl->AddLine(prev, pt, lc, 1.3f * style::uiScale); }
                    prev = pt;
                    have = true;
                }
                dl->PopClipRect();
            }
            tw::TextDisabled("%s", ui_text::T("Line: mean, red: maximum per pixel."));
            ImGui::TreePop();
        }
    }

    // adjacent channel power due to modulation of a mobile station (TS 100 394-1
    // V4.1.1 7.1.3.2 tables 7.1 / 7.2, method 8.3): useful part of the bursts only
    void drawModAcp(const TetraBurstResult& r, const TetraBurstSettings& st, double freqHz) {
        if (st.station != 0) { return; }
        tw::Text("%s", ui_text::T("Adjacent channel power, useful part (TS 100 394-1 8.3):"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Average power through the TETRA filter at +-25 / +-50 kHz from the nominal\n"
                              "frequency, only between SN0 and SNmax of the decoded normal uplink bursts\n"
                              "(the ramps are judged separately as switching transients), relative to the\n"
                              "power of the same bursts, mean of the last 200 bursts.\n"
                              "Limits (below 700 MHz): 25 kHz -60 dBc (power classes 4 and 4L: -55 dBc),\n"
                              "50 kHz -70 dBc; above 700 MHz -55 / -65 dBc; never below -36 dBm (needs the\n"
                              "transmit power).\n"
                              "+-75 kHz is outside the analysed span. Grey: at the measurement floor.\n"
                              "Orange at 25 kHz: only the limit of power classes 4 and 4L is met."));
        }
        if (r.acpN <= 0) { tw::TextDisabled("%s", ui_text::T("  needs decoded normal uplink bursts")); return; }
        static const char* lbl[4] = { "  -50 kHz", " -25 kHz", " +25 kHz", " +50 kHz" };
        static const int fl[4] = { 0, 1, 3, 4 };
        const float rel = st.msPowerKnown ? -36.0f - st.msPowerDbm : -200.0f;
        const bool above700 = freqHz > 700e6;   // table 7.3 instead of 7.1 / 7.2
        for (int o = 0; o < 4; o++) {
            const float v = r.acpDbc[o];
            const bool near25 = o == 1 || o == 2;
            const float lim = (std::max)(above700 ? (near25 ? -55.0f : -65.0f) : (near25 ? -60.0f : -70.0f), rel);
            const bool atFloor = r.transValid && !std::isnan(r.transFloorDbc[fl[o]]) && v < r.transFloorDbc[fl[o]] + 3.0f;
            ImVec4 col = tc::good();
            if (v > lim) { col = (near25 && v <= (std::max)(-55.0f, rel)) ? tc::warn() : tc::bad(); }
            if (o == 0) { tw::Text("%s", lbl[o]); } else { tw::SameText(lbl[o]); }
            if (atFloor && v > lim) { tw::SameTextDisabled("%.1f", v); }
            else { tw::SameTextColored(col, "%.1f", v); }
        }
        tw::SameTextDisabled(ui_text::T("dBc (%d bursts)"), r.acpN);
    }

    void drawTransients(const std::string& id, float width, const TetraBurstResult& r) {
        if (!ImGui::TreeNodeEx(ui_text::L("Ramp spectrum (switching transients)", "_ba_trn_" + id).c_str(), ImGuiTreeNodeFlags_DefaultOpen)) { return; }
        if (!r.transValid) { tw::TextDisabled("%s", ui_text::T("needs full-slot bursts")); ImGui::TreePop(); return; }
        tw::TextDisabled("%s", ui_text::T("Channel power (TETRA filter) in 1.8 ms windows, dBc\nrelative to the own channel in the middle of the burst."));
        ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX;
        // width: indented by the tree node; height: header and four rows
        float rowH = ImGui::GetTextLineHeight() + 2.0f * ImGui::GetStyle().CellPadding.y;
        if (ImGui::BeginTable(("##_ba_trt_" + id).c_str(), 6, tf, ImVec2((std::min)(width, ImGui::GetContentRegionAvail().x), rowH * 5.0f + 2.0f))) {
            tw::CellScope cells;
            ImGui::TableSetupScrollFreeze(1, 1);
            ImGui::TableSetupColumn(ui_text::T("Window"));
            const char* hdr[5] = { "-50 kHz", "-25 kHz", ui_text::T("own"), "+25 kHz", "+50 kHz" };
            for (int o = 0; o < 5; o++) { ImGui::TableSetupColumn(hdr[o]); }
            ImGui::TableHeadersRow();
            const char* rows[3] = { ui_text::T("ramp up"), ui_text::T("middle"), ui_text::T("ramp down") };
            for (int w = 0; w < 3; w++) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(rows[w]);
                for (int o = 0; o < 5; o++) {
                    ImGui::TableSetColumnIndex(o + 1);
                    float v = r.transDbc[w][o];
                    bool nearFloor = !std::isnan(r.transFloorDbc[o]) && v < r.transFloorDbc[o] + 3.0f;
                    if (o == 2) { ImGui::TextColored(tc::lgrey(), "%.1f", v); }
                    else if (nearFloor) { ImGui::TextDisabled("%.1f", v); }
                    else { ImGui::TextColored(w == 1 ? tc::val() : (v > r.transDbc[1][o] + 6.0f ? tc::warn() : tc::val()), "%.1f", v); }
                }
            }
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextDisabled("%s", ui_text::T("floor"));
            for (int o = 0; o < 5; o++) {
                ImGui::TableSetColumnIndex(o + 1);
                if (!std::isnan(r.transFloorDbc[o])) { ImGui::TextDisabled("%.1f", r.transFloorDbc[o]); } else { ImGui::TextDisabled("--"); }
            }
            ImGui::EndTable();
        }
        tw::TextDisabled(ui_text::T("Orange: ramp window more than 6 dB above the middle (splatter).\nGrey: at the measurement floor. %d bursts."), r.transN);
        ImGui::TreePop();
    }

    void start(double offset, double dlOffset) {
        bool withDl = !std::isnan(dlOffset);
        if (withDl) {
            auto v = sigpath::iqFrontEnd.addVFOs({ name, name + " DL" }, FS, TAP_BW, { offset, dlOffset });
            if (v.size() != 2) { return; }
            rxvfo = v[0];
            dlvfo = v[1];
            curDlOffset = dlOffset;
        }
        else {
            rxvfo = sigpath::iqFrontEnd.addVFO(name, FS, TAP_BW, offset);
            if (!rxvfo) { return; }
        }
        curOffset = offset;
        {
            std::lock_guard<std::mutex> lck(ringMtx);
            ringRaw.assign(RING, std::complex<float>(0.0f, 0.0f));
            ringFilt.assign(RING, std::complex<float>(0.0f, 0.0f));
            ringDl.assign(withDl ? RING : 0, std::complex<float>(0.0f, 0.0f));
            wIdx = 0;
            dlIdx = 0;
            ulFilter.reset();
            dlFilter.reset();
        }
        if (!sinkInit) { sink.init(&rxvfo->out, handler, this); sinkInit = true; }
        else { sink.setInput(&rxvfo->out); }
        if (withDl) {
            if (!dlSinkInit) { dlSink.init(&dlvfo->out, dlHandler, this); dlSinkInit = true; }
            else { dlSink.setInput(&dlvfo->out); }
            dlSink.start();
        }
        sink.start();
        stopFlag = false;
        resetReq.store(true);
        worker = std::thread(&TetraBurstAnalyzer::work, this);
        running = true;
    }

    static void handler(dsp::complex_t* data, int count, void* ctx) {
        TetraBurstAnalyzer* _this = (TetraBurstAnalyzer*)ctx;
        std::lock_guard<std::mutex> lck(_this->ringMtx);
        for (int i = 0; i < count; i++) {
            std::complex<float> v(data[i].re, data[i].im);
            size_t k = (size_t)(_this->wIdx & (RING - 1));
            _this->ringRaw[k] = v;
            _this->ringFilt[k] = _this->ulFilter.step(v);
            _this->wIdx++;
        }
    }

    static void dlHandler(dsp::complex_t* data, int count, void* ctx) {
        TetraBurstAnalyzer* _this = (TetraBurstAnalyzer*)ctx;
        std::lock_guard<std::mutex> lck(_this->ringMtx);
        if (_this->ringDl.empty()) { return; }
        for (int i = 0; i < count; i++) {
            _this->ringDl[(size_t)(_this->dlIdx & (RING - 1))] = _this->dlFilter.step(std::complex<float>(data[i].re, data[i].im));
            _this->dlIdx++;
        }
    }

    void work() {
        const size_t WIN = (size_t)(FS * 0.6);
        TetraBurstDsp dsp;
        auto t0 = std::chrono::steady_clock::now();
        while (true) {
            {
                std::unique_lock<std::mutex> lck(cvMtx);
                if (cv.wait_for(lck, std::chrono::milliseconds(150), [this] { return stopFlag; })) { return; }
            }
            std::vector<std::complex<float>> x, raw, dlAligned;
            uint64_t end;
            {
                std::lock_guard<std::mutex> lck(ringMtx);
                bool withDl = !ringDl.empty();
                end = withDl ? (std::min)(wIdx, dlIdx) : wIdx;
                if (end < WIN) { continue; }
                x.resize(WIN);
                raw.resize(WIN);
                uint64_t s0 = end - WIN;
                for (size_t i = 0; i < WIN; i++) {
                    size_t k = (size_t)((s0 + i) & (RING - 1));
                    x[i] = ringFilt[k];
                    raw[i] = ringRaw[k];
                }
                // downlink on the time line of the (longer-delayed) uplink filter, for the overload check
                const uint64_t dd = (uint64_t)(ulFilter.delay() - dlFilter.delay());
                if (withDl && s0 >= dd) {
                    dlAligned.resize(WIN);
                    for (size_t i = 0; i < WIN; i++) { dlAligned[i] = ringDl[(size_t)((s0 + i - dd) & (RING - 1))]; }
                }
            }
            if (resetReq.exchange(false)) { dsp.reset(); }
            dsp.setUlVem(vemOnReq.load(), vemScrReq.load(), vemSpsReq.load());
            double nowS = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            dsp.process(x, end - WIN, nowS, avgReq.load(), transReq.load() ? &raw : nullptr, ulFilter.delay(), dlAligned.empty() ? nullptr : &dlAligned);
            std::lock_guard<std::mutex> lck(resMtx);
            res = dsp.result();
        }
    }

    void drawProfile(const std::string& id, float width, const TetraConstellationView::Palette& pal, const TetraBurstResult& r, const TetraBurstSettings& st,
                     float h) {
        const float lm = 34.0f * style::uiScale;
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton(("##_ba_prof_" + id).c_str(), ImVec2(width, h));
        bool hovered = ImGui::IsItemHovered();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p0, ImVec2(p0.x + width, p0.y + h), pal.bg);
        dl->AddRect(p0, ImVec2(p0.x + width, p0.y + h), pal.border);
        ImRect pr(ImVec2(p0.x + lm, p0.y + 4), ImVec2(p0.x + width - 6, p0.y + h - 16.0f * style::uiScale));
        const double symPerS = SYM;
        double xs0 = -r.preS * symPerS, xs1 = (r.profileDbc.size() / r.fs - r.preS) * symPerS;
        const float top = 5.0f, bot = -70.0f;
        auto X = [&](double s) { return (float)(pr.Min.x + (s - xs0) / (xs1 - xs0) * pr.GetWidth()); };
        auto Y = [&](float db) { return pr.Min.y + (top - std::clamp(db, bot, top)) / (top - bot) * pr.GetHeight(); };
        char buf[32];
        // a low graph (instrument view, small window) labels every second line only
        const bool every2 = (Y(-10.0f) - Y(0.0f)) < ImGui::GetFontSize() * 1.2f;
        for (float db = 0.0f; db >= bot; db -= 10.0f) {
            dl->AddLine(ImVec2(pr.Min.x, Y(db)), ImVec2(pr.Max.x, Y(db)), pal.grid);
            if (every2 && ((int)(-db / 10.0f)) % 2 != 0) { continue; }
            snprintf(buf, sizeof(buf), "%.0f", db);
            dl->AddText(ImVec2(p0.x + 3, Y(db) - ImGui::GetFontSize() * 0.5f), pal.text, buf);
        }
        const char* unit = ui_text::T("symbols");
        const float unitX = pr.Max.x - ImGui::CalcTextSize(unit).x - 2;
        for (double s = 0; s <= xs1; s += 50.0) {
            dl->AddLine(ImVec2(X(s), pr.Min.y), ImVec2(X(s), pr.Max.y), pal.grid);
            snprintf(buf, sizeof(buf), "%.0f", s);
            float tx = X(s) - ImGui::CalcTextSize(buf).x * 0.5f;
            // no tick label under the unit label
            if (tx + ImGui::CalcTextSize(buf).x > unitX - 4 * style::uiScale) { continue; }
            dl->AddText(ImVec2(tx, pr.Max.y + 1), pal.text, buf);
        }
        dl->AddText(ImVec2(unitX, pr.Max.y + 1), pal.text, unit);
        // mask: useful part within +-ripple, outside the ramps below 'off'
        double len = std::isnan(r.lengthSym) ? (r.fromHalf ? 103.0 : 231.0) : r.lengthSym;
        double ramp = st.maskRampSym;
        ImU32 mc = pal.dotBad;
        dl->PushClipRect(pr.Min, pr.Max, true);
        dl->AddLine(ImVec2(X(xs0), Y(st.maskOffDbc)), ImVec2(X(-ramp), Y(st.maskOffDbc)), mc, 1.5f);
        dl->AddLine(ImVec2(X(len + ramp), Y(st.maskOffDbc)), ImVec2(X(xs1), Y(st.maskOffDbc)), mc, 1.5f);
        dl->AddLine(ImVec2(X(ramp), Y(st.maskRippleDb)), ImVec2(X(len - ramp), Y(st.maskRippleDb)), mc, 1.5f);
        dl->AddLine(ImVec2(X(ramp), Y(-st.maskRippleDb)), ImVec2(X(len - ramp), Y(-st.maskRippleDb)), mc, 1.5f);
        // measurement floor
        if (!std::isnan(r.floorDbc)) {
            dl->AddLine(ImVec2(pr.Min.x, Y(r.floorDbc)), ImVec2(pr.Max.x, Y(r.floorDbc)), IM_COL32(140, 140, 140, 160));
        }
        // profile: max per pixel column keeps the ramps visible
        int cols = (std::max)(1, (int)pr.GetWidth());
        const int n = (int)r.profileDbc.size();
        ImU32 lc = ImGui::GetColorU32(ImGuiCol_PlotLines);
        ImVec2 prev;
        bool have = false;
        for (int c = 0; c < cols; c++) {
            int ka = (int)((double)c / cols * n), kb = (std::max)(ka + 1, (int)((double)(c + 1) / cols * n));
            float mx = -200.0f;
            for (int k = ka; k < kb && k < n; k++) { mx = (std::max)(mx, r.profileDbc[k]); }
            ImVec2 pt(pr.Min.x + c, Y(mx));
            if (have) { dl->AddLine(prev, pt, lc, 1.4f * style::uiScale); }
            prev = pt;
            have = true;
        }
        dl->PopClipRect();
        if (hovered) {
            float mx = ImGui::GetIO().MousePos.x;
            if (mx >= pr.Min.x && mx <= pr.Max.x && n > 0) {
                double s = xs0 + (mx - pr.Min.x) / pr.GetWidth() * (xs1 - xs0);
                int k = std::clamp((int)((s / symPerS + r.preS) * r.fs), 0, n - 1);
                dl->AddLine(ImVec2(mx, pr.Min.y), ImVec2(mx, pr.Max.y), pal.marker);
                ImGui::SetTooltip(ui_text::T("%.1f symbols (%.0f us): %.1f dBc"), s, s / symPerS * 1e6, r.profileDbc[k]);
            }
        }
    }

    std::string name = "TETRA bursts";
    dsp::channel::RxVFO* rxvfo = nullptr;
    dsp::channel::RxVFO* dlvfo = nullptr;
    dsp::sink::Handler<dsp::complex_t> sink, dlSink;
    bool sinkInit = false, dlSinkInit = false;
    bool running = false;
    double curOffset = 0.0, curDlOffset = 0.0;

    std::mutex ringMtx;
    std::vector<std::complex<float>> ringRaw, ringFilt, ringDl;
    uint64_t wIdx = 0, dlIdx = 0;
    // uplink envelope through the TETRA filter (TS 100 392-2 6.4.5: power vs. time
    // is measured through the root raised cosine filter 0.35); downlink (overload check)
    tetra_sp::StreamFir ulFilter { tetra_sp::rrcTaps(33) };
    tetra_sp::ChanFilter dlFilter;
    std::atomic<bool> transReq { true };
    std::deque<std::pair<time_t, float>> floorHist;
    std::atomic<bool> knownCarrier { false };
    time_t lastHist = 0;

    std::thread worker;
    std::mutex cvMtx;
    std::condition_variable cv;
    bool stopFlag = false;

    std::atomic<int> avgReq { 20 };
    std::atomic<bool> vemOnReq { false };
    std::atomic<uint32_t> vemScrReq { 0 };
    std::atomic<double> vemSpsReq { 8.0 };
    std::atomic<bool> resetReq { false };
    std::mutex resMtx;
    TetraBurstResult res;
};
