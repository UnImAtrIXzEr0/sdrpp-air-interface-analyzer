#define GImGui (ImGui::GetCurrentContext())

#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <initializer_list>
#include <signal_path/signal_path.h>
#include <module.h>
// #include <unistd.h>
#include <fstream>
#include <cstdarg>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <map>

#include <dsp/demod/psk.h>
#include <dsp/buffer/packer.h>
#include <dsp/routing/splitter.h>
#include <dsp/stream.h>
#include <dsp/convert/mono_to_stereo.h>

#include <gui/widgets/constellation_diagram.h>
#include <gui/widgets/file_select.h>
#include <gui/widgets/volume_meter.h>

#include <utils/flog.h>
#include <utils/net.h>

#include "dsp/bit_unpacker.h"
#include "dsp/dqpsk_sym_extr.h"
#include "dsp/pi4dqpsk.h"
#include "dsp/osmotetra_dec.h"
#include "dsp/audio_decoupler.h"
#include <gui/tuner.h>
#include "gui_widgets.h"
#include "tetra_colors.h"
#include "tetra_layout.h"
#include "ui_text.h"
#include "analysis_tap.h"
#include "tx_analyzer.h"
#include "trend_view.h"
#include "carrier_monitor.h"
#include "band_monitor.h"
#include "open_ext.h"
#include "burst_analyzer.h"
#include "channel_analyzer.h"
#include "vem_analyzer.h"
#include "dmo_receiver.h"
#include "dmr_receiver.h"
#include "m17_receiver.h"
#include "m17_map.h"
#include "fm_receiver.h"
#include "ysf_receiver.h"
#include "p25_receiver.h"
#include "nxdn_receiver.h"
#include "tetra_help.h"
#include <gui/touch.h>
#include <gui/menus/source.h>
#include <recorder_interface.h>
#include "eval_view.h"
#include "alarms.h"
#include "report.h"
#include <version.h>
#include "measurements.h"
#include "audio_quality_live.h"
#include "audio_calibration.h"
#include "voice_recorder.h"
#include "subscribers.h"
#include "radioid.h"
#include "gps.h"
#include "pei.h"
#include "serial_ports.h"
#include "radio_stream.h"
#include "propagation.h"
#include "map_export.h"
#include "drive_map.h"
#include "map_store.h"
#include "clock_cal.h"
#include <signal_path/source_gain_interface.h>
#include <signal_path/source_freq_interface.h>
#include "const_view.h"
#include <filesystem>
#include <chrono>
#include <gui/widgets/folder_select.h>
#include <gui/gui.h>


#define CONCAT(a, b)    ((std::string(a) + b).c_str())

#define VFO_SAMPLERATE 72000
#define VFO_BANDWIDTH 45000
#define CLOCK_RECOVERY_BW 0.025f         // Changed from 0.00628f
#define CLOCK_RECOVERY_DAMPN_F 0.707f    // Kept (Critically Damped is perfect)
#define CLOCK_RECOVERY_REL_LIM 0.05f     // Changed from 0.02f
#define RRC_TAP_COUNT 65                 // Kept (Filter depth is fine)
#define RRC_ALPHA 0.35f                  // Kept (Strict TETRA standard)
#define AGC_RATE 0.05f                   // Changed from 0.02f
#define COSTAS_LOOP_BANDWIDTH 0.04f      // Changed from 0.01f
#define FLL_LOOP_BANDWIDTH 0.02f         // Changed from 0.006f

SDRPP_MOD_INFO {
    /* Name:            */ "ch_tetra_demodulator",
    /* Description:     */ "TETRA Analyzer: TETRA air interface analysis for SDR++ (based on the TETRA demodulator plugin and osmo-tetra)",
    /* Author:          */ "cropinghigh",
    /* Version:         */ 0, 22, 1,
    /* Max instances    */ 1 // decoder core uses global state, a second instance would corrupt it
};

ConfigManager config;

class TetraDemodulatorModule : public ModuleManager::Instance {
public:
    TetraDemodulatorModule(std::string name) : logFolder("%ROOT%/tetra_logs") {
        this->name = name;

        // Load config
        config.acquire();
        // v0.24: the instance "TETRA Demodulator" is now "TETRA Analyzer" - keep its settings
        if (name == "TETRA Analyzer" && !config.conf.contains(name) && config.conf.contains("TETRA Demodulator")) {
            config.conf[name] = config.conf["TETRA Demodulator"];
            config.conf.erase("TETRA Demodulator");
        }
        if (!config.conf.contains(name) || !config.conf[name].contains("mode")) {
            config.conf[name]["mode"] = decoder_mode;
            config.conf[name]["hostname"] = "localhost";
            config.conf[name]["port"] = 8355;
            config.conf[name]["sending"] = false;
        }
        decoder_mode = config.conf[name]["mode"];
        // v0.20.1: NETSYMS is an advanced option. Left on without sending it
        // only switched the built-in decoder off - start with the decoder.
        if (!config.conf[name].contains("netsymsV2001")) {
            if (decoder_mode != 0 && !(config.conf[name].contains("sending") && config.conf[name]["sending"].get<bool>())) {
                decoder_mode = 0;
                config.conf[name]["mode"] = 0;
            }
            config.conf[name]["netsymsV2001"] = true;
        }
        snprintf(hostname, sizeof(hostname), "%s", std::string(config.conf[name]["hostname"]).c_str());
        port = config.conf[name]["port"];
        bool startNow = config.conf[name]["sending"];
        if (config.conf[name].contains("levelCalDb")) {
            levelCalDb = config.conf[name]["levelCalDb"];
        }
        if (config.conf[name].contains("levelCalGainDb") && config.conf[name]["levelCalGainDb"].is_number()) {
            levelCalGainDb = config.conf[name]["levelCalGainDb"];
        }
        levelCalEff = levelCalDb;
        if (config.conf[name].contains("freqRef") && config.conf[name]["freqRef"].is_number_integer()) {
            freqRef = std::clamp((int)config.conf[name]["freqRef"], 0, 2);
        }
        {
            // log folder: visible default on Linux (AppImage config is hidden),
            // created at start so logging works at once
            std::string def = tetraDefaultLogDir(logFolder.expandString("%ROOT%"));
            std::string lp = (config.conf[name].contains("logPath") && config.conf[name]["logPath"].is_string()) ? config.conf[name]["logPath"].get<std::string>() : def;
            if (!config.conf[name].contains("logPathV21")) {
                if (lp == "%ROOT%/tetra_logs") { lp = def; }
                config.conf[name]["logPathV21"] = true;
            }
            config.conf[name]["logPath"] = lp;
            std::error_code ec;
            std::filesystem::create_directories(logFolder.expandString(lp), ec);
            logFolder.setPath(lp);
            trendFile.setPath(lp);
        }
        if (config.conf[name].contains("constellation8")) {
            constellation8 = config.conf[name]["constellation8"];
        }
        if (config.conf[name].contains("constDetached")) { constDetached = config.conf[name]["constDetached"]; }
        if (config.conf[name].contains("subsDetached")) { subsDetached = config.conf[name]["subsDetached"]; }
        loadSectionOrder();
        if (config.conf[name].contains("netDetached")) { netDetached = config.conf[name]["netDetached"]; }
        if (config.conf[name].contains("txaDetached")) { txaDetached = config.conf[name]["txaDetached"]; }
        if (config.conf[name].contains("txaRun")) { txaRun = config.conf[name]["txaRun"]; }
        if (config.conf[name].contains("txaFft")) { txaFftIdx = std::clamp((int)config.conf[name]["txaFft"], 0, 2); }
        if (config.conf[name].contains("txaAvg")) { txaAvg = std::clamp((int)config.conf[name]["txaAvg"], 1, 100); }
        if (config.conf[name].contains("txaLimits") && config.conf[name]["txaLimits"].is_array() && config.conf[name]["txaLimits"].size() == 3) {
            for (int i = 0; i < 3; i++) { txaLimit[i] = config.conf[name]["txaLimits"][i]; }
        }
        if (config.conf[name].contains("txaPowerKnown")) { txaPowerKnown = config.conf[name]["txaPowerKnown"]; }
        if (config.conf[name].contains("txaPowerDbm")) { txaPowerDbm = std::clamp((float)config.conf[name]["txaPowerDbm"], -20.0f, 60.0f); }
        if (config.conf[name].contains("compOriginOffset")) { compOriginOffset = config.conf[name]["compOriginOffset"]; }
        if (config.conf[name].contains("afc")) { afcEnabled = config.conf[name]["afc"]; }
        if (config.conf[name].contains("autoGain")) { autoGain = config.conf[name]["autoGain"]; }
        if (config.conf[name].contains("gainMode") && config.conf[name]["gainMode"].is_number_integer()) { gainMode = std::clamp((int)config.conf[name]["gainMode"], 0, 2); }
        if (config.conf[name].contains("trendDetached")) { trendDetached = config.conf[name]["trendDetached"]; }
        if (config.conf[name].contains("measDetached")) { measDetached = config.conf[name]["measDetached"]; }
        if (config.conf[name].contains("gpsDetached")) { gpsDetached = config.conf[name]["gpsDetached"]; }
        if (config.conf[name].contains("carrDetached")) { carrDetached = config.conf[name]["carrDetached"]; }
        if (config.conf[name].contains("burstDetached")) { burstDetached = config.conf[name]["burstDetached"]; }
        if (config.conf[name].contains("trendSpan")) { trendView.spanIdx = std::clamp((int)config.conf[name]["trendSpan"], 0, TetraTrendView::SPAN_N - 1); }
        if (config.conf[name].contains("trendShow") && config.conf[name]["trendShow"].is_array()) {
            for (int i = 0; i < TetraTrendView::P_COUNT && i < (int)config.conf[name]["trendShow"].size(); i++) { trendView.show[i] = config.conf[name]["trendShow"][i]; }
        }
        if (config.conf[name].contains("burst") && config.conf[name]["burst"].is_object()) {
            json& b = config.conf[name]["burst"];
            if (b.contains("run")) { burstRun = b["run"]; }
            if (b.contains("source")) { burstSt.source = std::clamp((int)b["source"], 0, 2); }
            if (b.contains("mhz")) { burstSt.manualMHz = b["mhz"]; }
            if (b.contains("avg")) { burstSt.averages = std::clamp((int)b["avg"], 1, 500); }
            if (b.contains("ripple")) { burstSt.maskRippleDb = b["ripple"]; }
            if (b.contains("off")) { burstSt.maskOffDbc = b["off"]; }
            if (b.contains("ramp")) { burstSt.maskRampSym = b["ramp"]; }
        }
        if (config.conf[name].contains("vemRun")) { vemRun = config.conf[name]["vemRun"]; }
        if (config.conf[name].contains("chanRaster")) { chanRaster = config.conf[name]["chanRaster"]; }
        if (config.conf[name].contains("vfoLocked")) { vfoLocked = config.conf[name]["vfoLocked"]; }
        if (config.conf[name].contains("snapCarrier")) { snapCarrier = config.conf[name]["snapCarrier"]; }
        startViewDone = config.conf[name].contains("startViewV21");
        if (config.conf[name].contains("mp") && config.conf[name]["mp"].is_object()) {
            json& mp = config.conf[name]["mp"];
            if (mp.contains("run")) { mpRun = mp["run"]; }
            if (mp.contains("mem")) { mpMem = std::clamp((int)mp["mem"], 0, 3); }
            if (mp.contains("detached")) { mpDetached = mp["detached"]; }
        }
        if (config.conf[name].contains("crcLimit")) { evalView.crcLimit = config.conf[name]["crcLimit"]; }
        if (config.conf[name].contains("burst") && config.conf[name]["burst"].is_object()) {
            json& b = config.conf[name]["burst"];
            // "timing" / "ulOnlyV222" (burst timing vs. the downlink, removed) are ignored
            if (b.contains("linStepDb")) { burstSt.linStepDb = std::clamp((float)b["linStepDb"], 3.0f, 30.0f); }
            if (b.contains("transients")) { burstSt.transients = b["transients"]; }
            if (b.contains("overloadCheck")) { burstSt.overloadCheck = b["overloadCheck"]; }
            if (b.contains("stdMask")) { burstSt.stdMask = b["stdMask"]; }
            if (b.contains("station")) { burstSt.station = std::clamp((int)b["station"], 0, 1); }
            if (b.contains("msClass4")) { burstSt.msClass4 = b["msClass4"]; }
            if (b.contains("msPowerKnown")) { burstSt.msPowerKnown = b["msPowerKnown"]; }
            if (b.contains("msPowerDbm")) { burstSt.msPowerDbm = b["msPowerDbm"]; }
            if (b.contains("floorSpan")) { burstSt.floorSpan = b["floorSpan"]; }
            if (b.contains("page")) { burstSt.page = b["page"]; }
        }
        if (config.conf[name].contains("alarms") && config.conf[name]["alarms"].is_object()) {
            json& a = config.conf[name]["alarms"];
            auto gb = [&](const char* k, bool& v) { if (a.contains(k) && a[k].is_boolean()) { v = a[k]; } };
            auto gf = [&](const char* k, float& v) { if (a.contains(k) && a[k].is_number()) { v = a[k]; } };
            gb("enabled", alarmSt.enabled); gb("levelOn", alarmSt.levelOn); gf("levelBelow", alarmSt.levelBelow);
            gb("merOn", alarmSt.merOn); gf("merBelow", alarmSt.merBelow); gb("crcOn", alarmSt.crcOn); gf("crcAbove", alarmSt.crcAbove);
            gb("syncOn", alarmSt.syncOn); gb("ulOn", alarmSt.ulOn); gf("ulAbove", alarmSt.ulAbove);
            gb("beep", alarmSt.beep); gb("autoLog", alarmSt.autoLog); gb("lossOn", alarmSt.lossOn);
            if (a.contains("holdS") && a["holdS"].is_number()) { alarmSt.holdS = a["holdS"]; }
        }
        if (config.conf[name].contains("reportNotes") && config.conf[name]["reportNotes"].is_string()) {
            snprintf(reportNotes, sizeof(reportNotes), "%s", config.conf[name]["reportNotes"].get<std::string>().c_str());
        }
        json carrierList = json::array();
        if (config.conf[name].contains("carriers") && config.conf[name]["carriers"].is_array()) { carrierList = config.conf[name]["carriers"]; }
        if (config.conf[name].contains("gpsPort")) { gpsPort = config.conf[name]["gpsPort"]; }
        if (config.conf[name].contains("gpsBaud")) { gpsBaud = config.conf[name]["gpsBaud"]; }
        if (config.conf[name].contains("peiPort")) { peiPort = config.conf[name]["peiPort"]; }
        if (config.conf[name].contains("peiBaud")) { peiBaud = config.conf[name]["peiBaud"]; }
        if (config.conf[name].contains("rstreamPort")) { rstreamPort = config.conf[name]["rstreamPort"]; }
        if (config.conf[name].contains("posSource")) { posSource = std::clamp((int)config.conf[name]["posSource"], 0, 1); }
        // SDS ping settings (it is never switched on at start: the radio would transmit)
        if (config.conf[name].contains("pingTarget")) { pingCfg.target = config.conf[name]["pingTarget"]; }
        if (config.conf[name].contains("pingInterval")) { pingCfg.intervalS = std::clamp((int)config.conf[name]["pingInterval"], 5, 3600); }
        if (config.conf[name].contains("pingValue")) { pingCfg.value = std::clamp((int)config.conf[name]["pingValue"], 32768, 65535); }
        pingCfg.on = false;
        if (config.conf[name].contains("msgHmdPid")) { msgCfg.hmdPid = std::clamp((int)config.conf[name]["msgHmdPid"], 128, 254); }
        if (config.conf[name].contains("msgPid")) { msgPid = config.conf[name]["msgPid"]; }
        if (config.conf[name].contains("msgBook") && config.conf[name]["msgBook"].is_array()) {
            for (auto& e : config.conf[name]["msgBook"]) {
                BookEntry b;
                b.id = e.value("id", std::string());
                b.group = e.value("group", false);
                b.name = e.value("name", std::string());
                if (!b.id.empty() && !b.name.empty()) { msgBook.push_back(b); }
            }
        }
        // the delivery report is off after every start: a radio or network that sends no
        // report makes the cell or the radio repeat the message
        msgReport = false;
        msgCfg.on = false;
        if (config.conf[name].contains("mapMetric")) { mapMetric = config.conf[name]["mapMetric"]; }
        {
            time_t now = time(nullptr);
            struct tm lt;
            isoLocalTm(now, lt);
            mapProviders = tiles::providers(lt.tm_year + 1900);
            if (config.conf[name].contains("mapTiles")) { mapTileKey = config.conf[name]["mapTiles"]; }
            refreshSavedMaps();
            mapTiles.setCacheDir(logFolder.expandString("%ROOT%") + "/map_cache");
            mapTiles.setUserAgent(aiaUserAgent());
        }
        loadTiles();
        loadInstConfig();
        if (config.conf[name].contains("listen") && config.conf[name]["listen"].is_object()) {
            json& l = config.conf[name]["listen"];
            if (l.contains("mode")) { listenMode = std::clamp((int)l["mode"], 0, 2); }
            if (l.contains("ts")) { listenTs = std::clamp((int)l["ts"], 1, 4); }
            if (l.contains("others")) { listenOthers = l["others"]; }
            if (l.contains("muteEncrypted")) { listenMuteEnc = l["muteEncrypted"]; }
            if (l.contains("list") && l["list"].is_array()) {
                for (auto& e : l["list"]) {
                    if (e.contains("ssi") && e.contains("group")) { listenList.push_back({ (uint32_t)e["ssi"], (bool)e["group"] }); }
                }
            }
        }
        loadAqConfig();
        if (config.conf[name].contains("voiceRec") && config.conf[name]["voiceRec"].is_object()) {
            json& vr = config.conf[name]["voiceRec"];
            if (vr.contains("on") && vr["on"].is_boolean()) { voiceRecOn = vr["on"]; }
            if (vr.contains("groups") && vr["groups"].is_string()) { voiceRecGroups = vr["groups"]; }
        }
        setVoiceRecGroups(voiceRecGroups);
        if (config.conf[name].contains("prop") && config.conf[name]["prop"].is_object()) {
            json& pp = config.conf[name]["prop"];
            if (pp.contains("bsValid")) { propView.bsValid = pp["bsValid"]; }
            if (pp.contains("bsLat")) { propView.bsLat = pp["bsLat"]; }
            if (pp.contains("bsLon")) { propView.bsLon = pp["bsLon"]; }
            if (pp.contains("metric")) { propView.metric = std::clamp((int)pp["metric"], 0, 1); }
        }
        bool gpsStartNow = config.conf[name].contains("gpsEnabled") && config.conf[name]["gpsEnabled"];
        bool peiStartNow = config.conf[name].contains("peiEnabled") && config.conf[name]["peiEnabled"];
        bool rstreamStartNow = config.conf[name].contains("rstreamEnabled") && config.conf[name]["rstreamEnabled"];
        if (config.conf[name].contains("hamMode")) {
            hamMode = config.conf[name]["hamMode"];
        }
        if (config.conf[name].contains("dmoMode")) { dmoMode = std::clamp((int)config.conf[name]["dmoMode"], 0, 2); }
        if (config.conf[name].contains("radioStd")) { radioStd = std::clamp((int)config.conf[name]["radioStd"], 0, 6); }
        if (config.conf[name].contains("dmrVoice")) { dmrVoice = config.conf[name]["dmrVoice"]; }
        if (config.conf[name].contains("dmrSlot")) { dmrSlot = std::clamp((int)config.conf[name]["dmrSlot"], 0, 2); }
        if (config.conf[name].contains("dmrPowerKnown")) { dmrPowerKnown = config.conf[name]["dmrPowerKnown"]; }
        if (config.conf[name].contains("dmrPowerDbm") && config.conf[name]["dmrPowerDbm"].is_number()) {
            dmrPowerDbm = std::clamp((float)config.conf[name]["dmrPowerDbm"], -30.0f, 60.0f);
        }
        if (config.conf[name].contains("ysfVoice")) { ysfVoice = config.conf[name]["ysfVoice"]; }
        if (config.conf[name].contains("ysfPowerKnown")) { ysfPowerKnown = config.conf[name]["ysfPowerKnown"]; }
        if (config.conf[name].contains("ysfPowerDbm") && config.conf[name]["ysfPowerDbm"].is_number()) {
            ysfPowerDbm = std::clamp((float)config.conf[name]["ysfPowerDbm"], -30.0f, 60.0f);
        }
        if (config.conf[name].contains("p25Voice")) { p25Voice = config.conf[name]["p25Voice"]; }
        if (config.conf[name].contains("p25PowerKnown")) { p25PowerKnown = config.conf[name]["p25PowerKnown"]; }
        if (config.conf[name].contains("p25PowerDbm") && config.conf[name]["p25PowerDbm"].is_number()) {
            p25PowerDbm = std::clamp((float)config.conf[name]["p25PowerDbm"], -30.0f, 60.0f);
        }
        if (config.conf[name].contains("nxdnVoice")) { nxdnVoice = config.conf[name]["nxdnVoice"]; }
        if (config.conf[name].contains("nxdnPowerKnown")) { nxdnPowerKnown = config.conf[name]["nxdnPowerKnown"]; }
        if (config.conf[name].contains("nxdnPowerDbm") && config.conf[name]["nxdnPowerDbm"].is_number()) {
            nxdnPowerDbm = std::clamp((float)config.conf[name]["nxdnPowerDbm"], -30.0f, 60.0f);
        }
        if (config.conf[name].contains("fmRaster")) { fmRaster = std::clamp((int)config.conf[name]["fmRaster"], 0, 1); }
        if (config.conf[name].contains("fmVoice")) { fmVoice = config.conf[name]["fmVoice"]; }
        if (config.conf[name].contains("fmBase")) { fmBase = config.conf[name]["fmBase"]; }
        if (config.conf[name].contains("fmStdTone")) { fmStdTone = config.conf[name]["fmStdTone"]; }
        if (config.conf[name].contains("fmPowerKnown")) { fmPowerKnown = config.conf[name]["fmPowerKnown"]; }
        if (config.conf[name].contains("fmPowerDbm") && config.conf[name]["fmPowerDbm"].is_number()) {
            fmPowerDbm = std::clamp((float)config.conf[name]["fmPowerDbm"], -30.0f, 60.0f);
        }
        if (config.conf[name].contains("m17Voice")) { m17Voice = config.conf[name]["m17Voice"]; }
        if (config.conf[name].contains("m17Can")) { m17Can = std::clamp((int)config.conf[name]["m17Can"], -1, 15); }
        if (config.conf[name].contains("m17PowerKnown")) { m17PowerKnown = config.conf[name]["m17PowerKnown"]; }
        if (config.conf[name].contains("m17PowerDbm") && config.conf[name]["m17PowerDbm"].is_number()) {
            m17PowerDbm = std::clamp((float)config.conf[name]["m17PowerDbm"], -30.0f, 50.0f);
        }
        if (config.conf[name].contains("dmoClass45")) { dmoClass45 = config.conf[name]["dmoClass45"]; }
        if (config.conf[name].contains("dmoPowerKnown")) { dmoPowerKnown = config.conf[name]["dmoPowerKnown"]; }
        if (config.conf[name].contains("dmoPowerDbm") && config.conf[name]["dmoPowerDbm"].is_number()) {
            dmoPowerDbm = std::clamp((float)config.conf[name]["dmoPowerDbm"], -30.0f, 50.0f);
        }
        // stations list and name lookup: own switch since v0.26.0, before part of
        // the amateur radio mode (taken over from it on the first start)
        stationsOn = hamMode;
        if (config.conf[name].contains("stationsOn")) { stationsOn = config.conf[name]["stationsOn"]; }
        // v0.2/0.3 kept an edited duplex table in the config: migrate it into the ham file
        json legacyTable;
        if (config.conf[name].contains("duplexTable")) {
            legacyTable = config.conf[name]["duplexTable"];
            config.conf[name].erase("duplexTable");
        }
        config.release(true);

        loadHamTable(legacyTable);
        applyDuplexMode();
        radioid.setDirectory(rootDir());
        radioid.loadAsync();
        ports = listPorts();
        if (gpsStartNow && !gpsPort.empty()) { gps.start(gpsPort, gpsBaud); }
        pei.setGpsPoll(posSource == 1);
        pei.setPing(pingCfg);
        pei.setMessenger(msgCfg);
        loadMsgCache();
        if (peiStartNow && !peiPort.empty()) { pei.start(peiPort, peiBaud); }
        if (rstreamStartNow && !rstreamPort.empty() && rstreamPort != peiPort) { rstream.start(rstreamPort); }

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, VFO_SAMPLERATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);

        //Clock recov coeffs
        float recov_bandwidth = CLOCK_RECOVERY_BW;
        float recov_dampningFactor = CLOCK_RECOVERY_DAMPN_F;
        float recov_denominator = (1.0f + 2.0*recov_dampningFactor*recov_bandwidth + recov_bandwidth*recov_bandwidth);
        float recov_mu = (4.0f * recov_dampningFactor * recov_bandwidth) / recov_denominator;
        float recov_omega = (4.0f * recov_bandwidth * recov_bandwidth) / recov_denominator;

        mainDemodulator.init(vfo->output, 18000, VFO_SAMPLERATE, RRC_TAP_COUNT, RRC_ALPHA, AGC_RATE, COSTAS_LOOP_BANDWIDTH, FLL_LOOP_BANDWIDTH, recov_omega, recov_mu, CLOCK_RECOVERY_REL_LIM);
        {
            // further carriers use the same demodulator settings
            TetraDemodParams dp;
            dp.sampleRate = VFO_SAMPLERATE; dp.bandwidth = VFO_BANDWIDTH; dp.rrcTaps = RRC_TAP_COUNT; dp.rrcAlpha = RRC_ALPHA;
            dp.agcRate = AGC_RATE; dp.costasBw = COSTAS_LOOP_BANDWIDTH; dp.fllBw = FLL_LOOP_BANDWIDTH;
            dp.omega = recov_omega; dp.mu = recov_mu; dp.relLim = CLOCK_RECOVERY_REL_LIM;
            carrierMon.setParams(dp);
            carrierMon.setBaseName(name);
            for (auto& c : carrierList) {
                if (c.is_object() && c.contains("freq")) { carrierMon.add(c.contains("label") ? c["label"].get<std::string>() : std::string(), c["freq"].get<double>()); }
            }
            carrierMon.takeChanged();
            burstAn.setName(name + " bursts");
            anaTap.setName(name + " analysis");
            chanAn.setTap(&anaTap);
            vemAn.setTap(&anaTap);
            dmoRx.setTap(&anaTap);
            // DMO speech through the codec of the built-in decoder (its thread)
            dmoRx.setVoiceSink([this](const uint8_t* t4, int stolen) { osmotetradecoder.pushDmoVoice(t4, stolen); });
            m17Rx.setTap(&anaTap);
            // M17 speech (Codec 2) to the audio output of the decoder
            m17Rx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            m17Rx.setVoice(m17Voice, m17Can);
            fmRx.setTap(&anaTap);
            fmRx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            fmRx.setVoice(fmVoice);
            fmRx.setRaster(fmRaster);
            dmrRx.setTap(&anaTap);
            // DMR speech (mbelib) to the audio output of the decoder
            dmrRx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            dmrRx.setVoice(dmrVoice, dmrSlot);
            ysfRx.setTap(&anaTap);
            // C4FM speech (mbelib) to the audio output of the decoder
            ysfRx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            ysfRx.setVoice(ysfVoice);
            p25Rx.setTap(&anaTap);
            // P25 speech (mbelib) to the audio output of the decoder
            p25Rx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            p25Rx.setVoice(p25Voice);
            nxdnRx.setTap(&anaTap);
            // NXDN speech (mbelib) to the audio output of the decoder
            nxdnRx.setAudioSink([this](const int16_t* pcm, int n) { osmotetradecoder.pushExternalPcm(pcm, n); });
            nxdnRx.setVoice(nxdnVoice);
            txa.setTap(&anaTap);
            fftRedrawHandler.handler = fftRedraw;
            fftRedrawHandler.ctx = this;
            gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        }
        constDiagSplitter.init(&mainDemodulator.out);
        constDiagSplitter.bindStream(&constDiagStream);
        constDiagSplitter.bindStream(&demodStream);
        constDiagReshaper.init(&constDiagStream, 1024, 0);
        constDiagSink.init(&constDiagReshaper.out, _constDiagSinkHandler, this);
        symbolExtractor.init(&demodStream);
        bitsUnpacker.init(&symbolExtractor.out);

        // Initialize demodSink with NULL input - set dynamically in setMode()
        // to avoid two readers on bitsUnpacker.out simultaneously
        demodSink.init(nullptr, _demodSinkHandler, this);

        osmotetradecoder.init(&symbolExtractor.out);
        osmotetradecoder.setAddressCallback(&TetraSubscriberTable::onAddress, &subscribers);
        osmotetradecoder.setL3Callback(&TetraSubscriberTable::onL3, &subscribers);
        // decoded speech for the audio quality rating (DSP thread, see audio_quality_live.h)
        osmotetradecoder.setVoiceTap(&TetraDemodulatorModule::voiceTap, this);
        // all checkboxes of the program (also SDR++ sections and source modules) as on/off switches
        ImGui::SetCheckboxOverride(&tw::CheckboxAsToggle);
        ImGui::SetRadioButtonOverride(&tw::RadioAsKey);
        // audio recording with the drive (CSV log): speech slots straight from the codec
        osmotetradecoder.setRecTap([this](int tn, int mn, int fn, const int16_t* d, int n, int q) {
            voiceRec.push(tn, mn, fn, d, n, (VoiceRecorder::Quality)q);
        });
        voiceRec.setOwnerSource([this](int ts) {
            // same call attribution as "Playing" and the audio rating: called address
            // and call type from D-SETUP, talker = signalled transmitting party
            TetraSubscriberTable::SlotCall c = subscribers.callOnSlot(ts);
            VoiceRecorder::Owner r;
            r.ssi = c.called; r.group = c.called && !c.individual; r.talker = c.talker;
            return r;
        });
        voiceRec.setContextSource([this]() {
            TetraMeasSnapshot m = meas.get();
            VoiceRecorder::Context c;
            c.fix = m.gps.valid; c.lat = m.gps.lat; c.lon = m.gps.lon;
            c.levelValid = m.valid && m.sdrActive;
            c.levelDbfs = m.levelDbfs;
            c.calibrated = m.levelCalDb != 0.0f;
            c.levelDbm = m.levelDbfs + m.levelCalDb;
            return c;
        });
        
        // Audio must never stall the demodulator (see dsp/audio_decoupler.h)
        audioDecoupler.init(&osmotetradecoder.out, 4000);
        resamp.init(&audioDecoupler.out, 8000.0, audioSampleRate);
        outconv.init(&resamp.out);

        // Initialize the sink
        srChangeHandler.ctx = this;
        srChangeHandler.handler = sampleRateChangeHandler;
        stream.init(&srChangeHandler, audioSampleRate);
        stream.setInput(&outconv.out);
        sigpath::sinkManager.registerStream(name, &stream);

        mainDemodulator.start();
        constDiagSplitter.start();
        constDiagReshaper.start();
        constDiagSink.start();
        symbolExtractor.start();
        setMode();
        audioDecoupler.start();
        resamp.start();
        outconv.start();
        stream.start();
        startMeasurements();
        gui::menu.registerEntry(name, menuHandler, this, this);
        windowDrawHandler.ctx = this;
        windowDrawHandler.handler = [](ImGuiContext* gctx, void* ctx) {
            ((TetraDemodulatorModule*)ctx)->frameWork();
        };
        gui::mainWindow.onWaterfallDrawn.bindHandler(&windowDrawHandler);

        if(startNow) {
            startNetwork();
        }
    }

    ~TetraDemodulatorModule() {
        if (ImGui::GetCheckboxOverride() == &tw::CheckboxAsToggle) { ImGui::SetCheckboxOverride(nullptr); }
        if (ImGui::GetRadioButtonOverride() == &tw::RadioAsKey) { ImGui::SetRadioButtonOverride(nullptr); }
        removePanels();
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        voiceRec.stop();
        meas.stop();
        txa.stop();
        carrierMon.stopAll();
        carrierMon.stopLog();
        burstAn.stop();
        chanAn.stop();
        vemAn.stop();
        dmoRx.stop();
        m17Rx.stop();
        fmRx.stop();
        dmrRx.stop();
        ysfRx.stop();
        p25Rx.stop();
        nxdnRx.stop();
        if(isEnabled()) {
            disable();
        }
        // the main window must not keep callbacks into a deleted instance
        removePanels();
        gui::mainWindow.onWaterfallDrawn.unbindHandler(&windowDrawHandler);
        gui::menu.removeEntry(name);
        sigpath::sinkManager.unregisterStream(name);
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, VFO_SAMPLERATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);
        if (!vfo) {
            flog::error("TETRA: createVFO failed (name already in use?)");
            return;
        }

        float recov_bandwidth = CLOCK_RECOVERY_BW;
        float recov_dampningFactor = CLOCK_RECOVERY_DAMPN_F;
        float recov_denominator = (1.0f + 2.0*recov_dampningFactor*recov_bandwidth + recov_bandwidth*recov_bandwidth);
        float recov_mu = (4.0f * recov_dampningFactor * recov_bandwidth) / recov_denominator;
        float recov_omega = (4.0f * recov_bandwidth * recov_bandwidth) / recov_denominator;

        mainDemodulator.setInput(vfo->output);
        constDiagSplitter.setInput(&mainDemodulator.out);
        constDiagReshaper.setInput(&constDiagStream);
        symbolExtractor.setInput(&demodStream);

        // Start blocks from downstream to upstream.
        // resamp/outconv/stream are NOT stopped in disable(), so they idle
        // and resume automatically when upstream data flows again.
        symbolExtractor.start();
        constDiagSink.start();
        constDiagReshaper.start();
        constDiagSplitter.start();
        mainDemodulator.start();

        enabled = true;
        setMode();
        startMeasurements();
    }

    void disable() {
        if (!enabled) { return; }
        removePanels();
        bandMon.loop(false);
        if (SourceGainInterface* gi = findGainInterface()) { gi->gainLockedExt.store(false); }

        // Stop the measurement thread first: it reads the blocks and the VFO
        voiceRec.stop();
        meas.stop();
        txa.stop();
        carrierMon.stopAll();
        carrierMon.stopLog();
        burstAn.stop();
        chanAn.stop();
        vemAn.stop();
        dmoRx.stop();
        m17Rx.stop();
        fmRx.stop();
        dmrRx.stop();
        ysfRx.stop();
        p25Rx.stop();
        nxdnRx.stop();

        // Stop upstream first to drain data flow into the chain
        mainDemodulator.stop();
        constDiagSplitter.stop();
        constDiagReshaper.stop();
        constDiagSink.stop();
        symbolExtractor.stop();

        // Stop both mode endpoints and the optional unpacker path.
        osmotetradecoder.stop();
        osmotetradecoder.setInput(nullptr);
        demodSink.stop();
        demodSink.setInput(nullptr);
        bitsUnpacker.stop();

        // DON'T stop resamp/outconv/stream - the SinkManager merger has a detached
        // reader thread on outconv.out. Calling doStop() on outconv would stopWriter()
        // on outconv.out, killing the merger reader permanently. Let them idle:
        // when upstream is stopped, they block on read() with no data. On re-enable,
        // upstream restarts and they resume naturally.

        sigpath::vfoManager.deleteVFO(vfo);
        vfo = nullptr;
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

    // Automation channel
    std::string handleDebugCommand(const std::string& cmd, const std::string& args) override {
        if (cmd == "get_status") {
            int dec_st = osmotetradecoder.getRxState();
            std::string lockState = (dec_st == 0) ? "unlocked" : ((dec_st == 2) ? "locked" : "know_next_start");
            std::string status = "{\"decoder_state\": \"" + lockState + "\", "
                "\"sync\": " + std::string(symbolExtractor.sync ? "true" : "false") + ", "
                "\"signal_quality\": " + std::to_string(1.0f - symbolExtractor.standarderr) + ", "
                "\"mer_db\": " + std::to_string(symbolExtractor.getMerDb()) + ", "
                "\"carrier_offset_hz\": " + std::to_string(mainDemodulator.getCarrierOffsetHz()) + ", "
                "\"level_dbfs\": " + std::to_string(mainDemodulator.getLevelDbfs()) + ", "
                "\"version\": \"" TETRA_PLUGIN_VERSION "\", "
                "\"mode\": " + std::to_string(decoder_mode);
            if (decoder_mode == 0 && enabled) {
                status += ", \"hyperframe\": " + std::to_string(osmotetradecoder.getCurrHyperframe());
                status += ", \"multiframe\": " + std::to_string(osmotetradecoder.getCurrMultiframe());
                status += ", \"frame\": " + std::to_string(osmotetradecoder.getCurrFrame());
                status += ", \"mcc\": " + std::to_string(osmotetradecoder.getMcc());
                status += ", \"mnc\": " + std::to_string(osmotetradecoder.getMnc());
                status += std::string(", \"voice_service\": ") + (osmotetradecoder.getVoiceService() ? "true" : "false");
            }
            status += "}";
            return status;
        }
        if (cmd == "set_mode") {
            try {
                int mode = std::stoi(args);
                if (mode == 0 || mode == 1) {
                    decoder_mode = mode;
                    setMode();
                    return "{\"status\": \"ok\", \"mode\": " + std::to_string(mode) + "}";
                }
            } catch (...) {}
            return "{\"error\": \"invalid mode: " + args + "\"}";
        }
        // ---- additional automation for the edition's tests ----
        if (cmd == "set_offset") {
            try {
                double off = std::stod(args);
                if (vfo) { sigpath::vfoManager.setOffset(name, off); }
                return "{\"status\": \"ok\"}";
            } catch (...) {}
            return "{\"error\": \"invalid offset\"}";
        }
        if (cmd == "set_txa") {
            txaRun = (args == "1" || args == "true");
            return std::string("{\"status\": \"ok\", \"txa\": ") + (txaRun ? "true" : "false") + "}";
        }
        if (cmd == "set_windows") {
            // "1" = all own windows, "0" = none
            bool on = (args == "1" || args == "true");
            constDetached = subsDetached = netDetached = txaDetached = on;
            trendDetached = carrDetached = burstDetached = mpDetached = on;
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "sim_play") {
            // tests / manual screenshots only: show a transmission in "Playing" without speech
            // in the recording. "live TS GSSI ISSI OK BAD SECONDS" | "idle ... AGO" | "off"
            std::lock_guard<std::mutex> lk(simPlayMtx);
            char mode[8] = { 0 };
            int ts = 0;
            unsigned g = 0, tk = 0, ok = 0, bad = 0;
            double sec = 0;
            if (sscanf(args.c_str(), "%7s %d %u %u %u %u %lf", mode, &ts, &g, &tk, &ok, &bad, &sec) >= 1) {
                simPlay.mode = strcmp(mode, "live") == 0 ? 1 : (strcmp(mode, "idle") == 0 ? 2 : 0);
                simPlay.ts = ts; simPlay.group = g; simPlay.talker = tk; simPlay.ok = ok; simPlay.bad = bad; simPlay.sec = sec;
                simPlay.fresh = true;
            }
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_layout") {
            // layout preset 0 classic, 1 measuring station, 2 drive test (applied in the GUI thread)
            layoutReq.store(std::clamp(atoi(args.c_str()), 0, 3));
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "inst") {
            // instrument UI: "ui 0|1", "mode 0..3", "view 0..7", "page 0|1 [0..3]|2" (main area: view,
            // cell details [sub page], events), "lang en|de", "settings <page>|-1",
            // "rf 0|1", "iqrec 0|1", "log 0|1", "voicerec 0|1", "voicegroups <GSSIs>", "burstpage 0..2", "drive <csv path>", "site <lat> <lon>", "tiles <key>|off|refresh|file://...",
            // "savemap <name> <lat> <lon> <km> <z>", "mapsdlg", "state" (tests, screenshots)
            std::string k = args.substr(0, args.find(' '));
            std::string v = args.find(' ') == std::string::npos ? "" : args.substr(args.find(' ') + 1);
            if (k == "ui") { instUi = (v == "1"); }
            else if (k == "mode") { instMode = std::clamp(atoi(v.c_str()), 0, (int)IM_COUNT - 1); instPage = 0; }
            else if (k == "view") { instView = std::clamp(atoi(v.c_str()), 0, (int)IV_COUNT - 1); instPage = 0; }
            else if (k == "page") {
                // "page 1 <sub>": cell details with sub page 0..2
                instPage = std::clamp(atoi(v.c_str()), 0, 2);
                if (v.find(' ') != std::string::npos) { cellSubPage = std::clamp(atoi(v.substr(v.find(' ') + 1).c_str()), 0, 3); }
            }
            else if (k == "lang") { ui_text::lang() = (v == "de") ? ui_text::DE : ui_text::EN; }
            else if (k == "settings") {
                int pg = atoi(v.c_str());
                if (pg < 0) { settingsCloseReq = true; }
                else { settingsPage = std::clamp(pg, 0, 20); settingsOpen = true; }
            }
            else if (k == "rf") { rfOpen = (v == "1"); }
            else if (k == "iqrec") { iqRecReq = (v == "1") ? 1 : 2; }   // I/Q recording softkey (done in the GUI thread)
            else if (k == "log") { logReq = (v == "1") ? 1 : 2; }   // CSV log softkey (GUI thread)
            else if (k == "voicerec") { voiceRecReq = (v == "1") ? 1 : 2; }   // audio recording with the drive on/off (GUI thread)
            else if (k == "voicegroups") { std::lock_guard<std::mutex> lk(voiceReqMtx); voiceGroupsReq = v; voiceGroupsReqSet = true; }
            else if (k == "burstpage") { burstSt.page = std::clamp(atoi(v.c_str()), 0, 2); }   // burst view: result page
            else if (k == "mapsdlg") { mapsDlgOpen = true; }
            else if (k == "aqcal") {
                // audio calibration wizard (tests): "aqcal open|issi <n>|device <t>|profile <p>|start|next|skip|repeat|sel <i>|redo <i>|save|csv|close|state"
                if (v == "state") { return aqCalState(); }
                std::lock_guard<std::mutex> lk(aqReqMtx);
                aqReqs.push_back(v);
            }
            else if (k == "gpsdlg") { gpsDlgOpen = true; }   // GPS receiver dialog (screenshots)
            else if (k == "sitedlg") { siteDlgOpen = true; }   // cell site dialog (screenshots)
            else if (k == "ping") { pingCfg.on = (v == "1"); pei.setPing(pingCfg); }
            else if (k == "msg") { msgCfg.on = (v == "1"); pei.setMessenger(msgCfg); }   // messenger on/off (tests with a fake radio)
            else if (k == "msgwin") { msgOpen = (v == "1"); }
            else if (k == "msgpeer") { msgPeerGroup = !v.empty() && v[0] == 'G'; msgPeer = msgPeerGroup ? v.substr(1) : v; }
            else if (k == "msgpid") { msgPid = atoi(v.c_str()); }   // PID for sending (tests)
            else if (k == "msglog") { msgLog = (v == "1"); }   // messages into the drive file on/off (tests)
            else if (k == "msgsend") {
                // send <text> to the current conversation with the current settings (tests with a fake radio)
                PeiRadio::OutRequest q;
                q.dest = msgPeer; q.group = msgPeerGroup; q.pid = msgPid; q.concat = 138; q.report = msgReport; q.text = v;
                std::string err;
                if (!pei.sendMessage(q, err)) { msgSendErr = err; }
            }
            else if (k == "metric") { mapMetric = std::clamp(atoi(v.c_str()), 0, 5); }   // map value of the drive map
            else if (k == "replay") {
                // replay of the loaded drive: "off", or the time in seconds since its start (paused)
                if (v == "off") { replayOn = replayPlay = false; }
                else { replayOn = true; replayPlay = false; replayT = atof(v.c_str()); }
            }
            else if (k == "mapimg") {
                if (v == "save") { mapImgReq = true; }
                return "{\"busy\": " + std::string(mapExport.busy() ? "true" : "false") + ", \"status\": \"" + mapExport.status() + "\"}";
            }
            else if (k == "savemap") {
                // "<name> <lat> <lon> <radius km> <zoom>" from the test provider (tests)
                char nm[64] = "";
                double la = 0, lo = 0, r = 1;
                int z = 14;
                if (sscanf(v.c_str(), "%63s %lf %lf %lf %d", nm, &la, &lo, &r, &z) == 5 && testProvider.storable) {
                    mapstore::Area a;
                    a.lat = la;
                    a.lon = lo;
                    a.rKm = r;
                    mapBuilder.start(mapsRoot(), nm, testProvider, a, z, aiaUserAgent());
                }
                return "{\"busy\": " + std::string(mapBuilder.busy() ? "true" : "false") + ", \"status\": \"" + mapBuilder.status() + "\"}";
            }
            else if (k == "tiles") {
                // "off", a provider key, or a test template file://.../{z}/{x}/{y}.png
                std::lock_guard<std::mutex> lck(driveReqMtx);
                tileReq = v.empty() ? "off" : v;
            }
            else if (k == "drive" || k == "site") {
                std::lock_guard<std::mutex> lck(driveReqMtx);
                (k == "drive" ? driveLoadReq : driveSiteReq) = v;
            }
            else if (k == "state") {
                // frames: count of per-frame work runs (must keep rising with a module view);
                // main: key of the shown main view (-1 = waterfall); bottom: strip registered
                return "{\"mode\": " + std::to_string(instMode) + ", \"view\": " + std::to_string(instView) +
                       ", \"main\": " + std::to_string(instMainCur) + ", \"bottom\": " + (bottomRegistered ? "true" : "false") +
                       ", \"frames\": " + std::to_string(frameCount.load()) +
                       ", \"menuDisabled\": " + (gui::mainWindow.menuDisabled ? "true" : "false") +
                       ", \"drivePoints\": " + std::to_string(drivePtsShown.load()) +
                       ", \"mapTextures\": " + std::to_string(mapTexShown.load()) +
                       ", \"iqrec\": " + (iqRecOn.load() ? "true" : "false") +
                       ", \"iqrecAvail\": " + (iqRecAvail.load() ? "true" : "false") +
                       ", \"fileNotice\": " + (fileNoticeShown.load() ? "true" : "false") +
                       ", \"overflow\": \"" + overflowText() + "\"}";
            }
            else { return "{\"status\": \"error\", \"message\": \"inst ui|mode|view|lang|settings|rf|drive|site|tiles|state <value>\"}"; }
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_bursts") {
            // burst analysis on the TETRA VFO frequency ("1") or off ("0")
            burstRun = (args == "1" || args == "true");
            burstSt.source = 2;
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "add_carrier") {
            // absolute frequency in Hz; added from the GUI thread
            pendingCarrierHz.store(atof(args.c_str()));
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "only_window") {
            // "name x y w h": show only this own window at a fixed place
            // (const, stations, network, txa, trends, carriers, bursts, multipath)
            static const char* names[8] = { "const", "stations", "network", "txa", "trends", "carriers", "bursts", "multipath" };
            char nm[32] = "";
            float r[4] = { 380, 40, 820, 760 };
            sscanf(args.c_str(), "%31s %f %f %f %f", nm, &r[0], &r[1], &r[2], &r[3]);
            int idx = -1;
            for (int i = 0; i < 8; i++) { if (!strcmp(nm, names[i])) { idx = i; } }
            if (idx < 0) { return "{\"error\": \"unknown window\"}"; }
            std::lock_guard<std::mutex> lck(dbgMtx);
            soloReq = idx;
            for (int i = 0; i < 4; i++) { soloRect[i] = r[i]; }
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_multipath") {
            mpRun = (args == "1" || args == "true");
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_burst_freq") {
            // manual burst frequency in Hz
            burstSt.source = 1;
            burstSt.manualMHz = atof(args.c_str()) / 1e6;
            burstSt.transients = true;
            burstRun = true;
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_overload_check") {
            // burst analysis: overload check with the downlink tap on the TETRA VFO
            burstSt.overloadCheck = (args == "1" || args == "true");
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_alarm_test") {
            // level alarm that triggers at once (automation tests)
            alarmSt.enabled = true;
            alarmSt.levelOn = true;
            alarmSt.levelBelow = 100.0f;
            alarmSt.holdS = 1;
            alarmSt.autoLog = false;
            alarmSt.beep = false;
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "load_trend_csv") {
            // open a CSV log in the trends view (documentation, tests)
            std::lock_guard<std::mutex> lck(trendReqMtx);
            trendLoadReq = args;
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "set_trend_tab") {
            std::lock_guard<std::mutex> lck(trendReqMtx);
            trendTabReq = std::clamp(atoi(args.c_str()), 0, 2);
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "make_report") {
            reportReq.store(true);   // made in the GUI thread
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "get_report") {
            std::lock_guard<std::mutex> lck(reportMtx);
            std::string r = reportResult;
            for (auto& ch : r) { if (ch == '"' || ch == '\\') { ch = '/'; } }
            return "{\"path\": \"" + r + "\"}";
        }
        if (cmd == "set_afc") {
            afcEnabled = (args == "1" || args == "true");
            return "{\"status\": \"ok\"}";
        }
        if (cmd == "get_measurements") {
            TetraMeasSnapshot m = meas.get();
            TxAnalysisResult r = txa.get();
            TetraBurstResult br = burstAn.get();
            int carrCnt, carrRun, carrSync;
            std::string bstat;
            {
                std::lock_guard<std::mutex> lck(dbgMtx);
                carrCnt = dbgCarr[0]; carrRun = dbgCarr[1]; carrSync = dbgCarr[2];
                bstat = burstStatus;
            }
            uint32_t tsTraffic = 0, tsAll = 0;
            for (int t = 0; t < 4; t++) { for (int c = 0; c < 4; c++) { tsAll += m.dlUseTotal[t][c]; } tsTraffic += m.dlUseTotal[t][3]; }
            TetraChannelResult mpr = chanAn.get();
            TetraVemResult vr = vemAn.get();
            int alarmTotal;
            bool alarmActive;
            {
                std::lock_guard<std::mutex> lck(dbgMtx);
                alarmTotal = dbgAlarmTotal;
                alarmActive = dbgAlarmActive;
            }
            char b[8192];
            snprintf(b, sizeof(b),
                     "{\"valid\": %s, \"sync\": %s, \"rx_state\": %d, \"mer_db\": %.2f, \"evm_pct\": %.2f, "
                     "\"iq_offset_db\": %.2f, \"irr_db\": %.2f, \"phase_err_deg\": %.3f, \"amp_err_pct\": %.3f, "
                     "\"input_rate\": %.1f, \"input_rate_ppm\": %.1f, \"bursts\": %u, \"resync_slip\": %u, "
                     "\"carrier_offset_hz\": %.2f, \"audio_dropped_s\": %.2f, \"vfo_offset_hz\": %.1f, "
                     "\"txa_valid\": %s, \"txa_chan_dbfs\": %.2f, \"txa_obw_hz\": %.1f, \"txa_bw26_hz\": %.1f, "
                     "\"txa_acp25\": [%.2f, %.2f], \"txa_acp_floor25\": [%.2f, %.2f], \"txa_leak_dbc\": %.2f, "
                     "\"stations\": %d, \"traffic\": %d, \"center_hz\": %.0f, \"in_samplerate\": %.0f, "
                     "\"burst_state\": %d, \"burst_continuous\": %s, \"burst_status\": \"%s\", \"carriers\": %d, \"carriers_running\": %d, \"carriers_sync\": %d, "
                     "\"aach_count\": %u, \"aach_traffic\": %u, \"trend_points\": %d, "
                     "\"burst_n_full\": %llu, \"burst_n_half\": %llu, \"burst_len_sym\": %.2f, \"burst_rise_sym\": %.2f, \"burst_fall_sym\": %.2f, "
                     "\"burst_ripple_pos_db\": %.2f, \"burst_ripple_neg_db\": %.2f, \"burst_off_dbc\": %.1f, \"burst_floor_dbc\": %.1f, "
                     "\"burst_gap_dbfs\": %.1f, "
                     "\"burst_trans_up_p25\": %.1f, \"burst_trans_mid_p25\": %.1f, \"burst_trans_n\": %d, "
                     "\"mp_valid\": %s, \"mp_slots\": %d, \"mp_quality\": %.1f, \"mp_echo_us\": %.1f, \"mp_echo_db\": %.1f, \"mp_spread_us\": %.1f, "
                     "\"alarms_total\": %d, \"alarm_active\": %s, \"band_valid\": %s, \"band_peak_dbfs\": %.1f, \"band_snr_db\": %.1f, \"sections\": %d, \"burst_desense_db\": %.2f, \"burst_desense_n\": %d, \"freq_ref\": %d, \"vem_grid\": %s, \"vem_n\": %d, \"vem_measured\": %llu, \"vem_rejected\": %llu, \"vem_rej_break\": %llu, \"vem_grid_jumps\": %llu, \"vem_rms_pct\": %.3f, \"vem_rms_max_pct\": %.3f, \"vem_peak_pct\": %.2f, \"vem_c0_pct\": %.3f, "
                     "\"ul_vem_on\": %s, \"ul_vem_n\": %d, \"ul_vem_rejected\": %llu, \"ul_vem_chk_n\": %d, \"ul_vem_chk_rms_max_pct\": %.3f, \"ul_vem_chk_peak_pct\": %.2f, "
                     "\"ul_vem_chk_c0_max_pct\": %.3f, \"ul_vem_dec_n\": %d, \"ul_vem_dec_rms_max_pct\": %.3f, \"ul_vem_oth_n\": %d, \"ul_freq_mean_hz\": %.2f, \"ul_freq_max_abs_hz\": %.2f}",
                     m.valid ? "true" : "false", m.symSync ? "true" : "false", m.rxState, m.merDb, m.evmPct,
                     m.iqOffsetDb, symbolExtractor.getImageRejectionDb(), symbolExtractor.getPhaseErrDeg(), symbolExtractor.getAmpErrPct(),
                     m.inputRate, m.inputRatePpm, m.bursts, m.resyncSlip,
                     m.carrierOffsetHz, (double)audioDecoupler.getDroppedSamples() / 8000.0, vfo ? vfo->getOffset() : 0.0,
                     r.valid ? "true" : "false", r.chanPowerDbfs, r.obwHz, r.bw26Hz,
                     r.acpDbc[2], r.acpDbc[3], r.acpFloorDbc[2], r.acpFloorDbc[3], r.carrierLeakDbc,
                     (int)subscribers.snapshot().size(), (int)subscribers.trafficSnapshot().size(),
                     gui::waterfall.getCenterFrequency(), sigpath::iqFrontEnd.getSampleRate(),
                     br.state, br.continuous ? "true" : "false", bstat.c_str(), carrCnt, carrRun, carrSync,
                     tsAll, tsTraffic, (int)meas.trend().copy(0).size(),
                     (unsigned long long)br.nFull, (unsigned long long)br.nHalf, nz(br.lengthSym), nz(br.riseSym), nz(br.fallSym),
                     nz(br.ripplePosDb), nz(br.rippleNegDb), nz(br.offBeforeDbc), nz(br.floorDbc),
                     nz(br.gapDbfs),
                     br.transValid ? (double)br.transDbc[0][3] : -999.0, br.transValid ? (double)br.transDbc[1][3] : -999.0, br.transN,
                     mpr.valid ? "true" : "false", mpr.slots, (double)mpr.quality, nz(mpr.mp.echoDelayUs), nz(mpr.mp.echoLevelDb), nz(mpr.mp.extraSpreadUs),
                     alarmTotal, alarmActive ? "true" : "false",
                     bandRes.valid ? "true" : "false", nz(bandRes.peakDbfs), nz(bandRes.snrDb), (int)secOrder.size(), nz(br.desenseDb), br.desenseN, freqRef,
                     vr.gridValid ? "true" : "false", vr.n, (unsigned long long)vr.measured, (unsigned long long)vr.rejected, (unsigned long long)vr.rejBreak, (unsigned long long)vr.gridJumps,
                     vr.n ? vr.rmsMean * 100.0 : -999.0, vr.n ? vr.rmsMax * 100.0 : -999.0, vr.n ? vr.peakMax * 100.0 : -999.0, vr.n ? vr.c0Mean * 100.0 : -999.0,
                     br.ulVem.on ? "true" : "false", br.ulVem.n, (unsigned long long)br.ulVem.rejected, br.ulVem.chk.n,
                     br.ulVem.chk.n ? br.ulVem.chk.rmsMax * 100.0 : -999.0, br.ulVem.chk.n ? br.ulVem.chk.peakMax * 100.0 : -999.0,
                     br.ulVem.chk.n ? br.ulVem.chk.c0Max * 100.0 : -999.0, br.ulVem.dec.n, br.ulVem.dec.n ? br.ulVem.dec.rmsMax * 100.0 : -999.0,
                     br.ulVem.oth.n, br.ulVem.n ? br.ulVem.freqMean : -999.0, br.ulVem.n ? br.ulVem.freqMaxAbs : -999.0);
            return b;
        }
        return "{\"error\": \"unknown command: " + cmd + "\"}";
    }

private:

    void startMeasurements() {
        meas.setGps(&gps);
        meas.setPositionSource([this]() { return posFix(); });
        meas.setPei(&pei);
        meas.setRadioStream(&rstream);
        meas.setLevelCal(levelCalEff);
        meas.setStationSource(&subscribers,
            [this](uint32_t ssi) -> std::string {
                RadioIdEntry e;
                if (!radioid.lookup(ssi, e)) { return ";"; }
                std::string info = e.info;
                for (auto& c : info) { if (c == ';') { c = ','; } }
                return e.callsign + ";" + info;
            },
            [this]() -> bool { return stationsOn; });
        meas.start(&mainDemodulator, &symbolExtractor, &osmotetradecoder,
            [this]() -> double {
                if (!vfo) { return 0.0; }
                return gui::waterfall.getCenterFrequency() + vfo->getOffset();
            },
            [this]() -> bool { return decoder_mode == 0; });
    }

    // parts of the measurement section that are also drawn elsewhere (settings,
    // instrument view): frequency reference, "Calibrate SDR", level calibration,
    // CRC table, event list
    static void drawFreqRefRow(TetraDemodulatorModule* _this, float menuWidth) {
        tw::Text(ui_text::T("Frequency reference:")); tw::SameNext();
        ImGui::SetNextItemWidth((std::min)(menuWidth - ImGui::GetCursorPosX(), 190.0f * style::uiScale));
        if (ImGui::Combo(CONCAT("##_tetra_fref_", _this->name), &_this->freqRef, "SDR internal\0External 10 MHz\0Calibrated (XO corr.)\0")) {
            config.acquire();
            config.conf[_this->name]["freqRef"] = _this->freqRef;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Which reference the SDR runs on. Only with an external 10 MHz\n"
                              "reference (or a calibration against one) is the carrier error\n"
                              "judged against the ETSI limit; otherwise it is marked indicative.\n"
                              "Set the SDR itself as well: USRP (B2xx) Source -> Clock: external;\n"
                              "Pluto+: reference input is a firmware setting of the device."));
        }
    }
    static void drawCalibrateRow(TetraDemodulatorModule* _this, const TetraMeasSnapshot& m) {
        ImVec4 good = tc::good();
        ImVec4 warn = tc::warn();
        ImVec4 bad = tc::bad();
        tw::Text(ui_text::T("Carrier vs. SYSINFO:")); tw::SameNext();
        if (!m.absErrValid) { tw::TextDisabled(ui_text::T("-- (needs decoder lock)")); }
        else {
            float ppm = (float)(m.absErrHz / (m.refFreqHz > 1e6 ? m.refFreqHz : 1e6) * 1e6);
            tw::TextColored(std::fabs(ppm) <= 0.2f ? good : (std::fabs(ppm) <= 1.0f ? warn : bad), "%+7.1f Hz (%+.3f ppm)", m.absErrHz, ppm);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Received carrier (VFO + offset) minus the DL frequency announced in SYSINFO.\n"
                                  "Independent of AFC. Contains BS error + SDR error; with a GPS-locked SDR\n"
                                  "this is the base station's frequency error (ETSI: +-0.2 ppm)."));
            }
            SourceFreqCorrInterface* fc = _this->findFreqInterface();
            if (fc && fc->corrAvailable()) {
                if (tw::SameButtonOrFull(CONCAT("Calibrate SDR##_tetra_cal_", _this->name))) {
                    double refHz = m.refFreqHz > 1e6 ? m.refFreqHz : 1e6;
                    double oldPpm = fc->corrPpm();
                    // carrier too high by e ppm -> SDR oscillator runs slow by e ppm
                    double newPpm = oldPpm - m.absErrHz / refHz * 1e6;
                    double res = fc->corrResolutionPpm();
                    if (res > 0) { newPpm = std::round(newPpm / res) * res; }
                    fc->setCorrPpm(newPpm);
                    char b[128];
                    snprintf(b, sizeof(b), "SDR calibrated: correction %+.3f -> %+.3f ppm (error was %+.1f Hz)", oldPpm, newPpm, m.absErrHz);
                    _this->meas.addEvent(b);
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Sets the SDR's oscillator correction so that this cell's carrier matches\n"
                                      "its SYSINFO frequency (current correction %+.3f ppm).\n"
                                      "Only use a cell whose frequency you trust (GPS-locked base station, or\n"
                                      "measured before with a reference-locked SDR). Let the SDR warm up first."),
                                      fc->corrPpm());
                }
            }
        }
    }
    static void drawCrcTable(TetraDemodulatorModule* _this, const TetraMeasSnapshot& m) {
        ImVec4 good = tc::good();
        ImVec4 warn = tc::warn();
        ImVec4 bad = tc::bad();
        ImVec4 val = tc::val();
        (void)val;
        static const char* chNames[4] = { "BSCH ", "SB2  ", "Half ", "SCH/F" };
        if (ImGui::BeginTable(CONCAT("##_tetra_crc_", _this->name), 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("CRC", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 4);
            ImGui::TableSetupColumn("1 s", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Total", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (int i = 0; i < 4; i++) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(chNames[i]);
                ImGui::TableSetColumnIndex(1);
                uint32_t n = m.crcOk[i] + m.crcFail[i];
                if (n) {
                    float f = 100.0f * m.crcFail[i] / n;
                    tw::TextColored(f == 0.0f ? good : (f < 5.0f ? warn : bad), "%u/%u fail", m.crcFail[i], n);
                } else { tw::TextDisabled("--"); }
                ImGui::TableSetColumnIndex(2);
                uint32_t nt = m.crcOkTotal[i] + m.crcFailTotal[i];
                if (nt) {
                    tw::Text("%.2f %% fail", 100.0 * m.crcFailTotal[i] / nt);
                } else { tw::TextDisabled("--"); }
            }
            ImGui::EndTable();
        }
    }
    // paged (instrument view dialog): all events, as many lines per page as fit; classic: the newest 30
    static void drawEventsBody(TetraDemodulatorModule* _this, bool paged = false) {
        ImVec4 warn = tc::warn();
        auto ev = _this->meas.getEvents();
        const std::string pgId = "ev" + _this->name;
        int perPage = (int)std::floor((ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing()) / ImGui::GetTextLineHeightWithSpacing());
        ListPage lp = paged ? _this->listPage(pgId, (int)ev.size(), perPage) : ListPage{ 0, (std::min)((int)ev.size(), 30) };
        if (ImGui::SmallButton(CONCAT("Clear##_tetra_evclr_", _this->name))) { _this->meas.clearEvents(); ev.clear(); lp.count = 0; }
        if (paged) { _this->pageBar(pgId, lp, true); }
        if (ev.empty()) { tw::TextDisabled("no events"); }
        ImGui::BeginGroup();
        for (int i = lp.first; i < lp.first + lp.count && i < (int)ev.size(); i++) {
            auto it = ev.rbegin() + i;   // newest first
            struct tm lt;
#ifdef _WIN32
            localtime_s(&lt, &it->t);
#else
            localtime_r(&it->t, &lt);
#endif
            char ts[16];
            strftime(ts, sizeof(ts), "%H:%M:%S", &lt);
            bool isLoss = it->text.rfind("SYNC", 0) == 0 || it->text.find("slip ") != std::string::npos;
            if (paged) {
                // one line per event (the page holds as many as fit): shortened to the width, full text as tooltip
                ImGui::TextDisabled("%s", ts);
                ImGui::SameLine();
                float room = ImGui::GetContentRegionAvail().x;
                std::string t = it->text;
                bool cut = ImGui::CalcTextSize(t.c_str()).x > room;
                if (cut) {
                    while (!t.empty() && ImGui::CalcTextSize((t + "...").c_str()).x > room) { t.pop_back(); }
                    t += "...";
                }
                if (isLoss) { ImGui::TextColored(warn, "%s", t.c_str()); }
                else { ImGui::TextUnformatted(t.c_str()); }
                if (cut && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", it->text.c_str()); }
                continue;
            }
            tw::TextDisabled("%s", ts); tw::SameNext();
            if (isLoss) { tw::TextColored(warn, "%s", it->text.c_str()); }
            else { ImGui::TextUnformatted(it->text.c_str()); }
        }
        ImGui::EndGroup();
        if (paged) { _this->pageWheel(pgId, lp); }
    }
    static void drawLevelCal(TetraDemodulatorModule* _this, float menuWidth) {
        // Level calibration
        tw::Text("Level cal. (dB):"); ImGui::SameLine();
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputFloat(CONCAT("##_tetra_lcal_", _this->name), &_this->levelCalDb, 0.0f, 0.0f, "%.1f")) {
            config.acquire();
            // remember the gain the calibration is made at (correction later)
            SourceGainInterface* cg = _this->findGainInterface();
            _this->levelCalGainDb = (cg && cg->gainControllable()) ? (float)cg->gainStepDb(cg->gainStep()) : NAN;
            if (std::isnan(_this->levelCalGainDb)) { config.conf[_this->name].erase("levelCalGainDb"); }
            else { config.conf[_this->name]["levelCalGainDb"] = _this->levelCalGainDb; }
            config.release(true);
            _this->levelCalEff = _this->levelCalDb;
            _this->meas.setLevelCal(_this->levelCalDb);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("dBm = dBFS + offset. Determine with a signal generator for your SDR\n"
                              "and frequency. The RF gain at the time of entry is remembered: later gain\n"
                              "changes are corrected from the SDR's gain table (about +-1 dB). 0 = dBFS."));
        }
        if (_this->levelCalDb != 0.0f && std::isnan(_this->levelCalGainDb) && _this->findGainInterface()) {
            tw::TextColored(tc::warn(), ui_text::T("Please enter the calibration again (gain at calibration unknown)"));
        }

    }

    static void drawMeasurements(TetraDemodulatorModule* _this, float menuWidth) {
        TetraMeasSnapshot m = _this->meas.get();
        ImVec4 good = tc::good();
        ImVec4 warn = tc::warn();
        ImVec4 bad = tc::bad();
        ImVec4 val = tc::val();

        // Level
        tw::Text("Level:"); tetra_help::tip(tetra_help::LEVEL); tw::SameNext();
        if (m.valid) {
            if (_this->levelCalDb != 0.0f) {
                tw::TextColored(val, "%6.1f dBm", m.levelDbfs + _this->levelCalEff); tw::SameTextDisabled("(%.1f dBFS)", m.levelDbfs);
                if (std::fabs(_this->levelCalEff - _this->levelCalDb) > 0.05f) {
                    tw::SameTextDisabled(ui_text::T("gain-corrected %+.1f dB"), _this->levelCalEff - _this->levelCalDb);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("The RF gain differs from the gain at calibration; the level is\n"
                                          "corrected by the difference from the SDR's gain table (about +-1 dB)."));
                    }
                }
            } else {
                tw::TextColored(val, "%6.1f dBFS", m.levelDbfs);
            }
        } else { tw::TextDisabled("--"); }
        // fixed row (rows must not appear/disappear, the lines below would jump)
        tw::Text("RF status:"); tetra_help::tip(tetra_help::RF_STATUS); tw::SameNext();
        if (!m.valid) { tw::TextDisabled("--"); }
        else if (m.peakDbfs > -3.0f) { tw::TextColored(bad, ui_text::T("ADC OVERLOAD (peak %.1f dBFS) - reduce gain"), m.peakDbfs); }
        else if (_this->bandRes.valid && _this->bandRes.peakDbfs > -3.0f) { tw::TextColored(bad, ui_text::T("ADC OVERLOAD by a signal in the band (%.1f dBFS)"), _this->bandRes.peakDbfs); }
        else if (m.levelDbfs > -15.0f) { tw::TextColored(warn, ui_text::T("level high (peak %.1f dBFS)"), m.peakDbfs); }
        else if (m.levelDbfs < -45.0f) { tw::TextColored(warn, ui_text::T("level low (peak %.1f dBFS)"), m.peakDbfs); }
        else { tw::TextColored(good, ui_text::T("OK (peak %.1f dBFS)"), m.peakDbfs); }

        // MER / EVM
        tw::Text("MER:"); tetra_help::tip(tetra_help::MER); tw::SameNext();
        if (m.valid && m.symSync) {
            tw::TextColored(m.merDb >= 20.0f ? good : (m.merDb >= 12.0f ? warn : bad), "%5.1f dB", m.merDb); tw::SameText(" decoder EVM"); tw::SameTextColored(val, "%4.1f %%", m.evmPct); tw::SameText(" peak"); tw::SameTextColored(val, "%4.0f %%", m.evmPeakPct);
        } else { tw::TextDisabled(ui_text::T("-- (no symbol sync)")); }
        ImGui::SetNextItemWidth(menuWidth);
        float merFrac = m.symSync ? std::clamp(m.merDb / 30.0f, 0.0f, 1.0f) : 0.0f;
        char merTxt[32];
        snprintf(merTxt, sizeof(merTxt), "%.1f dB", m.symSync ? m.merDb : 0.0f);
        ImGui::ProgressBar(merFrac, ImVec2(menuWidth, 0), merTxt);
        tw::Text("I/Q offset:"); tw::SameNext();
        if (!(m.valid && m.symSync)) { tw::TextDisabled("--"); }
        else {
            tw::TextColored(m.iqOffsetDb <= -30.0f ? good : (m.iqOffsetDb <= -20.0f ? warn : bad), "%5.1f dB", m.iqOffsetDb);
            tw::SameText(" MER w/o offset"); tw::SameTextColored(val, "%4.1f dB", m.merExclDb);
            if (ImGui::IsItemHovered() || ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("I/Q (origin) offset = unmodulated carrier component.\n"
                                  "Shifts every point cloud by the same vector.\n"
                                  "Cause: transmitter LO leakage, or the SDR's DC offset if the SDR\n"
                                  "is tuned exactly to the carrier. Test: move the SDR center away\n"
                                  "(VFO offset / Offset Tuning). If the offset stays, it is the transmitter."));
            }
        }

        tw::Text("I/Q imbalance:"); tw::SameNext();
        if (!(m.valid && m.symSync)) { tw::TextDisabled("--"); }
        else {
            float irr = _this->symbolExtractor.getImageRejectionDb();
            double k = _this->symbolExtractor.getImbalanceRatio();
            tw::TextColored(irr >= 30.0f ? good : (irr >= 20.0f ? warn : bad), "IRR %4.1f dB", irr);
            tw::SameNext();
            double gdb = (k < 0.99) ? 20.0 * std::log10((1.0 + k) / (1.0 - k)) : 99.0;
            double pdeg = 2.0 * std::asin((std::min)(k, 1.0)) * 180.0 / 3.14159265;
            tw::TextDisabled("(= %.2f dB or %.1f deg)", gdb, pdeg);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Image rejection of the transmitter's I/Q modulator, from a fit of\n"
                                  "r = mu*d + nu*conj(d) + c to the symbols. Shown as an equivalent pure\n"
                                  "gain imbalance or pure quadrature error. Typical SDR transmitters\n"
                                  "without calibration: 25-35 dB. Shows as two different point cloud sizes\n"
                                  "and contributes to EVM and to unequal lower/upper shoulders."));
            }
        }
        tw::Text(ui_text::T("Error split:")); tw::SameNext();
        if (!(m.valid && m.symSync)) { tw::TextDisabled("--"); }
        else {
            float ph = _this->symbolExtractor.getPhaseErrDeg();
            float am = _this->symbolExtractor.getAmpErrPct();
            tw::TextColored(val, "phase %.2f deg", ph); tw::SameTextColored(val, "amplitude %.2f %%", am); tw::SameNext();
            double rel = (am > 1e-3f) ? (ph * 3.14159265 / 180.0) / (am / 100.0) : 0.0;
            const char* why = rel > 2.0 ? "phase noise" : (rel < 0.5 ? "amplitude (AM)" : "noise-like");
            tw::TextDisabled("-> %s", why);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("RMS phase and amplitude error of the symbols around the fitted model.\n"
                                  "Both similar: additive noise (low level, interference).\n"
                                  "Phase clearly larger: phase noise / jitter of an oscillator.\n"
                                  "Amplitude clearly larger: compression, AM, level ripple."));
            }
        }

        // Frequency / clock
        tw::Text(ui_text::T("Carrier offset:")); tw::SameNext();
        if (m.valid && m.symSync) {
            // TS 100 394-1 7.3.2.2: BS +-0.2 ppm up to 520 MHz, +-0.1 ppm above.
            // Judged only with a reference: B.1.2.1 asks +-0.02 ppm for the test receiver.
            float lim = m.refFreqHz > 520e6 ? 0.1f : 0.2f;
            tw::TextColored(val, "%+7.1f Hz", m.carrierOffsetHz);
            if (_this->freqRef == 0) { tw::SameTextColored(val, "(%+.3f ppm)", m.carrierPpm); tw::SameTextDisabled("indicative"); }
            else { tw::SameTextColored(std::fabs(m.carrierPpm) <= lim ? good : bad, "(%+.3f ppm)", m.carrierPpm); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Carrier frequency error of the received cell (downlink).\n"
                                  "Nominal: %s %.4f MHz. Includes the SDR's own frequency error.\n"
                                  "TS 100 394-1 7.3.2: BS within +-%.1f ppm (MS +-100 Hz).\n"
                                  "B.1.2.1: the test receiver itself must be within +-0.02 ppm -\n"
                                  "only reachable with an external 10 MHz reference or a fresh\n"
                                  "calibration. Without one the value is indicative only."),
                                  m.refFromSysinfo ? "SYSINFO DL" : "VFO", m.refFreqHz / 1e6, lim);
            }
        } else { tw::TextDisabled("--"); }
        drawFreqRefRow(_this, menuWidth);
        tw::Text(ui_text::T("Symbol clock:")); tw::SameNext();
        if (m.valid && m.symSync) {
            tw::TextColored(val, "%+7.1f ppm", m.symbolRatePpm);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Symbol rate vs. 18 ksym/s, measured against the SDR clock.\nAveraged over ~2 s, includes SDR clock error."));
            }
        } else { tw::TextDisabled("--"); }
        tw::Text(ui_text::T("Input rate:")); tw::SameNext();
        if (m.inputRate <= 0.0) { tw::TextDisabled("--"); }
        else {
            // the PC clock is the reference: some 10 ppm are clock differences;
            // a deficit clearly beyond the uncertainty means lost samples
            double tol = 3.0 * m.inputRateUncPpm + 50.0;
            bool loss = m.inputRatePpm < -tol;
            bool warnSt = !loss && std::fabs(m.inputRatePpm) > tol;
            tw::TextColored(loss ? bad : (warnSt ? warn : good), "%.0f S/s (%+.0f +-%.0f ppm)", m.inputRate, m.inputRatePpm, m.inputRateUncPpm);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Samples per second arriving at the TETRA Analyzer (nominal 72000),\n"
                                  "least-squares rate over the last %.0f s against the PC clock.\n"
                                  "+-: statistical uncertainty (SDRs deliver samples in blocks).\n"
                                  "Red = clearly fewer samples than nominal: samples are lost (USB, CPU,\n"
                                  "audio device). Cross-check: 'Re-locks with timing slip' must not grow."),
                                  m.inputRateWindowS);
            }
        }
        tw::Text(ui_text::T("Audio drops:")); tw::SameNext();
        {
            double droppedS = (double)_this->audioDecoupler.getDroppedSamples() / 8000.0;
            if (droppedS <= 0.0) { tw::TextColored(good, "none"); }
            else { tw::TextColored(warn, ui_text::T("%.1f s (audio sink too slow)"), droppedS); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Decoded TETRA audio discarded because the audio sink did not take it in time.\n"
                                  "The audio path is decoupled: a slow sink costs audio, never RF samples."));
            }
        }
        drawCalibrateRow(_this, m);
        _this->drawAfcGain(menuWidth, m);

        if (_this->decoder_mode == 0) {
            // Bit errors in known bits (training sequences, FCF, tail bits)
            tw::Text("Raw BER:"); tw::SameNext();
            if (m.ber >= 0.0) {
                tw::TextColored(m.ber < 1e-3 ? good : (m.ber < 1e-2 ? warn : bad), "%.1e", m.ber); tw::SameText(" total"); tw::SameTextColored(val, "%.1e", m.berTotal);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Bit error ratio in known bits before channel decoding\n(training sequences, frequency correction field, tail bits)."));
                }
            } else { tw::TextDisabled("--"); }
            tw::Text("Bursts/s:"); tw::SameTextColored(val, "%u", m.bursts); tw::SameText(ui_text::T(" with errors")); tw::SameTextColored(m.tolerated ? warn : val, "%u", m.tolerated); tw::SameText(ui_text::T(" sync lost")); tw::SameTextColored(m.syncLostTotal ? warn : val, "%u", m.syncLostTotal);
            {
                tw::Text("Re-locks:"); tw::SameTextColored(m.resyncSlip ? bad : val, "%u with timing slip", m.resyncSlip); tw::SameTextColored(val, " %u without", m.resyncNoSlip);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("After a sync loss the new burst timing is compared with the old one.\n"
                                      "Timing slip = symbols were lost or inserted in the sample stream\n"
                                      "(USB drops, CPU overload, SDR glitch e.g. during a gain change).\n"
                                      "No slip = the burst itself was corrupted (signal: fading, interference)."));
                }
            }

            drawCrcTable(_this, m);
        }

        if (ImGui::TreeNode(CONCAT("Events##_tetra_events_", _this->name))) {
            drawEventsBody(_this);
            ImGui::TreePop();
        }
        if (ImGui::Button(CONCAT("Reset totals##_tetra_rst_", _this->name), ImVec2(menuWidth, 0))) {
            _this->meas.resetTotals();
        }

        drawLevelCal(_this, menuWidth);

        // CSV logging
        bool logging = _this->meas.isLogging();
        if (logging) { style::beginDisabled(); }
        if (_this->logFolder.render("##_tetra_logdir_" + _this->name)) {
            if (_this->logFolder.pathIsValid()) {
                config.acquire();
                config.conf[_this->name]["logPath"] = _this->logFolder.path;
                config.release(true);
            }
        }
        if (logging) { style::endDisabled(); }
        if (!logging) {
            bool canLog = _this->logFolder.pathIsValid();
            if (!canLog) { style::beginDisabled(); }
            if (ImGui::Button(CONCAT("Start CSV log##_tetra_log_", _this->name), ImVec2(menuWidth, 0))) {
                std::string err;
                if (!_this->meas.startLog(_this->logFolder.expandString(_this->logFolder.path), err)) {
                    _this->logError = err;
                    flog::error("TETRA: {}", err);
                } else {
                    _this->logError.clear();
                    std::string lp = _this->meas.getLogPath();
                    if (_this->carrierMon.count() > 0 && lp.size() > 4) {
                        _this->carrierMon.startLog(lp.substr(0, lp.size() - 4) + "_carriers.csv", _this->levelCalEff);
                    }
                }
            }
            if (!canLog) { style::endDisabled(); }
        } else {
            if (ImGui::Button(CONCAT("Stop CSV log##_tetra_log_", _this->name), ImVec2(menuWidth, 0))) {
                _this->meas.stopLog();
                _this->carrierMon.stopLog();
            }
            tw::TextDisabled("%s", _this->meas.getLogPath().c_str());
        }
        if (!_this->logError.empty()) {
            tw::TextColored(bad, "%s", _this->logError.c_str());
        }
    }

    void startNetwork() {
        stopNetwork();
        try {
            conn = net::openudp(hostname, port);
        } catch (std::runtime_error& e) {
            flog::error("Network error: %s\n", e.what());
        }
    }

    void stopNetwork() {
        if (conn) { conn->close(); }
    }

    void setMode() {
        // Keep symbolExtractor.out single-consumer: osmo-tetra reads dibits directly,
        // NETSYMS uses the unpacked bit stream.
        osmotetradecoder.stop();
        osmotetradecoder.setInput(nullptr);
        demodSink.stop();
        demodSink.setInput(nullptr);
        bitsUnpacker.stop();

        if(decoder_mode == 0) {
            // osmo-tetra mode consumes dibits from symbolExtractor.out.
            osmotetradecoder.setInput(&symbolExtractor.out);
            osmotetradecoder.start();
        } else {
            bitsUnpacker.start();
            //network syms mode: use demodSink
            demodSink.setInput(&bitsUnpacker.out);
            demodSink.start();
        }
        config.acquire();
        config.conf[name]["mode"] = decoder_mode;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if(!_this->enabled) {
            style::beginDisabled();
        }

        tw::TextDisabled("TETRA Analyzer v" TETRA_PLUGIN_VERSION);
        if (_this->alarmSt.enabled && _this->alarms.any()) {
            tw::TextColored(tc::bad(), "ALARM: %s", _this->alarms.activeText().c_str());
        }
        // own audio volume / mute, independent of the Radio module
        tw::Text("Audio:"); ImGui::SameLine();
        sigpath::sinkManager.showVolumeSlider(_this->name, "##_tetra_vol_", menuWidth - ImGui::GetCursorPosX(), 0, 2, false);
        _this->drawListen(menuWidth);
        {
            int hm = _this->hamMode ? 1 : 0;
            if (tw::Segmented(CONCAT("_tetra_netmode_", _this->name), &hm, "ETSI\0Amateur radio\0")) {
                _this->hamMode = (hm == 1);
                _this->applyDuplexMode();
                config.acquire();
                config.conf[_this->name]["hamMode"] = _this->hamMode;
                config.release(true);
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Duplex table for the uplink frequency (SYSINFO): ETSI or amateur radio")); }
            _this->drawStationsSwitch();
        }
        if (_this->instUi) {
            if (tw::SameSmallButton(CONCAT("Settings...##_tetra_inst_set_", _this->name))) { _this->settingsOpen = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Settings of the analyzer")); }
        }
        else if (tw::SameSmallButton(CONCAT("Layout...##_tetra_layout_", _this->name))) { ImGui::OpenPopup(CONCAT("##_tetra_layout_pop_", _this->name)); }
        if (!_this->instUi && ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Layout presets: sections as tiles in a column next to the waterfall")); }
        if (!_this->instUi) {
            // visible way back from the classic layout to the instrument view
            if (tw::SameSmallButton(CONCAT("Instrument view##_tetra_back_inst_", _this->name))) { _this->instUi = true; _this->saveInstConfig(); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Back to the instrument view: modes and softkeys on the right")); }
        }
        if (ImGui::BeginPopup(CONCAT("##_tetra_layout_pop_", _this->name))) {
            if (ImGui::MenuItem(ui_text::T("Measuring station"))) { _this->applyLayout(1); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Constellation, measurements and trends as tiles on the right,\nstations & traffic below the waterfall (amateur radio mode)")); }
            if (ImGui::MenuItem(ui_text::T("Drive test"))) { _this->applyLayout(2); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("GPS / coverage map, measurements and trends as tiles on the right")); }
            if (ImGui::MenuItem(ui_text::T("Classic (all in the menu)"))) { _this->applyLayout(0); }
            // back to the standard user interface (its Settings dialog has no menu link)
            if (ImGui::MenuItem(ui_text::T("Instrument view"))) { _this->instUi = true; _this->saveInstConfig(); }
            ImGui::Separator();
            tw::TextDisabled(ui_text::T("Tile content: menu in each tile header. Sizes: drag\nthe dividers. Everything is kept for the next start;\n'Reset' in the tile column restores the preset."));
            ImGui::EndPopup();
        }
        if (_this->decoder_mode != 0) {
            tw::TextColored(tc::warn(), ui_text::T("NETSYMS mode: built-in decoder and decoder-based\nmeasurements are off (see NETSYMS at the bottom)."));
        }

        // sections in the user's order (drag the grip on the right of a header,
        // or right-click it)
        for (int id : _this->secOrder) { _this->drawSection(id, menuWidth); }
        _this->applySectionMove();

        // NETSYMS (advanced): own header at the end, closed by default
        std::string nsLabel = std::string(_this->decoder_mode != 0 ? "NETSYMS symbol streaming (active)" : "NETSYMS symbol streaming (advanced)") + "###_tetra_netsyms_hdr_" + _this->name;
        bool nsOpen = ImGui::CollapsingHeader(nsLabel.c_str());
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Streams the demodulated symbols over UDP to an external decoder.\nWhile active, the built-in decoder and all measurements that need it are off."));
        }
        if (nsOpen) { _this->drawNetsyms(menuWidth); }
        if(!_this->enabled) {
            style::endDisabled();
        }
    }

    // NETSYMS symbol streaming: decoder choice, UDP target, start / stop
    void drawNetsyms(float menuWidth) {
        TetraDemodulatorModule* _this = this;
        {
            int dm = _this->decoder_mode == 0 ? 0 : 1;
            if (tw::Segmented(CONCAT("_tetra_dmode_", _this->name), &dm, "Built-in decoder\0NETSYMS over UDP\0")) {
                _this->decoder_mode = dm;   // 0 osmo-tetra, 1 network symbol streaming
                _this->setMode();
            }
        }
        if (_this->decoder_mode != 0) {
            //NETWORK SYM STREAMING
            ImGui::BoxIndicator(ImGui::GetFontSize()*2, _this->symbolExtractor.sync ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255));
            tw::SameText(" Sync");
            ImGui::BoxIndicator(menuWidth, _this->tsfound ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255));
            tw::SameText(ui_text::T(" Training sequences"));

            bool netActive = (_this->conn && _this->conn->isOpen());
            if(netActive) { style::beginDisabled(); }
            if (ImGui::InputText(CONCAT("UDP ##_tetrademod_host_", _this->name), _this->hostname, 1023)) {
                config.acquire();
                config.conf[_this->name]["hostname"] = _this->hostname;
                config.release(true);
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
            if (ImGui::InputInt(CONCAT("##_tetrademod_port_", _this->name), &(_this->port), 0, 0)) {
                config.acquire();
                config.conf[_this->name]["port"] = _this->port;
                config.release(true);
            }
            if(netActive) { style::endDisabled(); }

            if (netActive && ImGui::Button(CONCAT("Net stop##_tetrademod_net_stop_", _this->name), ImVec2(menuWidth, 0))) {
                _this->stopNetwork();
                config.acquire();
                config.conf[_this->name]["sending"] = false;
                config.release(true);
            } else if (!netActive && ImGui::Button(CONCAT("Net start##_tetrademod_net_stop_", _this->name), ImVec2(menuWidth, 0))) {
                _this->startNetwork();
                config.acquire();
                config.conf[_this->name]["sending"] = true;
                config.release(true);
            }

            ImGui::TextUnformatted("Net status:");
            tw::SameNext();
            if (netActive) {
                tw::TextColored(tc::good(), "Sending");
            } else {
                ImGui::TextUnformatted("Idle");
            }
        }
    }

    // ---------------- Duplex tables: ETSI (fixed) / amateur radio (file) ----------------

    static std::string rootDir() {
        return (std::string)core::args["root"];
    }

    static std::string hamTablePath() {
        return rootDir() + "/tetra_duplex_ham.json";
    }

    // Default amateur radio values: ETSI, except the 70 cm band (band 4 = 400 MHz)
    // where the duplex spacings commonly used by amateur TETRA repeaters apply.
    static int hamDefault(int d, int b) {
        if (b == 4) {
            switch (d) {
            case 0: return 9000;
            case 1: return 7600;
            case 3: return 8000;
            case 4: return 9400;
            case 5: return 4800;
            case 7: return 7600;
            default: break;
            }
        }
        return tetra_get_duplex_spacing_etsi_khz(d, b);
    }
    static const int HAM_DEFAULTS_VERSION = 2;

    void loadHamTable(const json& legacy) {
        // Start from the amateur radio defaults
        for (int d = 0; d < 8; d++) {
            for (int b = 0; b < 16; b++) { hamTable[d][b] = hamDefault(d, b); }
        }
        std::string path = hamTablePath();
        if (std::filesystem::exists(path)) {
            try {
                std::ifstream f(path);
                json j = json::parse(f, nullptr, true, true);
                for (int d = 0; d < 8; d++) {
                    std::string key = "table_" + std::to_string(d);
                    if (!j.contains(key)) { continue; }
                    for (int b = 0; b < 16 && b < (int)j[key].size(); b++) {
                        int v = j[key][b].get<int>();
                        hamTable[d][b] = std::clamp(v, -1, 1000000);
                    }
                }
                hamTableStatus = "Loaded " + path;
                // Files written before the HAM defaults existed hold the plain ETSI
                // values for band 4: move those (untouched) entries to the defaults.
                int ver = j.contains("defaults_version") ? j["defaults_version"].get<int>() : 1;
                if (ver < HAM_DEFAULTS_VERSION) {
                    for (int d = 0; d < 8; d++) {
                        if (hamTable[d][4] == tetra_get_duplex_spacing_etsi_khz(d, 4)) { hamTable[d][4] = hamDefault(d, 4); }
                    }
                    saveHamTable();
                    hamTableStatus = "Updated to amateur radio defaults (70 cm): " + path;
                }
            }
            catch (const std::exception& e) {
                hamTableStatus = std::string("Error in ") + path + ": " + e.what() + " (using ETSI values, file not overwritten)";
                flog::error("TETRA: {}", hamTableStatus);
                return;
            }
        }
        else {
            if (legacy.is_array()) {
                try {
                    for (int d = 0; d < 8; d++) {
                        for (int b = 0; b < 16; b++) { hamTable[d][b] = legacy[d][b].get<int>(); }
                    }
                }
                catch (...) {}
            }
            saveHamTable();
        }
    }

    void saveHamTable() {
        std::string path = hamTablePath();
        std::string tmp = path + ".new";
        {
            std::ofstream f(tmp);
            if (!f) {
                hamTableStatus = "Cannot write " + path;
                return;
            }
            f << "{\n";
            f << "  \"_comment\": \"TETRA amateur radio duplex spacing tables. table_N = duplex spacing index from SYSINFO, "
                 "16 values = frequency band 0..15 (band n = n*100 MHz). Values in kHz, -1 = not defined. "
                 "Edit here or in SDR++; reload with the button in the TETRA menu.\",\n";
            f << "  \"defaults_version\": " << HAM_DEFAULTS_VERSION << ",\n";
            for (int d = 0; d < 8; d++) {
                f << "  \"table_" << d << "\": [";
                for (int b = 0; b < 16; b++) { f << hamTable[d][b] << (b < 15 ? ", " : ""); }
                f << "]" << (d < 7 ? "," : "") << "\n";
            }
            f << "}\n";
        }
        std::error_code ec;
        std::filesystem::rename(tmp, path, ec);
        hamTableStatus = ec ? ("Cannot write " + path) : ("Saved " + path);
    }

    void applyDuplexMode() {
        if (hamMode) {
            for (int d = 0; d < 8; d++) {
                for (int b = 0; b < 16; b++) { tetra_set_duplex_spacing_khz(d, b, hamTable[d][b]); }
            }
        }
        else {
            tetra_reset_duplex_spacing_etsi();
        }
    }

    void drawDuplexEditor(float menuWidth) {
        if (!sectionHeader(S_DUP, CONCAT("Duplex spacing table##_tetra_dup_", name))) { return; }

        static const char* tableNames = "Table 0\0Table 1\0Table 2\0Table 3\0Table 4\0Table 5\0Table 6\0Table 7\0";
        ImGui::SetNextItemWidth(menuWidth);
        ImGui::Combo(CONCAT("##_tetra_dup_tbl_", name), &duplexEditTable, tableNames);
        if (hamMode) {
            tw::TextDisabled(ui_text::T("Amateur radio tables (kHz, -1 = undefined)."));
        }
        else {
            tw::TextDisabled(ui_text::T("ETSI TS 100 392-15 values (read only)."));
        }

        bool changed = false;
        int netTable = osmotetradecoder.getDuplexIdx();
        int netBand = osmotetradecoder.getFreqBand();
        bool locked = (osmotetradecoder.getRxState() == 2);

        if (ImGui::BeginTable(CONCAT("##_tetra_dup_tab_", name), 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("Band", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 6);
            ImGui::TableSetupColumn("kHz", ImGuiTableColumnFlags_WidthStretch);
            for (int b = 0; b < 16; b++) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                bool active = locked && netTable == duplexEditTable && netBand == b;
                int32_t etsi = tetra_get_duplex_spacing_etsi_khz(duplexEditTable, b);
                int val = hamMode ? hamTable[duplexEditTable][b] : etsi;
                if (active) {
                    tw::TextColored(tc::good(), "%2d %4d MHz", b, b * 100);
                } else {
                    tw::Text("%2d %4d MHz", b, b * 100);
                }
                ImGui::TableSetColumnIndex(1);
                if (!hamMode) {
                    if (val < 0) { tw::TextDisabled("--"); } else { tw::Text("%d", val); }
                    continue;
                }
                ImGui::SetNextItemWidth(-FLT_MIN);
                bool differs = (val != hamDefault(duplexEditTable, b));
                if (differs) { ImGui::PushStyleColor(ImGuiCol_Text, tc::orange()); }
                if (ImGui::InputInt(CONCAT("##_tetra_dup_v_" + std::to_string(duplexEditTable) + "_" + std::to_string(b) + "_", name), &val, 0, 0)) {
                    hamTable[duplexEditTable][b] = std::clamp(val, -1, 1000000);
                    changed = true;
                }
                if (differs) { ImGui::PopStyleColor(); }
            }
            ImGui::EndTable();
        }

        if (hamMode) {
            float w3 = menuWidth / 3.0f - 4;
            if (ImGui::Button(CONCAT("Table = default##_tetra_dup_rst1_", name), ImVec2(w3, 0))) {
                for (int b = 0; b < 16; b++) { hamTable[duplexEditTable][b] = hamDefault(duplexEditTable, b); }
                changed = true;
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Amateur radio defaults: ETSI values, 70 cm (band 4):\n"
                                  "Table 0 9.0 MHz, 1 7.6 MHz, 3 8.0 MHz, 4 9.4 MHz, 5 4.8 MHz, 7 7.6 MHz"));
            }
            if (tw::SameButton(CONCAT("Reload file##_tetra_dup_rl_", name), ImVec2(w3, 0))) {
                loadHamTable(json());
                applyDuplexMode();
            }
            if (tw::SameButton(CONCAT("Save file##_tetra_dup_sv_", name), ImVec2(w3, 0))) {
                saveHamTable();
            }
            if (changed) {
                saveHamTable();
                applyDuplexMode();
            }
            tw::TextDisabled("%s", hamTableStatus.c_str());
        }
        tw::TextDisabled(ui_text::T("Changes apply with the next SYSINFO."));
    }

    // ---------------- AFC (VFO follows the carrier) and automatic RF gain ----------------

    SourceGainInterface* findGainInterface() {
        std::string sel = sigpath::sourceManager.getSelectedName();
        auto list = core::moduleManager.getAllInterfaces<SourceGainInterface>("SourceGainInterface");
        for (auto* g : list) {
            if (g && g->gainSourceName() == sel) { return g; }
        }
        return nullptr;
    }

    SourceFreqCorrInterface* findFreqInterface() {
        std::string sel = sigpath::sourceManager.getSelectedName();
        auto list = core::moduleManager.getAllInterfaces<SourceFreqCorrInterface>("SourceFreqCorrInterface");
        for (auto* f : list) {
            if (f && f->corrSourceName() == sel) { return f; }
        }
        return nullptr;
    }

    void drawAfcGain(float menuWidth, const TetraMeasSnapshot& m) {
        ImVec4 good = tc::good();
        ImVec4 warn = tc::warn();
        if (toggle(CONCAT("AFC (follow carrier)##_tetra_afc_", name), &afcEnabled)) {
            config.acquire();
            config.conf[name]["afc"] = afcEnabled;
            config.release(true);
            afcAnchorValid = false;
            afcStatus.clear();
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Moves the VFO so the carrier stays centered (for SDRs that drift).\n"
                              "Only acts while the decoder is locked; locks the cell automatically.\n"
                              "Pull-in limited to +-6 kHz around the frequency the cell announces\n(SYSINFO; otherwise from where AFC started). The value is the offset from it.\n"
                              "Leave off with a GPS/TCXO-stabilised SDR for pure measurements."));
        }
        if (afcEnabled) {
            tw::SameNext();
            if (afcAnchorValid) {
                tw::TextColored(afcStatus.empty() ? good : warn, "%+.0f Hz", afcLastSet - afcAnchor);
            }
            else {
                tw::TextDisabled(ui_text::T("waiting for lock"));
            }
            if (!afcStatus.empty()) { tw::SameTextColored(warn, "(limit)"); if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", afcStatus.c_str()); } }
        }

        drawSdrAdvice(menuWidth);
        if (toggle(CONCAT("Lock VFO##_tetra_vfolock_", name), &vfoLocked)) {
            config.acquire();
            config.conf[name]["vfoLocked"] = vfoLocked;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("The mouse no longer tunes the TETRA VFO: clicking or dragging in the\n"
                              "spectrum / waterfall moves the view instead, the wheel does nothing.\n"
                              "When the view is dragged past the band edge the SDR is retuned and the\n"
                              "VFO keeps its frequency (the view stops where the VFO would leave the band).\n"
                              "AFC and frequency entry still work."));
        }
        {
            std::string sl = std::string("Snap to carrier##_tetra_snap_") + name;
            if (tw::SameCheckbox(sl.c_str(), &snapCarrier)) {
                config.acquire();
                config.conf[name]["snapCarrier"] = snapCarrier;
                config.release(true);
            }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("A click / drag with the mouse that tunes the TETRA VFO ends on the centre of\n"
                              "the strongest carrier within +-25 kHz (spectrum of the raw samples, 6.25 kHz\n"
                              "raster when within 1 kHz of it). Works zoomed out as well. Then tick Lock VFO\n"
                              "to keep it there while moving the view."));
        }
        if (!snapStatus.empty()) { tw::SameTextDisabled("%s", snapStatus.c_str()); }

        SourceGainInterface* g = findGainInterface();
        if (toggle(CONCAT("Auto RF gain##_tetra_agc_", name), &autoGain)) {
            config.acquire();
            config.conf[name]["autoGain"] = autoGain;
            config.release(true);
            gainStatus.clear();
            gainLastSet = -1;
            restartLevelling();
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Looks for the best signal-to-noise ratio with as little gain as possible:\n"
                              "steps up (3 dB every 4 s) while the SNR still improves, steps back once\n"
                              "the noise floor only rises with the gain, and goes down at once when the\n"
                              "ADC peak over the whole SDR bandwidth or the TETRA peak nears full scale.\n"
                              "Supported: RTL-SDR (tuner AGC off), PlutoSDR (gain mode Manual),\n"
                              "Airspy (Sensitive or Linear mode), USRP, HackRF (LNA + VGA),\n"
                              "BladeRF (gain mode Manual), LimeSDR, SDRplay (IF gain, IF AGC off).\n"
                              "Spectran: set the reference level in the Spectran software.\n"
                              "Strong signals elsewhere in the SDR bandwidth are taken into account\n"
                              "(ADC peak of the whole band)."));
        }
        tw::SameNext();
        if (g) {
            if (g->gainControllable()) {
                tw::TextColored(autoGain ? good : tc::grey(), "%s", g->gainLabel(g->gainStep()).c_str());
            }
            else {
                tw::TextDisabled(ui_text::T("(hardware AGC on / not running)"));
            }
        }
        else {
            // Advisor for sources without gain interface
            if (m.valid) {
                if (m.peakDbfs > -6.0f || m.levelDbfs > -20.0f) { tw::TextColored(warn, ui_text::T("reduce gain")); }
                else if (m.levelDbfs < -35.0f) { tw::TextColored(warn, ui_text::T("increase gain")); }
                else { tw::TextColored(good, "gain OK"); }
            }
        }
        if (!gainStatus.empty()) { tw::SameTextDisabled("(?)"); if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", gainStatus.c_str()); } }
        if (autoGain && g && g->gainControllable()) {
            ImGui::SetNextItemWidth((std::min)(menuWidth * 0.55f, 170.0f * style::uiScale));
            if (ImGui::Combo(CONCAT("##_tetra_gmode_", name), &gainMode, "Level and hold\0Follow\0Automatic (GPS)\0")) {
                config.acquire();
                config.conf[name]["gainMode"] = gainMode;
                config.release(true);
                restartLevelling();
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Level and hold: find the best gain once, then keep it fixed, so all\n"
                                  "results of a measurement series are taken with the same receiver\n"
                                  "settings. A warning asks for re-levelling if the ADC nears clipping\n"
                                  "or the SNR drops by more than 6 dB.\n"
                                  "Follow: adjust continuously (every step is logged).\n"
                                  "Automatic: follow while moving (GPS speed above 5 km/h over 10 s),\n"
                                  "hold after 30 s standing still or without GPS fix. With a level\n"
                                  "calibration (dBm) it always holds - the calibration is only valid\n"
                                  "at the gain it was made with."));
            }
            if (tw::SameButtonOrFull(CONCAT("Re-level##_tetra_relevel_", name))) {
                restartLevelling();
                meas.addEvent("Re-levelling requested");
            }
            bool follow = gainFollowNow();
            if (follow) { tw::TextColored(good, "following"); if (gainMoving) { tw::SameTextDisabled("(moving, %.0f km/h)", gainSpeedAvg); } }
            else if (gainHolding) { tw::TextColored(good, "held"); tw::SameTextDisabled("(levelled %s)", gainHeldAt.c_str()); }
            else { tw::TextColored(warn, "levelling..."); }
            if (!gainHoldWarn.empty()) { tw::TextColored(tc::bad(), "%s", gainHoldWarn.c_str()); }
            if (!calAllowsFollow() && gainMode == 1) { tw::TextColored(warn, ui_text::T("Level calibration without known gain: dBm wrong after gain steps.")); }
            if (!calAllowsFollow() && gainMode == 2 && gainMoving) { tw::TextDisabled(ui_text::T("moving, but held: calibration gain unknown")); }
        }
        // whole-band view: ADC peak over the full SDR bandwidth and channel SNR
        tw::Text("Band:"); tw::SameNext();
        if (bandRes.valid) {
            ImVec4 pc = bandRes.peakDbfs > -3.0f ? tc::bad() : (bandRes.peakDbfs > -10.0f ? tc::warn() : tc::good());
            tw::TextColored(pc, ui_text::T("ADC peak %.1f dBFS"), bandRes.peakDbfs);
            if (!std::isnan(bandRes.snrDb)) { tw::SameText(" SNR"); tw::SameTextColored(tc::val(), "%.1f dB", bandRes.snrDb); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("ADC peak: largest I/Q value over the whole SDR bandwidth in the last second\n"
                                  "(any signal, not only TETRA). Above -3 dBFS the ADC clips.\n"
                                  "SNR: TETRA channel against the noise floor 30-400 kHz around it\n"
                                  "(per 1 kHz bin, coarse). Auto RF gain looks for the lowest gain\n"
                                  "that still gives the best SNR."));
            }
        }
        else { tw::TextDisabled("--"); }
    }

    // Called every frame from the GUI thread
    // Snap to carrier: watch mouse tunes of the TETRA VFO (GUI thread)
    void snapLoop() {
        if (!vfo || !vfo->wtfVFO) { snapPending = false; snapMouseDown = false; return; }
        double cur = gui::waterfall.getCenterFrequency() + vfo->getOffset();
        bool inSpec = gui::waterfall.mouseInFFT || gui::waterfall.mouseInWaterfall;
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && inSpec) {
            snapMouseDown = true;
            snapStartFreq = cur;
        }
        if (snapMouseDown && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            snapMouseDown = false;
            bool ours = gui::waterfall.selectedVFO == name;
            if (snapCarrier && !vfoLocked && ours && std::fabs(cur - snapStartFreq) > 1.0) {
                snapPending = true;
                snapClickOffset = vfo->getOffset();
                snapReqTime = std::chrono::steady_clock::now();
                snapStatus = "searching...";
            }
        }
        if (!snapPending) { return; }
        // a newer tune (frequency entry, another click) cancels the snap
        if (std::fabs(vfo->getOffset() - snapClickOffset) > 1.0) { snapPending = false; snapStatus.clear(); return; }
        double off = 0.0;
        int r = bandMon.snapCarrier(snapClickOffset, off);
        if (r == 1) {
            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - snapReqTime).count() > 4.0) {
                snapPending = false;
                snapStatus = "no samples";
            }
            return;
        }
        snapPending = false;
        if (r == 2) { snapStatus = "no carrier near the click"; return; }
        snapStatus.clear();
        tuner::tune(tuner::TUNER_MODE_NORMAL, name, gui::waterfall.getCenterFrequency() + off);
    }

    // per-frame work, normally run from onWaterfallDrawn; drawInstMain runs it
    // itself because the core does not emit that event while a module view
    // replaces the waterfall
    // Value colours of the theme ("Value*" keys), used by tc::val/good/warn/bad
    static void refreshThemeValues() {
        tc::ThemeValues t = {};
        gui::themeManager.getExtraColor("ValueText", t.text);
        gui::themeManager.getExtraColor("ValueGood", t.good);
        gui::themeManager.getExtraColor("ValueWarn", t.warn);
        gui::themeManager.getExtraColor("ValueBad", t.bad);
        tc::setThemeValues(t);
    }

    void frameWork() {
        frameCount++;
        iqRecLoop();
        voiceRecLoop();
        fileNoticeLoop();
        refreshThemeValues();
        txaLoop();
        extraLoops();
        controlLoops();
        drawFloatingWindows();
    }

    void controlLoops() {
        if (vfo && vfo->wtfVFO) { vfo->wtfVFO->positionLocked = enabled && vfoLocked; }
        updatePanels();
        if (!enabled) { return; }
        listenLoop();
        snapLoop();
        double propT = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (posRunning() && propView.due(propT)) {
            // propagation diagram: level / MER with position (only the locked cell, if locked)
            GpsFix pf = posFix();
            TetraMeasSnapshot pm = meas.get();
            bool cellOk = !meas.getCellLock().active || pm.cellMatch == 1;
            float lv = (pm.valid && cellOk) ? pm.levelDbfs + levelCalEff : NAN;
            float mr = (pm.valid && cellOk && pm.symSync) ? pm.merDb : NAN;
            propView.feed(propT, pf.valid, pf.lat, pf.lon, lv, mr);
        }
        {
            // dBm calibration follows the RF gain (difference from the gain table)
            float eff = levelCalDb;
            SourceGainInterface* cg = findGainInterface();
            if (levelCalDb != 0.0f && !std::isnan(levelCalGainDb) && cg && cg->gainControllable()) {
                eff = levelCalDb - ((float)cg->gainStepDb(cg->gainStep()) - levelCalGainDb);
            }
            if (eff != levelCalEff) { levelCalEff = eff; meas.setLevelCal(levelCalEff); }
        }
        // first start (centre still at the edition default 439 MHz): put the
        // top of the SDR band at 440 MHz, where the amateur TETRA cells are
        if (!startViewDone && gui::mainWindow.sdrIsRunning() && sigpath::iqFrontEnd.getSampleRate() > 0) {
            startViewDone = true;
            if (std::fabs(gui::waterfall.getCenterFrequency() - 439000000.0) < 1.0) { applyStartView(); }
            config.acquire();
            config.conf[name]["startViewV21"] = true;
            config.release(true);
        }
        auto now = std::chrono::steady_clock::now();
        if (bandMon.isRunning() && std::chrono::duration<double>(now - bandLast).count() >= 1.0) {
            bandLast = now;
            bandRes = bandMon.update(vfo ? vfo->getOffset() : 0.0);
        }
        {
            // lock the source's gain controls while auto RF gain steps them;
            // "Release" in the source menu switches auto RF gain off
            SourceGainInterface* gi = findGainInterface();
            if (gi) {
                if (gi->gainReleaseReq.exchange(false)) {
                    autoGain = false;
                    gainLastSet = -1;
                    meas.addEvent("Auto RF gain off (released in the source menu)");
                    config.acquire();
                    config.conf[name]["autoGain"] = autoGain;
                    config.release(true);
                }
                gi->gainLockedExt.store(autoGain && gi->gainControllable());
                // lost samples reported by the SDR (Pluto: ADC core overflow)
                long long ov = gi->overflowCount();
                if (gi != ovIf) { ovIf = gi; ovLast = ov; }
                else if (ov >= 0 && ovLast >= 0 && ov > ovLast) {
                    meas.addEvent("SDR lost samples: " + std::to_string(ov - ovLast) + " overflow(s), " + std::to_string(ov) + " since start");
                    lossThisSecond = true;
                }
                ovLast = ov;
            }
        }
        if (vemRun) {
            // a jump of the slot grid seen by the modulation accuracy: samples lost before the analysis
            TetraVemResult vj = vemAn.get();
            if (vj.gridJumps > vemJumpsLast) {
                char eb[160];
                snprintf(eb, sizeof(eb), "I/Q stream gap: slot grid jumped by %.2f ms, burst left out of the modulation accuracy (%llu since reset)",
                         vj.lastJumpMs, (unsigned long long)vj.gridJumps);
                meas.addEvent(eb);
                lossThisSecond = true;
            }
            vemJumpsLast = vj.gridJumps;
        }
        TetraMeasSnapshot m = meas.get();
        if (!m.valid) { return; }

        // ---- AFC ----
        if (afcEnabled && vfo && decoder_mode == 0) {
            // only act on a trustworthy estimate: decoder locked, symbol sync and
            // a steady burst flow (an unstable lock can report wrong offsets)
            // and the FLL narrowed for 2 s: its averaged offset starts again at that moment
            double tTrk = ImGui::GetTime();
            if (!m.fllTracking) { afcTrackT = tTrk; }
            bool locked = (m.rxState == 2) && m.symSync && m.bursts >= 30 && m.fllTracking && tTrk - afcTrackT >= 2.0;
            double cur = vfo->getOffset();
            if (afcAnchorValid && std::fabs(cur - afcLastSet) > 1.0) {
                // user retuned: start over from the new position
                afcAnchorValid = false;
                afcStatus.clear();
            }
            if (locked && std::chrono::duration<double>(now - afcLastStep).count() >= 3.0 && afcStatus.empty()) {
                if (!afcAnchorValid) {
                    afcAnchor = cur;
                    // anchor on the frequency the cell announces (SYSINFO), so the
                    // display shows the real carrier error and not where the VFO
                    // happened to be placed
                    double vf = mainVfoFreq();
                    if (m.dlFreq > 1e6 && vf > 1e6 && std::fabs((double)m.dlFreq - vf) < 8000.0) {
                        afcAnchor = cur + ((double)m.dlFreq - vf);
                    }
                    afcLastSet = cur;
                    afcAnchorValid = true;
                    // AFC follows exactly this carrier: lock the cell as well
                    TetraMeasurements::CellLock lock = meas.getCellLock();
                    if (!lock.active && m.mcc != 0) {
                        lock.active = true;
                        lock.mcc = m.mcc; lock.mnc = m.mnc; lock.cc = m.cc; lock.dlFreq = m.dlFreq;
                        meas.setCellLock(lock);
                    }
                }
                double err = m.carrierOffsetHz;
                if (std::fabs(err) > 15.0) {
                    double step = std::clamp(0.6 * err, -2000.0, 2000.0);
                    double target = cur + step;
                    if (std::fabs(target - afcAnchor) > 6000.0) {
                        afcStatus = "AFC limit (+-6 kHz) reached - check tuning";
                    }
                    else {
                        sigpath::vfoManager.setOffset(name, target);
                        meas.addEvent("AFC step " + std::to_string((int)std::lround(step)) + " Hz");
                        afcLastSet = target;
                    }
                }
                afcLastStep = now;
            }
        }

        // ---- movement (automatic gain mode): GPS speed averaged over ~10 s ----
        if (std::chrono::duration<double>(now - gainMoveLast).count() >= 1.0) {
            gainMoveLast = now;
            GpsFix f = posFix();
            bool ok = f.valid && f.ageS < 5.0;
            gainSpeedAvg = ok ? gainSpeedAvg + (f.speedKmh - gainSpeedAvg) / 10.0 : 0.0;
            if (ok && gainSpeedAvg > 5.0) {
                gainStillS = 0;
                if (!gainMoving) {
                    gainMoving = true;
                    if (autoGain && gainMode == 2 && calAllowsFollow()) { meas.addEvent("Moving: auto RF gain follows the level"); gainHoldWarn.clear(); }
                }
            }
            else if (gainMoving && ++gainStillS >= 30) {
                gainMoving = false;
                if (autoGain && gainMode == 2 && calAllowsFollow()) {
                    // standing: keep the gain found while moving
                    fixGain("standing still");
                }
            }
        }

        // ---- automatic RF gain ----
        if (autoGain && std::chrono::duration<double>(now - gainLastStep).count() >= 4.0) {
            gainLastStep = now;
            SourceGainInterface* g = findGainInterface();
            if (!g) {
                gainStatus = "Source has no gain control interface (supported: RTL-SDR, PlutoSDR, Airspy, USRP, HackRF, BladeRF, LimeSDR, SDRplay)";
            }
            else if (g->gainControllable()) {
                gainStatus.clear();
                int step = g->gainStep();
                int n = g->gainStepCount();
                if (g != gainLastIf) { gainLastIf = g; gainLastSet = -1; }   // other source
                // gain changed by hand in the source menu: the user takes over
                if (gainLastSet >= 0 && step != gainLastSet) {
                    autoGain = false;
                    gainLastSet = -1;
                    meas.addEvent("Auto RF gain off: gain changed by hand (" + g->gainLabel(step) + ")");
                    config.acquire();
                    config.conf[name]["autoGain"] = autoGain;
                    config.release(true);
                    return;
                }
                gainLastSet = step;
                double cur = g->gainStepDb(step);
                double want = cur;
                bool follow = gainFollowNow();
                if (!follow && gainHolding) {
                    // held: no steps, only advise re-levelling
                    TetraBandMonitor::Result hb = bandRes;
                    double pk = hb.valid ? (double)hb.peakDbfs : -200.0;
                    std::string w;
                    if (pk > -3.0 || m.peakDbfs > -3.0f) { w = "ADC near clipping - press Re-level"; }
                    else if (hb.valid && !std::isnan(hb.snrDb) && !std::isnan(gainHoldSnr) && hb.snrDb < gainHoldSnr - 6.0f) {
                        w = "SNR more than 6 dB below the levelled value - re-level?";
                    }
                    if (!w.empty() && w != gainHoldWarn) { meas.addEvent("Gain held: " + w); }
                    gainHoldWarn = w;
                    return;
                }
                std::string why;
                TetraBandMonitor::Result b = bandRes;
                bool haveSnr = b.valid && !std::isnan(b.snrDb);
                double bandPk = b.valid ? (double)b.peakDbfs : -200.0;
                if (!std::isnan(agcCeilDb) && std::chrono::duration<double>(now - agcCeilT).count() > 120.0) { agcCeilDb = NAN; }
                if (bandPk > -3.0 || m.peakDbfs > -3.0f || m.levelDbfs > -12.0f) {
                    // overload, in the channel or anywhere in the SDR bandwidth: down fast
                    want = cur - std::clamp((std::max)({ bandPk + 12.0, (double)m.peakDbfs + 12.0, (double)m.levelDbfs + 30.0 }), 3.0, 10.0);
                    why = bandPk > -3.0 && m.peakDbfs <= -3.0f ? " (ADC overload by a signal in the band)" : " (overload)";
                    agcCeilDb = want;
                    agcCeilT = now;
                }
                else if (!haveSnr) {
                    // no spectrum: level window -35 ... -20 dBFS, peak below -10 dBFS
                    if (m.peakDbfs > -6.0f || m.levelDbfs > -20.0f) {
                        want = cur - std::clamp((std::max)((double)m.peakDbfs + 10.0, (double)m.levelDbfs + 27.0), 2.0, 10.0);
                    }
                    else if (m.levelDbfs < -35.0f && m.peakDbfs < -14.0f) {
                        want = cur + std::clamp((std::min)(-27.0 - (double)m.levelDbfs, -10.0 - (double)m.peakDbfs), 2.0, 10.0);
                    }
                }
                else {
                    // best signal-to-noise with as little gain as possible: go up while
                    // the SNR still improves (the SDR's own noise dominates); once the
                    // noise floor rises with the gain, more gain only costs headroom
                    if (agcLastUp && !std::isnan(agcPrevSnr) && b.snrDb - agcPrevSnr < 1.0) {
                        want = agcPrevGainDb;
                        why = " (no SNR gain above this)";
                        agcCeilDb = agcPrevGainDb;
                        agcCeilT = now;
                    }
                    else if (b.snrDb < 35.0f && bandPk < -10.0 && m.peakDbfs < -10.0f && (std::isnan(agcCeilDb) || cur + 2.5 <= agcCeilDb)) {
                        want = cur + 3.0;
                    }
                    else if (b.snrDb > 45.0f && bandPk > -20.0) {
                        want = cur - 3.0;
                        why = " (SNR ample, more headroom)";
                    }
                }
                agcLastUp = false;
                if (want != cur) {
                    int best = step;
                    double bestErr = 1e9;
                    for (int s = 0; s < n; s++) {
                        double e = std::fabs(g->gainStepDb(s) - want);
                        if (e < bestErr) { bestErr = e; best = s; }
                    }
                    if (best == step) { best = std::clamp(step + (want > cur ? 1 : -1), 0, n - 1); }
                    if (best != step) {
                        g->setGainStep(best);
                        gainLastSet = g->gainStep();
                        agcLastUp = g->gainStepDb(best) > cur;
                        agcPrevSnr = haveSnr ? (double)b.snrDb : NAN;
                        agcPrevGainDb = cur;
                        meas.addEvent(std::string(want > cur ? "RF gain up to " : "RF gain down to ") + g->gainLabel(best) + why);
                        gainQuiet = 0;
                        return;
                    }
                }
                // no step this time: levelling is done after two quiet evaluations
                if (!follow && ++gainQuiet >= 2) { fixGain("levelled"); }
            }
        }
    }

    // a level calibration (dBm) is only valid at the gain it was made with:
    // automatic mode then holds even while moving
    // centre = 440 MHz - 0.45 x sample rate: the band ends just above 440 MHz
    void applyStartView() {
        double sr = sigpath::iqFrontEnd.getSampleRate();
        if (!(sr > 0)) { return; }
        double f = std::round((440000000.0 - 0.45 * sr) / 1000.0) * 1000.0;
        gui::waterfall.setCenterFrequency(f);
        gui::waterfall.centerFreqMoved = true;
        meas.addEvent("Start view: centre " + std::to_string((long long)std::llround(f / 1000.0)) + " kHz (band up to 440 MHz)");
    }

    // recommended sample rates of the common SDRs (TETRA downlink; duplex needs more)
    struct SdrAdvice { const char* match; double minSr, maxSr; const char* note; };
    static const SdrAdvice* sdrAdvice(const std::string& src) {
        static const SdrAdvice tbl[] = {
            { "PlutoSDR", 3e6, 7e6, "3-5 MS/s (USB 2.0 up to about 7 MS/s), gain mode Manual" },
            { "RTL", 1e6, 2.4e6, "up to 2.4 MS/s, tuner AGC off" },
            { "USRP", 4e6, 16e6, "4 MS/s for the downlink; 12 MS/s or more for downlink + uplink at 9.4 MHz duplex" },
            { "Airspy", 2.5e6, 10e6, "2.5-10 MS/s, Linear or Sensitive mode" },
            { "SDRplay", 2e6, 10e6, "2-8 MS/s, IF AGC off" },
            { "HackRF", 2e6, 20e6, "2-10 MS/s (8 bit: little dynamic range)" },
            { "BladeRF", 2e6, 20e6, "2-10 MS/s, gain mode Manual" },
            { "LimeSDR", 2e6, 20e6, "2-10 MS/s" },
        };
        for (auto& a : tbl) { if (src.find(a.match) != std::string::npos) { return &a; } }
        return nullptr;
    }
    void drawSdrAdvice(float menuWidth) {
        const std::string& src = sigpath::sourceManager.getSelectedName();
        double sr = sigpath::iqFrontEnd.getSampleRate();
        tw::Text("SDR:"); tw::SameNext();
        const SdrAdvice* a = sdrAdvice(src);
        bool ok = !a || (sr >= a->minSr - 1.0 && sr <= a->maxSr + 1.0);
        tw::TextColored(ok ? tc::val() : tc::warn(), "%s %.2f MS/s", src.c_str(), sr / 1e6);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Recommended: %s", a ? a->note : "a few MS/s around the TETRA channel");
        }
        if (!ok) { tw::SameTextColored(tc::warn(), "(see tooltip)"); }
        if (tw::SameSmallButton(CONCAT("Recommended view##_tetra_startview_", name))) { applyStartView(); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Centre the SDR so that its band ends just above 440 MHz\n(centre = 440 MHz - 0.45 x sample rate).")); }
        (void)menuWidth;
    }

    bool gainFollowNow() const { return gainMode == 1 || (gainMode == 2 && gainMoving && calAllowsFollow()); }
    // dBm stays right while following only if the gain at calibration is known
    bool calAllowsFollow() const { return levelCalDb == 0.0f || !std::isnan(levelCalGainDb); }

    void restartLevelling() {
        gainHolding = false;
        gainQuiet = 0;
        gainHoldWarn.clear();
        agcCeilDb = NAN;
    }

    // keep the current gain from now on (level and hold)
    void fixGain(const char* why) {
        gainHolding = true;
        gainQuiet = 0;
        gainHoldWarn.clear();
        gainHoldSnr = (bandRes.valid && !std::isnan(bandRes.snrDb)) ? bandRes.snrDb : NAN;
        time_t t = time(nullptr);
        char b[16];
        struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &t);
#else
        localtime_r(&t, &lt);
#endif
        strftime(b, sizeof(b), "%H:%M:%S", &lt);
        gainHeldAt = b;
        SourceGainInterface* g = findGainInterface();
        std::string lbl = (g && g->gainControllable()) ? g->gainLabel(g->gainStep()) : std::string("?");
        meas.addEvent(std::string("RF gain held at ") + lbl + " (" + why + ")");
    }


    // ---------------- Menu sections in a user-defined order ----------------

    enum SectionId { S_MEAS, S_TXA, S_TREND, S_CARR, S_BURST, S_MP, S_ALARM, S_REPORT, S_GPS, S_NET, S_SUBS, S_DUP, S_CONST, S_COUNT };
    static const char* sectionKey(int id) {
        static const char* k[S_COUNT] = { "meas", "txa", "trend", "carriers", "bursts", "multipath", "alarms", "report", "gps", "network", "stations", "duplex", "constellation" };
        return (id >= 0 && id < S_COUNT) ? k[id] : "";
    }
    void defaultSectionOrder() {
        secOrder.clear();
        secOrder.push_back(S_CONST);   // constellation first (v0.21: own section)
        for (int i = 0; i < S_COUNT; i++) { if (i != S_CONST) { secOrder.push_back(i); } }
    }
    void loadSectionOrder() {
        defaultSectionOrder();
        if (!config.conf[name].contains("sectionOrder") || !config.conf[name]["sectionOrder"].is_array()) { return; }
        std::vector<int> o;
        for (auto& v : config.conf[name]["sectionOrder"]) {
            if (!v.is_string()) { continue; }
            std::string k = v.get<std::string>();
            for (int i = 0; i < S_COUNT; i++) {
                if (k == sectionKey(i) && std::find(o.begin(), o.end(), i) == o.end()) { o.push_back(i); }
            }
        }
        // new sections: the constellation goes above the measurements, others to the end
        if (std::find(o.begin(), o.end(), (int)S_CONST) == o.end()) {
            auto it = std::find(o.begin(), o.end(), (int)S_MEAS);
            o.insert(it, (int)S_CONST);
        }
        for (int i = 0; i < S_COUNT; i++) { if (std::find(o.begin(), o.end(), i) == o.end()) { o.push_back(i); } }
        secOrder = o;
    }
    void saveSectionOrder() {
        config.acquire();
        config.conf[name]["sectionOrder"] = json::array();
        for (int id : secOrder) { config.conf[name]["sectionOrder"].push_back(sectionKey(id)); }
        config.release(true);
    }
    // move 'src' to the position of 'dst' (before or after it); applied after the frame's loop
    void requestSectionMove(int src, int dst, bool after) { secMoveSrc = src; secMoveDst = dst; secMoveAfter = after; }
    void applySectionMove() {
        if (secResetReq) { secResetReq = false; defaultSectionOrder(); saveSectionOrder(); }
        if (secMoveSrc < 0) { return; }
        int src = secMoveSrc, dst = secMoveDst;
        bool after = secMoveAfter;
        secMoveSrc = -1;
        if (src == dst) { return; }
        auto it = std::find(secOrder.begin(), secOrder.end(), src);
        if (it == secOrder.end()) { return; }
        secOrder.erase(it);
        if (dst == -1) { secOrder.insert(secOrder.begin(), src); }          // top
        else if (dst == -2) { secOrder.push_back(src); }                     // bottom
        else {
            auto d = std::find(secOrder.begin(), secOrder.end(), dst);
            if (d == secOrder.end()) { secOrder.push_back(src); }
            else { secOrder.insert(after ? d + 1 : d, src); }
        }
        saveSectionOrder();
    }
    bool sectionVisible(int id) {
        if (id == S_NET || id == S_DUP) { return decoder_mode == 0; }
        if (id == S_SUBS) { return decoder_mode == 0 && stationsOn; }
        return true;
    }

    // Collapsing header with a drag grip on the right, drop target and a
    // context menu (move up / down / top / bottom / reset)
    bool sectionHeader(int id, const char* label, ImGuiTreeNodeFlags flags = 0) {
        bool open = ImGui::CollapsingHeader(label, flags | ImGuiTreeNodeFlags_AllowItemOverlap);
        ImVec2 hMin = ImGui::GetItemRectMin(), hMax = ImGui::GetItemRectMax();
        // drop target: the header; the line shows where the section lands
        if (ImGui::BeginDragDropTarget()) {
            if (const ImGuiPayload* pl = ImGui::AcceptDragDropPayload("TETRA_SECTION", ImGuiDragDropFlags_AcceptBeforeDelivery | ImGuiDragDropFlags_AcceptNoDrawDefaultRect)) {
                int src = *(const int*)pl->Data;
                bool after = ImGui::GetMousePos().y > (hMin.y + hMax.y) * 0.5f;
                if (src != id) {
                    float y = after ? hMax.y + 1.0f : hMin.y - 2.0f;
                    ImU32 c = ImGui::GetColorU32(ImGuiCol_DragDropTarget);
                    ImDrawList* fdl = ImGui::GetForegroundDrawList();
                    fdl->AddLine(ImVec2(hMin.x, y), ImVec2(hMax.x, y), c, 3.0f);
                    fdl->AddCircleFilled(ImVec2(hMin.x, y), 4.0f, c);
                    fdl->AddCircleFilled(ImVec2(hMax.x, y), 4.0f, c);
                    if (pl->IsDelivery()) { requestSectionMove(src, id, after); }
                }
            }
            ImGui::EndDragDropTarget();
        }
        if (ImGui::BeginPopupContextItem((std::string("##_tetra_secctx_") + sectionKey(id) + name).c_str())) {
            auto pos = std::find(secOrder.begin(), secOrder.end(), id) - secOrder.begin();
            // neighbours among the sections that are shown
            int prev = -1, next = -1;
            for (int i = (int)pos - 1; i >= 0; i--) { if (sectionVisible(secOrder[i])) { prev = secOrder[i]; break; } }
            for (int i = (int)pos + 1; i < (int)secOrder.size(); i++) { if (sectionVisible(secOrder[i])) { next = secOrder[i]; break; } }
            if (ImGui::MenuItem("Move up", nullptr, false, prev >= 0)) { requestSectionMove(id, prev, false); }
            if (ImGui::MenuItem(ui_text::T("Move down"), nullptr, false, next >= 0)) { requestSectionMove(id, next, true); }
            if (ImGui::MenuItem("Move to top", nullptr, false, prev >= 0)) { requestSectionMove(id, -1, false); }
            if (ImGui::MenuItem(ui_text::T("Move to bottom"), nullptr, false, next >= 0)) { requestSectionMove(id, -2, true); }
            ImGui::Separator();
            if (ImGui::MenuItem(ui_text::T("Reset order"))) { secResetReq = true; }
            ImGui::EndPopup();
        }
        // grip on the right end of the header: the drag source
        float gw = ImGui::GetFontSize() * 1.2f;
        ImVec2 back = ImGui::GetCursorScreenPos();
        ImGui::SetCursorScreenPos(ImVec2(hMax.x - gw - ImGui::GetStyle().FramePadding.x, hMin.y));
        ImGui::InvisibleButton((std::string("##_tetra_secgrip_") + sectionKey(id) + name).c_str(), ImVec2(gw, hMax.y - hMin.y));
        bool gh = ImGui::IsItemHovered() || ImGui::IsItemActive();
        if (gh) { ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll); }
        {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            ImVec2 gmin = ImGui::GetItemRectMin(), gmax = ImGui::GetItemRectMax();
            ImU32 dc = ImGui::GetColorU32(gh ? ImGuiCol_Text : ImGuiCol_TextDisabled);
            float r = (std::max)(1.2f, ImGui::GetFontSize() * 0.09f);
            float cx = (gmin.x + gmax.x) * 0.5f, cy = (gmin.y + gmax.y) * 0.5f, dx = r * 2.6f, dy = r * 2.6f;
            for (int i = -1; i <= 1; i++) {
                dl->AddCircleFilled(ImVec2(cx - dx * 0.5f, cy + i * dy), r, dc);
                dl->AddCircleFilled(ImVec2(cx + dx * 0.5f, cy + i * dy), r, dc);
            }
        }
        if (gh && !ImGui::IsItemActive()) { ImGui::SetTooltip(ui_text::T("Drag to move this section, right-click the header for more")); }
        // drag source on the grip itself (must follow the grip button directly:
        // the window icon below is a later item)
        if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceNoHoldToOpenOthers)) {
            ImGui::SetDragDropPayload("TETRA_SECTION", &id, sizeof(int));
            const char* hash = strstr(label, "##");
            ImGui::TextUnformatted(label, hash ? hash : nullptr);
            ImGui::EndDragDropSource();
        }
        // own window: icon left of the grip (blue while the window is open)
        if (bool* df = detachFlag(id)) {
            float iw = ImGui::GetFontSize() * 1.25f;
            ImVec2 keep = ImGui::GetCursorScreenPos();
            ImGui::SetCursorScreenPos(ImVec2(hMax.x - gw - iw - 2.0f * ImGui::GetStyle().FramePadding.x, hMin.y));
            if (ImGui::InvisibleButton((std::string("##_tetra_secwin_") + sectionKey(id) + name).c_str(), ImVec2(iw, hMax.y - hMin.y))) { setDetached(id, !*df); }
            bool wh = ImGui::IsItemHovered();
            ImVec2 bmin = ImGui::GetItemRectMin(), bmax = ImGui::GetItemRectMax();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            ImU32 c = *df ? ImGui::GetColorU32(ImGuiCol_CheckMark) : ImGui::GetColorU32(wh ? ImGuiCol_Text : ImGuiCol_TextDisabled);
            float sz = ImGui::GetFontSize() * 0.62f, th = (std::max)(1.0f, ImGui::GetFontSize() * 0.08f);
            float cx = (bmin.x + bmax.x) * 0.5f, cy = (bmin.y + bmax.y) * 0.5f;
            ImVec2 a(cx - sz * 0.5f, cy - sz * 0.35f), b(cx + sz * 0.3f, cy + sz * 0.5f);
            dl->AddRect(a, b, c, 0.0f, 0, th);
            ImVec2 t0(cx - sz * 0.05f, cy + sz * 0.05f), t1(cx + sz * 0.55f, cy - sz * 0.55f);
            dl->AddLine(t0, t1, c, th);
            dl->AddLine(t1, ImVec2(t1.x - sz * 0.35f, t1.y), c, th);
            dl->AddLine(t1, ImVec2(t1.x, t1.y + sz * 0.35f), c, th);
            if (wh) { ImGui::SetTooltip(*df ? "Own window is open - click to put it back into the menu" : "Show this section in its own window"); }
            ImGui::SetCursorScreenPos(keep);
        }
        ImGui::SetCursorScreenPos(back);
        return open;
    }

    void drawSection(int id, float menuWidth) {
        if (!sectionVisible(id)) { return; }
        if (inTiles(id)) {
            ImGuiTreeNodeFlags fl = (id == S_MEAS || id == S_CONST || id == S_NET || id == S_SUBS) ? ImGuiTreeNodeFlags_DefaultOpen : 0;
            if (sectionHeader(id, (sectionLabel(id) + name).c_str(), fl)) { tw::TextDisabled(ui_text::T("Shown in a tile next to the waterfall.")); }
            return;
        }
        TetraDemodulatorModule* _this = this;
        switch (id) {
        case S_MEAS:
            if (sectionHeader(id, CONCAT("Measurements##_tetra_meas_", _this->name), ImGuiTreeNodeFlags_DefaultOpen)) {
                if (_this->measDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_mfront_", _this->name))) { _this->focusMeasWin = true; }
                } else {
                    _this->drawMeasWindow(menuWidth);
                }
            }
            break;
        case S_CONST:
            if (sectionHeader(id, CONCAT("Constellation##_tetra_const_", _this->name), ImGuiTreeNodeFlags_DefaultOpen)) {
                if (_this->constDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_cfront_", _this->name))) { _this->focusConstWin = true; }
                } else {
                    _this->drawConstellationOptions("");
                    _this->drawConstellation(menuWidth);
                }
            }
            break;
        case S_TXA:
            if (sectionHeader(id, CONCAT("TX analysis (spectrum)##_tetra_txa_", _this->name))) {
                if (_this->txaDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_tfront_", _this->name))) { _this->focusTxaWin = true; }
                } else {
                    _this->drawTxAnalysis(menuWidth);
                }
            }
            break;
        case S_TREND:
            if (sectionHeader(id, CONCAT("Trends & timeslots##_tetra_trend_", _this->name))) {
                if (_this->trendDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_trfront_", _this->name))) { _this->focusTrendWin = true; }
                } else {
                    _this->drawTrends(menuWidth);
                }
            }
            break;
        case S_CARR:
            if (sectionHeader(id, CONCAT("Carriers (multi-carrier)##_tetra_carr_", _this->name))) {
                if (_this->carrDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_crfront_", _this->name))) { _this->focusCarrWin = true; }
                } else {
                    _this->drawCarriers(menuWidth);
                }
            }
            break;
        case S_BURST:
            if (sectionHeader(id, CONCAT("Burst analysis (uplink)##_tetra_burst_", _this->name))) {
                if (_this->burstDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_bfront_", _this->name))) { _this->focusBurstWin = true; }
                } else {
                    _this->drawBursts(menuWidth);
                }
            }
            break;
        case S_MP:
            if (sectionHeader(id, CONCAT("Multipath (downlink)##_tetra_mp_", _this->name))) {
                if (_this->mpDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_mpfront_", _this->name))) { _this->focusMpWin = true; }
                } else {
                    _this->drawMultipath(menuWidth);
                }
            }
            break;
        case S_ALARM:
            if (sectionHeader(id, CONCAT("Alarms##_tetra_alarm_", _this->name))) { _this->drawAlarms(menuWidth); }
            break;
        case S_REPORT:
            if (sectionHeader(id, CONCAT("Report##_tetra_report_", _this->name))) { _this->drawReport(menuWidth); }
            break;
        case S_GPS:
            if (sectionHeader(id, CONCAT("GPS & coverage map##_tetra_gps_", _this->name))) {
                if (_this->gpsDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_gfront_", _this->name))) { _this->focusGpsWin = true; }
                } else {
                    _this->drawGpsCoverage(menuWidth);
                }
            }
            break;
        case S_NET:
            //OSMO-TETRA: network & cell information (optionally in its own window)
            if (sectionHeader(id, CONCAT("Network & cell##_tetra_net_", _this->name), ImGuiTreeNodeFlags_DefaultOpen)) {
                if (_this->netDetached) {
                    tw::TextDisabled(ui_text::T("Shown in its own window."));
                    if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_nfront_", _this->name))) { _this->focusNetWin = true; }
                } else {
                    _this->drawNetworkBody(menuWidth);
                }
            }
            break;
        case S_SUBS:
            _this->drawSubscribers(menuWidth);
            break;
        case S_DUP:
            _this->drawDuplexEditor(menuWidth);
            break;
        default:
            break;
        }
    }

    // ---------------- GPS, cell lock and coverage map ----------------

    // GPS receiver: port, baud rate, connect and state (classic layout and the GPS dialog)
    // where the position of the drive test comes from: GPS mouse or the radio's GPS (PEI)
    void drawPositionSource(float menuWidth) {
        (void)menuWidth;
        ImGui::Spacing(); instHeader(ui_text::T("Position source"), ImGui::GetContentRegionAvail().x);
        int ps = posSource;
        std::string seg = std::string(ui_text::T("GPS mouse")) + '\0' + ui_text::T("TETRA radio (PEI)") + '\0' + '\0';
        if (tw::Segmented(CONCAT("_tetra_possrc_", name), &ps, seg.c_str())) {
            posSource = ps;
            pei.setGpsPoll(posSource == 1);
            config.acquire();
            config.conf[name]["posSource"] = posSource;
            config.release(true);
        }
        if (posSource != 1) { return; }
        GpsFix f = posFix();
        if (!pei.isRunning()) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("Connect the radio on the page TETRA radio (PEI)."));
        }
        else if (!f.connected) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the radio's position (+GPSPOS)"));
        }
        else if (!f.valid) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("The radio has no GPS fix yet"));
        }
        else {
            tw::TextColored(tc::good(), "%.5f, %.5f", f.lat, f.lon);
            tw::SameTextDisabled(" %d sat, %.0f km/h", f.sats, f.speedKmh);
        }
    }

    // settings page of the TETRA radio: PEI, measurement stream
    void drawRadioPage(float w) {
        tw::TextDisabled("%s", ui_text::T("Optional: a TETRA radio as a second receiver of the drive test, with or without the SDR."));
        ImGui::Spacing();
        drawPeiConnect(w);
        ImGui::Separator();
        drawRadioStreamConnect(w);
        ImGui::Separator();
        drawPingSettings(w);
        ImGui::Separator();
        drawMsgSettings(w);
        ImGui::Separator();
        tw::TextDisabled("%s", ui_text::T("Radio setup (codeplug, test page): see the manual, chapter 16."));
    }

    // SDS ping: a status message to an address (default: the radio's own ISSI, echo) every n seconds
    void drawPingSettings(float w) {
        ImGui::Spacing(); instHeader(ui_text::T("SDS ping (the radio transmits)"), ImGui::GetContentRegionAvail().x);
        bool changed = false, save = false;
        FormScope form(16.0f);
        if (toggle(ui_text::L("SDS ping on", "_tetra_ping_on_" + name).c_str(), &pingCfg.on)) { changed = true; }
        dlgNote(ui_text::T("off after every start of the program"));
        char tb[24];
        snprintf(tb, sizeof(tb), "%s", pingCfg.target.c_str());
        tw::RowLabel(ui_text::T("Target ISSI"));
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 9);
        if (ImGui::InputTextWithHint(("##_tetra_ping_tgt_" + name).c_str(), ui_text::T("own ISSI (echo)"), tb, sizeof(tb),
                                     ImGuiInputTextFlags_CharsDecimal)) {
            pingCfg.target = tb;
            changed = save = true;
        }
        tw::RowLabel(ui_text::T("Interval (s)"));
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7);
        if (ImGui::InputInt(("##_tetra_ping_int_" + name).c_str(), &pingCfg.intervalS, 5, 30)) {
            pingCfg.intervalS = std::clamp(pingCfg.intervalS, 5, 3600);
            changed = save = true;
        }
        tw::RowLabel(ui_text::T("Status value"));
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7);
        if (ImGui::InputInt(("##_tetra_ping_val_" + name).c_str(), &pingCfg.value, 1, 100)) {
            pingCfg.value = std::clamp(pingCfg.value, 32768, 65535);
            changed = save = true;
        }
        dlgNote(ui_text::T("32768 ... 65535 (free for network and user)"));
        if (changed) { pei.setPing(pingCfg); }
        if (save) {
            config.acquire();
            config.conf[name]["pingTarget"] = pingCfg.target;
            config.conf[name]["pingInterval"] = pingCfg.intervalS;
            config.conf[name]["pingValue"] = pingCfg.value;
            config.release(true);
        }
        PeiState p = pei.get();
        if (!pingCfg.on) { return; }
        if (!p.connected) { tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the radio (PEI)")); return; }
        if (!p.registered()) { tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the registration of the radio")); return; }
        drawPingResult(p);
    }

    // full: "Pings 12 | answered 11 | no echo 1 | failed 0 | last 490 ms"; short: "11/12 answered | last 490 ms"
    void drawPingResult(const PeiState& p, bool full = true) {
        uint32_t n = p.pingOk + p.pingNoEcho + p.pingFailed + p.pingSentOnly;
        if (n == 0) { tw::TextDisabled("%s", ui_text::T(p.pingActive ? "first ping under way" : "first ping in a moment")); return; }
        ImVec4 c = p.pingLast == pei::PING_OK || p.pingLast == pei::PING_SENT ? tc::good() : tc::bad();
        if (full) { tw::TextColored(c, ui_text::T("Pings %u | answered %u | no echo %u | failed %u"), n, p.pingOk, p.pingNoEcho, p.pingFailed); }
        else { tw::TextColored(c, ui_text::T("%u/%u answered"), p.pingOk + p.pingSentOnly, n); }
        if (p.pingLast >= 0) {
            if (std::isfinite(p.pingLastMs)) { tw::SameTextDisabled("  | %s %.0f ms", ui_text::T("last"), p.pingLastMs); }
            else { tw::SameTextDisabled("  | %s %s", ui_text::T("last"), ui_text::T(pei::pingText(p.pingLast))); }
        }
    }

    // ---- messenger (text SDS over the radio, sds_msg.h / pei.h) ----
    // settings on the radio page
    void drawMsgSettings(float w) {
        ImGui::Spacing(); instHeader(ui_text::T("Messenger (text SDS; the radio transmits only when you send)"), ImGui::GetContentRegionAvail().x);
        bool changed = false;
        FormScope form(16.0f);
        if (toggle(ui_text::L("Messenger on", "_tetra_msg_on_" + name).c_str(), &msgCfg.on)) { changed = true; }
        dlgNote(ui_text::T("off after every start of the program"));
        ImGui::PushTextWrapPos(0.0f);
        tw::TextDisabled("%s", ui_text::T("While on, the radio passes received SDS to the program as well (+CTSP); the old setting is restored when it is switched off."));
        ImGui::PopTextWrapPos();
        tw::RowLabel(ui_text::T("Home mode display PID"));
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7);
        if (ImGui::InputInt(("##_tetra_msg_hmd_" + name).c_str(), &msgCfg.hmdPid, 1, 10)) {
            msgCfg.hmdPid = std::clamp(msgCfg.hmdPid, 128, 254);
            changed = true;
            config.acquire();
            config.conf[name]["msgHmdPid"] = msgCfg.hmdPid;
            config.release(true);
        }
        dlgNote(ui_text::T("as in the codeplug (Display Parameters), usually 220"));
        if (toggle(ui_text::L("Save messages in the drive file", "_tetra_msg_log_" + name).c_str(), &msgLog)) {}
        ImGui::PushTextWrapPos(0.0f);
        tw::TextDisabled("%s", ui_text::T("off after every start; otherwise messages are never written to logs or exports"));
        ImGui::PopTextWrapPos();
        if (ImGui::Button(ui_text::L("Open messages", "_tetra_msg_open_" + name).c_str())) { msgOpen = true; }
        ImGui::SameLine();
        if (ImGui::Button(ui_text::L("Clear history", "_tetra_msg_clear_" + name).c_str())) { pei.clearMessages(); }
        if (changed) { pei.setMessenger(msgCfg); }
        if (msgCfg.on) {
            PeiState p = pei.get();
            if (!p.connected) { tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the radio (PEI)")); }
            else if (!p.msgReady) { tw::TextColored(tc::warn(), "%s", ui_text::T("Setting up the radio (+CTSP)")); }
            else { tw::TextColored(tc::good(), "%s", ui_text::T("Messages are received")); }
        }
    }

    // PIDs offered for sending: number and name
    // PID 2 and 9 (simple text without SDS-TL) are not taken by Motorola radios (tested 30.11.): receive only
    std::vector<int> msgSendPids() { return { 130, 137, msgCfg.hmdPid }; }
    // phone book: own names for ISSIs / GSSIs (settings file), kept when a conversation is deleted
    struct BookEntry { std::string id; bool group = false; std::string name; };
    void saveMsgBook() {
        config.acquire();
        json a = json::array();
        for (auto& b : msgBook) { a.push_back({ { "id", b.id }, { "group", b.group }, { "name", b.name } }); }
        config.conf[name]["msgBook"] = a;
        config.release(true);
    }
    int bookFind(const std::string& id, bool group) {
        for (size_t i = 0; i < msgBook.size(); i++) { if (msgBook[i].id == id && msgBook[i].group == group) { return (int)i; } }
        return -1;
    }
    // name of a conversation partner: phone book, else call sign (radioid.net) or talkgroup name, "" none
    std::string msgName(const std::string& id, bool group) {
        int i = bookFind(id, group);
        if (i >= 0) { return msgBook[i].name; }
        if (id == MSG_BROADCAST && group) { return ui_text::T("all"); }
        if (!stationsOn) { return ""; }
        uint32_t ssi = (uint32_t)strtoul(id.c_str(), nullptr, 10);
        std::string call, info;
        describeSsi(ssi, group ? TetraSubscriber::KIND_GROUP : TetraSubscriber::KIND_INDIVIDUAL, call, info);
        return group ? info : call;
    }
    std::string msgPeerLabel(const std::string& id, bool group) {
        std::string l = std::string(group ? ui_text::T("Group") : "ISSI") + " " + id;
        std::string n = msgName(id, group);
        if (!n.empty()) { l += "  " + n; }
        return l;
    }
    std::string pidLabel(int pid) {
        return "PID " + std::to_string(pid) + " - " + ui_text::T(sds::pidName(pid).c_str());
    }
    const char* msgStateText(const pei::ChatMsg& m) {
        switch (m.state) {
        case pei::M_QUEUED: return ui_text::T("waiting");
        case pei::M_SENDING: return ui_text::T("sending");
        case pei::M_SENT: return m.group || m.pid < 128 ? ui_text::T("sent") : ui_text::T("sent, no report yet");
        case pei::M_DELIVERED: return ui_text::T("received by the addressee");
        case pei::M_CONSUMED: return ui_text::T("read by the addressee");
        case pei::M_FAILED: return ui_text::T("failed");
        default: return "";
        }
    }
    // the text of a message for the chat, the drive file and the cache
    std::string msgBody(const pei::ChatMsg& m) {
        char b[96];
        if (m.ai == 13) { snprintf(b, sizeof(b), "%s %d", ui_text::T("Status"), m.value); return b; }
        if (m.ai >= 9 && m.ai <= 11) { snprintf(b, sizeof(b), ui_text::T("SDS type %d (%zu bytes)"), m.ai - 8, m.bytes); return b; }
        if (m.hasText) { return m.text; }
        snprintf(b, sizeof(b), ui_text::T("%zu bytes of data"), m.bytes);
        return b;
    }

    void drawMsgWindow() {
        if (!msgOpen) { return; }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        ImGui::SetNextWindowSize(ImVec2((std::min)(vs.x * 0.9f, 860.0f * style::uiScale), (std::min)(vs.y * 0.85f, 560.0f * style::uiScale)), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(vs.x * 0.5f, vs.y * 0.5f), ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.5f));
        if (!winBegin(ui_text::T("Messages"), std::string("###_tetra_msgwin_") + name, &msgOpen)) { return; }
        uint64_t ver = pei.msgVersion();
        if (ver != msgSeenVer) { msgList = pei.messages(); msgSeenVer = ver; }
        PeiState p = pei.get();
        // state line
        if (!msgCfg.on) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("Messenger off (settings, page TETRA radio)"));
            ImGui::SameLine();
            if (ImGui::SmallButton(ui_text::L("Switch on", "_tetra_msg_on2_" + name).c_str())) { msgCfg.on = true; pei.setMessenger(msgCfg); }
        }
        else if (!pei.isRunning() || !p.connected) { tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the radio (PEI)")); }
        else if (!p.registered()) { tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the registration of the radio")); }
        else if (!p.msgReady) { tw::TextColored(tc::warn(), "%s", ui_text::T("Setting up the radio (+CTSP)")); }
        else {
            tw::TextColored(tc::good(), "%s", ui_text::T("Messages are received"));
            if (p.msgQueued > 0) { tw::SameTextDisabled(ui_text::T("  | %d to send"), p.msgQueued); }
        }
        if (!msgLog) { tw::SameTextDisabled("  | %s", ui_text::T("not in the drive file")); }
        else { ImGui::SameLine(); tw::TextColored(tc::warn(), "  | %s", ui_text::T("saved in the drive file")); }
        ImGui::Separator();
        // conversations: newest first
        std::vector<std::pair<std::string, bool>> convs;
        std::map<std::string, int> unread;
        for (auto it = msgList.rbegin(); it != msgList.rend(); ++it) {
            std::pair<std::string, bool> k { it->peer, it->group };
            if (std::find(convs.begin(), convs.end(), k) == convs.end()) { convs.push_back(k); }
            std::string key = (it->group ? "G" : "I") + it->peer;
            if (!it->out && it->id > msgRead[key]) { unread[key]++; }
        }
        float listW = (std::min)(ImGui::GetContentRegionAvail().x * 0.32f, ImGui::GetFontSize() * 15.0f);
        ImGui::BeginChild(CONCAT("##_tetra_msgconv_", name), ImVec2(listW, 0), true);
        tw::TextDisabled("%s", ui_text::T("New conversation"));
        ImGui::SetNextItemWidth(-1);
        ImGui::InputTextWithHint(CONCAT("##_tetra_msgnew_", name), ui_text::T("ISSI or GSSI"), msgNewBuf, sizeof(msgNewBuf), ImGuiInputTextFlags_CharsDecimal);
        toggle(ui_text::L("Group (GSSI)", "_tetra_msgnewg_" + name).c_str(), &msgNewGroup);
        ImGui::SameLine();
        bool canOpen = strlen(msgNewBuf) > 0;
        if (!canOpen) { style::beginDisabled(); }
        if (ImGui::Button(ui_text::L("Open", "_tetra_msgnewo_" + name).c_str())) {
            msgPeer = pei::ssiOf(msgNewBuf);
            msgPeerGroup = msgNewGroup;
            msgNewBuf[0] = 0;
        }
        if (!canOpen) { style::endDisabled(); }
        // phone book: name for the number above (or the open conversation)
        ImGui::SetNextItemWidth(-1);
        ImGui::InputTextWithHint(CONCAT("##_tetra_msgbookname_", name), ui_text::T("Name or call sign"), msgBookName, sizeof(msgBookName));
        std::string bookId = canOpen ? pei::ssiOf(msgNewBuf) : msgPeer;
        bool bookGroup = canOpen ? msgNewGroup : msgPeerGroup;
        bool canBook = !bookId.empty() && strlen(msgBookName) > 0;
        if (!canBook) { style::beginDisabled(); }
        if (ImGui::Button(ui_text::L("Save in the phone book", "_tetra_msgbooksave_" + name).c_str())) {
            int i = bookFind(bookId, bookGroup);
            if (i >= 0) { msgBook[i].name = msgBookName; }
            else { msgBook.push_back({ bookId, bookGroup, msgBookName }); }
            std::sort(msgBook.begin(), msgBook.end(), [](const BookEntry& a, const BookEntry& b) { return a.name < b.name; });
            saveMsgBook();
            msgBookName[0] = 0;
        }
        if (!canBook) { style::endDisabled(); }
        if (!msgBook.empty() && ImGui::CollapsingHeader((std::string(ui_text::T("Phone book")) + " (" + std::to_string(msgBook.size()) + ")##_tetra_msgbook_" + name).c_str())) {
            int del = -1;
            for (size_t i = 0; i < msgBook.size(); i++) {
                auto& b = msgBook[i];
                std::string l = b.name + "  (" + (b.group ? "G " : "") + b.id + ")##_tetra_msgbk_" + std::to_string(i) + name;
                float xw = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x;
                if (ImGui::Selectable(l.c_str(), false, 0, ImVec2(ImGui::GetContentRegionAvail().x - xw, 0))) { msgPeer = b.id; msgPeerGroup = b.group; }
                ImGui::SameLine();
                if (ImGui::SmallButton(("x##_tetra_msgbkdel_" + std::to_string(i) + name).c_str())) { del = (int)i; }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Remove from the phone book")); }
            }
            if (del >= 0) { msgBook.erase(msgBook.begin() + del); saveMsgBook(); }
        }
        ImGui::Separator();
        if (!msgPeer.empty() && std::find(convs.begin(), convs.end(), std::make_pair(msgPeer, msgPeerGroup)) == convs.end()) {
            convs.insert(convs.begin(), { msgPeer, msgPeerGroup });
        }
        for (auto& c : convs) {
            std::string key = (c.second ? "G" : "I") + c.first;
            std::string lbl = msgPeerLabel(c.first, c.second);
            bool bc = c.second && c.first == MSG_BROADCAST;
            if (unread[key] > 0) { lbl += "  (" + std::to_string(unread[key]) + ")"; }
            // delete: x next to the entry or right click; not the broadcast conversation
            float xw = bc ? 0.0f : ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x;
            if (ImGui::Selectable((lbl + "##_tetra_msgc_" + key + name).c_str(), c.first == msgPeer && c.second == msgPeerGroup,
                                  0, ImVec2(ImGui::GetContentRegionAvail().x - xw, 0))) {
                msgPeer = c.first;
                msgPeerGroup = c.second;
            }
            if (bc) { continue; }
            bool ask = false;
            if (ImGui::BeginPopupContextItem(("##_tetra_msgcx_" + key + name).c_str())) {
                if (ImGui::MenuItem(ui_text::T("Delete conversation"))) { ask = true; }
                ImGui::EndPopup();
            }
            ImGui::SameLine();
            if (ImGui::SmallButton(("x##_tetra_msgdel_" + key + name).c_str())) { ask = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Delete conversation")); }
            if (ask) { msgDelAsk = c; ImGui::OpenPopup(CONCAT("##_tetra_msgdelq_", name)); }
        }
        if (ImGui::BeginPopup(CONCAT("##_tetra_msgdelq_", name))) {
            std::string who = msgPeerLabel(msgDelAsk.first, msgDelAsk.second);
            ImGui::Text(ui_text::T("Delete the conversation with %s?"), who.c_str());
            if (ImGui::Button(ui_text::L("Delete", "_tetra_msgdely_" + name).c_str())) {
                pei.deleteConversation(msgDelAsk.first, msgDelAsk.second);
                msgRead.erase((msgDelAsk.second ? "G" : "I") + msgDelAsk.first);
                if (msgPeer == msgDelAsk.first && msgPeerGroup == msgDelAsk.second) { msgPeer.clear(); }
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button(ui_text::L("Cancel", "_tetra_msgdeln_" + name).c_str())) { ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
        if (convs.empty()) { tw::TextDisabled("%s", ui_text::T("no messages yet")); }
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginGroup();
        if (msgPeer.empty()) {
            tw::TextDisabled("%s", ui_text::T("Choose a conversation or enter an ISSI / GSSI."));
            ImGui::EndGroup();
            winEnd();
            return;
        }
        std::string key = (msgPeerGroup ? "G" : "I") + msgPeer;
        float inputH = ImGui::GetFrameHeightWithSpacing() * 4.2f;
        ImGui::BeginChild(CONCAT("##_tetra_msgchat_", name), ImVec2(0, -inputH), true);
        float cw = ImGui::GetContentRegionAvail().x;
        uint32_t lastId = 0;
        for (auto& m : msgList) {
            if (m.peer != msgPeer || m.group != msgPeerGroup) { continue; }
            lastId = (std::max)(lastId, m.id);
            // header: time, sender (groups), PID with its name (every SDS type 4, also PID 130)
            char tb[32];
            time_t tt = (time_t)m.t;
            struct tm lt;
            isoLocalTm(tt, lt);
            strftime(tb, sizeof(tb), "%d.%m. %H:%M:%S", &lt);
            std::string head = tb;
            if (!m.out && m.group) { head += "  " + std::string(ui_text::T("from")) + " " + m.from; }
            if (m.ai == 12 && m.pid >= 0) { head += "  " + pidLabel(m.pid); }
            if (m.parts > 1) { head += "  (" + std::to_string(m.parts) + " " + ui_text::T("parts") + ")"; }
            if (!m.stamp.empty()) { head += "  " + std::string(ui_text::T("time stamp")) + " " + m.stamp; }   // Tab. 29.40
            float bw = cw * 0.72f;
            float x0 = m.out ? cw - bw : 0.0f;
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + x0);
            ImGui::BeginGroup();
            tw::TextDisabled("%s", head.c_str());
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + bw);
            ImVec4 col = m.out ? tc::val() : ImGui::GetStyleColorVec4(ImGuiCol_Text);
            if (!m.hasText && m.ai == 12) { col = ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled); }
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            ImGui::TextUnformatted(msgBody(m).c_str());
            ImGui::PopStyleColor();
            ImGui::PopTextWrapPos();
            if (m.out) {
                ImVec4 sc = m.state == pei::M_FAILED ? tc::bad() : (m.state == pei::M_DELIVERED || m.state == pei::M_CONSUMED) ? tc::good() : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
                std::string stt = msgStateText(m);
                if (m.parts > 1 && m.state == pei::M_SENDING) { stt += " " + std::to_string(m.partsAir) + "/" + std::to_string(m.parts); }
                if (m.state == pei::M_FAILED && !m.note.empty()) { stt += " (" + std::string(ui_text::T(m.note.c_str())) + ")"; }
                tw::TextColored(sc, "%s", stt.c_str());
            }
            ImGui::EndGroup();
            ImGui::Spacing();
        }
        if (lastId > msgRead[key]) {
            msgRead[key] = lastId;
            ImGui::SetScrollHereY(1.0f);
        }
        ImGui::EndChild();
        // compose
        std::vector<int> pids = msgSendPids();
        if (msgPid != 130 && std::find(pids.begin(), pids.end(), msgPid) == pids.end()) { msgPid = 130; }
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 16);
        if (ImGui::BeginCombo(CONCAT("##_tetra_msgpid_", name), pidLabel(msgPid).c_str())) {
            for (int pd : pids) { if (ImGui::Selectable(pidLabel(pd).c_str(), pd == msgPid)) { msgPid = pd; saveMsgConfig(); } }
            ImGui::EndCombo();
        }
        bool hmd = msgPid == msgCfg.hmdPid;
        bool tl = sds::usesTl(msgPid);
        ImGui::SameLine();
        bool noRep = !tl || msgPeerGroup || hmd;
        if (noRep) { style::beginDisabled(); }
        bool rep = msgReport && !noRep;
        if (toggle(ui_text::L("Report", "_tetra_msgrep_" + name).c_str(), &rep)) { msgReport = rep; }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("%s", ui_text::T("Request a delivery report (off after every start).\nOnly if the receiving radio and the network send reports:\nwithout a report the cell or the radio may repeat the message."));
        }
        if (noRep) { style::endDisabled(); }
        if (hmd) { ImGui::SameLine(); tw::TextDisabled("%s", ui_text::T("goes to all (broadcast, GSSI 16777215)")); }
        // the text, length and coding
        std::u32string u = sds::fromUtf8(msgBuf);
        int coding = sds::chooseCoding(u, !hmd);
        size_t maxC = hmd ? 24 : (!tl || msgPeerGroup) ? (coding == 0 ? 160 : coding == 1 ? 140 : 70) : (size_t)sds::MAX_TEXT;
        float sendW = ImGui::CalcTextSize(ui_text::T("Send")).x + ImGui::GetStyle().FramePadding.x * 2 + ImGui::GetFontSize();
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - sendW - ImGui::GetStyle().ItemSpacing.x);
        bool enter = ImGui::InputText(CONCAT("##_tetra_msgtxt_", name), msgBuf, sizeof(msgBuf), ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::SameLine();
        bool can = msgCfg.on && p.connected && p.msgReady && !u.empty() && u.size() <= maxC;
        if (!can) { style::beginDisabled(); }
        bool send = ImGui::Button(ui_text::L("Send", "_tetra_msgsend_" + name).c_str()) || (enter && can);
        if (!can) { style::endDisabled(); }
        tw::TextDisabled(ui_text::T("%zu / %zu characters, %s - the radio transmits"), u.size(), maxC, sds::codingName(coding).c_str());
        if (!msgSendErr.empty()) { ImGui::SameLine(); tw::TextColored(tc::bad(), "  %s", msgSendErr.c_str()); }
        if (send && can) {
            PeiRadio::OutRequest q;
            q.dest = hmd ? std::string(MSG_BROADCAST) : msgPeer;   // home mode display: to all
            q.group = hmd || msgPeerGroup;
            q.pid = msgPid;
            q.concat = 138;   // long texts: user data header (Motorola), PID 140 is received only
            q.report = msgReport && !hmd;
            q.text = msgBuf;
            std::string err;
            if (pei.sendMessage(q, err)) {
                msgBuf[0] = 0;
                msgSendErr.clear();
                if (hmd) { msgPeer = MSG_BROADCAST; msgPeerGroup = true; }
            }
            else { msgSendErr = ui_text::T(err.c_str()); }
        }
        ImGui::EndGroup();
        winEnd();
    }

    void saveMsgConfig() {
        config.acquire();
        config.conf[name]["msgPid"] = msgPid;
        config.release(true);
    }

    // history cache (own file next to the settings, never part of logs or exports)
    std::string msgCachePath() { return rootDir() + "/tetra_messages_cache.json"; }
    void loadMsgCache() {
        std::ifstream f(msgCachePath());
        if (!f) { return; }
        json j;
        try { f >> j; } catch (...) { return; }
        if (!j.is_array()) { return; }
        std::vector<pei::ChatMsg> v;
        for (auto& e : j) {
            pei::ChatMsg m;
            try {
                m.id = e.value("id", 0u);
                m.out = e.value("out", false);
                m.peer = e.value("peer", std::string());
                m.group = e.value("group", false);
                m.from = e.value("from", std::string());
                m.ai = e.value("ai", 12);
                m.pid = e.value("pid", -1);
                m.immediate = e.value("immediate", false);
                m.text = e.value("text", std::string());
                m.hasText = e.value("hasText", false);
                m.coding = e.value("coding", -1);
                m.value = e.value("value", -1);
                m.bytes = e.value("bytes", (size_t)0);
                m.state = pei::msgStateFromKey(e.value("state", std::string("received")));
                m.parts = e.value("parts", 1);
                m.t = e.value("t", (int64_t)0);
                m.stamp = e.value("stamp", std::string());
                m.note = e.value("note", std::string());
            }
            catch (...) { continue; }
            if (!m.peer.empty()) { v.push_back(m); }
        }
        pei.loadMessages(v);
        msgCacheVer = pei.msgVersion();
        for (auto& m : v) {   // loaded messages count as read
            std::string key = (m.group ? "G" : "I") + m.peer;
            msgRead[key] = (std::max)(msgRead[key], m.id);
        }
    }
    void saveMsgCache() {
        std::vector<pei::ChatMsg> v = pei.messages();
        json j = json::array();
        for (auto& m : v) {
            j.push_back({ { "id", m.id }, { "out", m.out }, { "peer", m.peer }, { "group", m.group }, { "from", m.from }, { "ai", m.ai },
                          { "pid", m.pid }, { "immediate", m.immediate }, { "text", m.text }, { "hasText", m.hasText }, { "coding", m.coding },
                          { "value", m.value }, { "bytes", m.bytes }, { "state", pei::msgStateKey(m.state) }, { "parts", m.parts },
                          { "t", m.t }, { "stamp", m.stamp }, { "note", m.note } });
        }
        std::string tmp = msgCachePath() + ".tmp";
        {
            std::ofstream f(tmp);
            if (!f) { return; }
            f << j.dump();
        }
        std::remove(msgCachePath().c_str());
        std::rename(tmp.c_str(), msgCachePath().c_str());
    }
    // once per frame: cache, and the drive file entries when the user chose that
    void msgTick() {
        uint64_t ver = pei.msgVersion();
        if (ver == msgCacheVer) { return; }
        auto now = std::chrono::steady_clock::now();
        if (now - msgCacheAt < std::chrono::seconds(2)) { return; }
        msgCacheAt = now;
        msgCacheVer = ver;
        saveMsgCache();
        std::vector<pei::ChatMsg> v = pei.messages();
        for (auto& m : v) {
            int prev = msgLogged.count(m.id) ? msgLogged[m.id] : -1;
            if (prev == m.state) { continue; }
            msgLogged[m.id] = m.state;
            if (!msgLog) { continue; }   // only with the explicit choice of the user
            if (m.out && m.state != pei::M_SENT && m.state != pei::M_DELIVERED && m.state != pei::M_CONSUMED && m.state != pei::M_FAILED) { continue; }
            std::string e = std::string(m.out ? "Message to " : "Message from ") + (m.group ? "group " : "") + m.peer;
            if (!m.out && m.group) { e += " (from " + m.from + ")"; }
            if (m.ai == 12 && m.pid >= 0) { e += " [PID " + std::to_string(m.pid) + "]"; }
            if (m.out) { e += std::string(" - ") + pei::msgStateKey(m.state); }
            std::string body = msgBody(m);
            for (char& c : body) { if (c == ';' || c == '\n' || c == '\r') { c = ' '; } }
            meas.addEvent(e + ": " + body);
        }
    }

    // port selection: only the ports that fit (kind 0 GPS: not a radio, 1/2 PEI / stream:
    // a known radio), without the ports the other two functions have connected; "Show all
    // serial ports" in the list for special cases (PEI over an RS-232 cable)
    void portCombo(const char* id, std::string& sel, const char* cfgKey, int kind, float width) {
        const std::string* used[3] = { &gpsPort, &peiPort, &rstreamPort };
        bool inUse[3] = { gps.isRunning(), pei.isRunning(), rstream.isRunning() };   // only a connected port is taken
        const sports::Port* cur = sports::find(ports, sel);
        std::string preview = sel.empty() ? std::string(ui_text::T(kind == 0 ? "(select GPS port)" : "(select radio port)"))
                            : cur ? sports::label(*cur, ui_text::T("TETRA radio")) : sel + "  (" + ui_text::T("not present") + ")";
        ImGui::SetNextItemWidth(width);
        if (ImGui::BeginCombo((std::string("##") + id + name).c_str(), preview.c_str())) {
            // no known radio found (e.g. a driver that does not report the USB id):
            // all ports are offered rather than none
            bool anyRadio = false;
            for (auto& p : ports) { if (p.radio) { anyRadio = true; } }
            bool all = portsAll || (kind != 0 && !anyRadio);
            int n = 0;
            for (auto& p : ports) {
                bool fits = kind == 0 ? !p.radio : p.radio;
                if (!fits && !all) { continue; }
                bool other = false;
                for (int k = 0; k < 3; k++) { if (k != kind && inUse[k] && sports::same(*used[k], p.path)) { other = true; } }
                if (other) { continue; }
                n++;
                if (ImGui::Selectable((sports::label(p, ui_text::T("TETRA radio")) + "##" + p.path).c_str(), sports::same(p.path, sel))) {
                    sel = p.path;
                    config.acquire();
                    config.conf[name][cfgKey] = sel;
                    config.release(true);
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", p.path.c_str()); }
            }
            if (n == 0) { tw::TextDisabled("%s", ui_text::T(kind == 0 ? "no serial ports found" : "no TETRA radio found (USB mode PEI in the radio?)")); }
            ImGui::Separator();
            toggle(ui_text::L("Show all serial ports", std::string("_portsall_") + id + name).c_str(), &portsAll);
            ImGui::EndCombo();
        }
        if (tw::SameButton(ui_text::L("Rescan", std::string("_scan_") + id + name).c_str())) { ports = listPorts(); }
    }
    // test hook: SDRPP_PORTS_ROOT points to a directory tree in place of /sys and /dev
    static std::vector<sports::Port> listPorts() {
        const char* r = getenv("SDRPP_PORTS_ROOT");
        return sports::list(r ? std::string(r) : std::string());
    }
    // the selected port is a known radio on USB: there the baud rate has no effect
    bool portIsUsbRadio(const std::string& sel) {
        const sports::Port* p = sports::find(ports, sel);
        return p && p->radio;
    }

    void drawGpsConnect(float menuWidth) {
        ImVec4 good = tc::good();
        ImVec4 warn = tc::warn();
        ImVec4 bad = tc::bad();
        bool running = gps.isRunning();

        // Port selection
        if (running) { style::beginDisabled(); }
        portCombo("_tetra_gps_port_", gpsPort, "gpsPort", 0, menuWidth - ImGui::GetFontSize() * 6);
        static const int bauds[] = { 4800, 9600, 19200, 38400, 57600, 115200 };
        static const char* baudTxt = "4800\0" "9600\0" "19200\0" "38400\0" "57600\0" "115200\0";   // separate literals: "\019" would be an octal escape
        int bi = 1;
        for (int i = 0; i < 6; i++) { if (bauds[i] == gpsBaud) { bi = i; } }
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6);
        if (ImGui::Combo(CONCAT("Baud##_tetra_gps_baud_", name), &bi, baudTxt)) {
            gpsBaud = bauds[bi];
            config.acquire();
            config.conf[name]["gpsBaud"] = gpsBaud;
            config.release(true);
        }
        if (running) { style::endDisabled(); }
        tw::SameLineFor(tw::buttonWidth(ui_text::T("Disconnect")));
        if (!running) {
            bool can = !gpsPort.empty() && !(pei.isRunning() && sports::same(gpsPort, peiPort)) && !(rstream.isRunning() && sports::same(gpsPort, rstreamPort));
            if (!can) { style::beginDisabled(); }
            if (ImGui::Button(ui_text::L("Connect", "_tetra_gps_on_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                gps.start(gpsPort, gpsBaud);
                config.acquire();
                config.conf[name]["gpsEnabled"] = true;
                config.release(true);
            }
            if (!can) { style::endDisabled(); }
        }
        else {
            if (ImGui::Button(ui_text::L("Disconnect", "_tetra_gps_off_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                gps.stop();
                config.acquire();
                config.conf[name]["gpsEnabled"] = false;
                config.release(true);
            }
        }

        GpsFix f = gps.get();
        std::string err = gps.getError();
        if (!err.empty() && !running) {
            tw::TextColored(bad, "%s", err.c_str());
        }
        else if (running && !f.connected) {
            tw::TextColored(warn, "%s", ui_text::T("Waiting for NMEA data (check port/baud rate)"));
        }
        else if (running && !f.valid) {
            tw::TextColored(warn, ui_text::T("No GPS fix yet (%d satellites)"), f.sats);
        }
        else if (running) {
            tw::TextColored(good, "%.5f, %.5f", f.lat, f.lon);
            tw::SameTextDisabled(" %d sat, HDOP %.1f, %.0f km/h", f.sats, f.hdop, f.speedKmh);
        }
    }

    // AT console (own window, opened on the page TETRA radio): free AT commands to the radio, sent unchanged; the answers are listed
    void drawAtConsoleWindow() {
        if (!atConsoleOpen) { return; }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        ImGui::SetNextWindowSize(ImVec2((std::min)(vs.x * 0.9f, 760.0f * style::uiScale), (std::min)(vs.y * 0.8f, 480.0f * style::uiScale)), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(vs.x * 0.5f, vs.y * 0.5f), ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.5f));
        if (!winBegin(ui_text::T("AT commands"), std::string("###_tetra_atconwin_") + name, &atConsoleOpen)) { return; }
        tw::TextDisabled("%s", ui_text::T("Sent unchanged over the PEI, one at a time. Some commands make the radio\n"
                                          "transmit (ATD, AT+CMGS) or change its settings (AT+CTSP, AT+CTGS)."));
        PeiState p = pei.get();
        bool can = pei.isRunning() && p.connected;
        if (!can) { style::beginDisabled(); }
        static const char* presets[] = { "AT+GCLI?", "AT+CSQ?", "AT+CSQ", "AT+CBC?", "AT+GMI", "AT+GMM", "AT+GMR", "AT+CNUMF?",
                                         "AT+CREG?", "AT+CTBCT?", "AT+CTOM?", "AT+CTGS?", "AT+CTSP?", "AT+GCAP", "AT+CCLK?", "AT+GPSPOS?" };
        bool send = false;
        float sp = ImGui::GetStyle().ItemSpacing.x;
        float bw = tw::buttonWidth(ui_text::T("Send"));
        ImGui::SetNextItemWidth((std::max)(ImGui::GetFontSize() * 8.0f, ImGui::GetContentRegionAvail().x - bw - ImGui::GetFontSize() * 7.0f - 2.0f * sp));
        if (ImGui::InputTextWithHint(("##_tetra_atcon_in_" + name).c_str(), "AT+GCLI?", atConsoleBuf, sizeof(atConsoleBuf),
                                     ImGuiInputTextFlags_EnterReturnsTrue)) {
            send = true;
            ImGui::SetKeyboardFocusHere(-1);
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7.0f);
        if (ImGui::BeginCombo(("##_tetra_atcon_pre_" + name).c_str(), ui_text::T("Presets"))) {
            for (auto pr : presets) {
                if (ImGui::Selectable(pr)) { snprintf(atConsoleBuf, sizeof(atConsoleBuf), "%s", pr); }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button(ui_text::L("Send", "_tetra_atcon_send_" + name).c_str())) { send = true; }
        if (send && atConsoleBuf[0]) {
            if (pei.sendConsole(atConsoleBuf)) { atConsoleBuf[0] = 0; atConsoleFollow = true; }
        }
        if (!can) { style::endDisabled(); }
        if (!pei.isRunning()) { tw::TextDisabled("%s", ui_text::T("Connect the radio first.")); }
        uint64_t ver = 0;
        std::vector<std::string> lines = pei.consoleLines(ver);
        if (ver != atConsoleVer) { atConsoleVer = ver; atConsoleFollow = true; }
        ImGui::BeginChild(CONCAT("##_tetra_atcon_log_", name), ImVec2(0, -ImGui::GetFrameHeightWithSpacing()), true,
                          ImGuiWindowFlags_HorizontalScrollbar);
        for (auto& l : lines) {
            // "hh:mm:ss.mmm >> ..." sent, "<< " received, "-- " note
            std::string tag = l.size() > 15 ? l.substr(13, 3) : std::string();
            ImVec4 col = l.find("ERROR") != std::string::npos ? tc::bad() : tag == ">> " ? tc::val()
                       : tag == "-- " ? ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled) : ImGui::GetStyleColorVec4(ImGuiCol_Text);
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            ImGui::TextUnformatted(l.c_str());
            ImGui::PopStyleColor();
        }
        if (atConsoleFollow) { ImGui::SetScrollHereY(1.0f); atConsoleFollow = false; }
        ImGui::EndChild();
        int waiting = pei.consoleWaiting();
        if (waiting > 0) { tw::TextDisabled("%s %d", ui_text::T("waiting:"), waiting); ImGui::SameLine(); }
        if (ImGui::SmallButton(ui_text::L("Copy", "_tetra_atcon_copy_" + name).c_str())) {
            std::string all;
            for (auto& l : lines) { all += l + "\n"; }
            ImGui::SetClipboardText(all.c_str());
        }
        ImGui::SameLine();
        if (ImGui::SmallButton(ui_text::L("Clear", "_tetra_atcon_clear_" + name).c_str())) { pei.clearConsole(); }
        dlgNote(ui_text::T("not saved"));
        winEnd();
    }

    // TETRA radio on its PEI (EN 300 392-5): port, baud rate, connect and state
    void drawPeiConnect(float menuWidth) {
        bool running = pei.isRunning();
        ImGui::Spacing(); instHeader(ui_text::T("TETRA radio (PEI)"), ImGui::GetContentRegionAvail().x);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Optional: registration state and location area of a TETRA radio\n"
                                               "(PEI, standard AT commands) are logged with the drive test.\n"
                                               "The radio sends nothing over the air because of this."));
        }
        if (running) { style::beginDisabled(); }
        portCombo("_tetra_pei_port_", peiPort, "peiPort", 1, menuWidth - ImGui::GetFontSize() * 6);
        static const int bauds[] = { 9600, 19200, 38400, 57600, 115200 };
        static const char* baudTxt = "9600\0" "19200\0" "38400\0" "57600\0" "115200\0";
        int bi = 0;
        for (int i = 0; i < 5; i++) { if (bauds[i] == peiBaud) { bi = i; } }
        bool usbRadio = portIsUsbRadio(peiPort);   // USB: the baud rate has no effect, not offered
        if (!usbRadio) {
            ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6);
            if (ImGui::Combo(CONCAT("Baud##_tetra_pei_baud_", name), &bi, baudTxt)) {
                peiBaud = bauds[bi];
                config.acquire();
                config.conf[name]["peiBaud"] = peiBaud;
                config.release(true);
            }
        }
        if (running) { style::endDisabled(); }
        if (!usbRadio) { tw::SameLineFor(tw::buttonWidth(ui_text::T("Disconnect"))); }
        if (!running) {
            bool can = !peiPort.empty() && !(gps.isRunning() && sports::same(peiPort, gpsPort)) && !(rstream.isRunning() && sports::same(peiPort, rstreamPort));
            if (!can) { style::beginDisabled(); }
            if (ImGui::Button(ui_text::L("Connect", "_tetra_pei_on_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                pei.start(peiPort, peiBaud);
                config.acquire();
                config.conf[name]["peiEnabled"] = true;
                config.release(true);
            }
            if (!can) { style::endDisabled(); }
        }
        else {
            if (ImGui::Button(ui_text::L("Disconnect", "_tetra_pei_off_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                pei.stop();
                config.acquire();
                config.conf[name]["peiEnabled"] = false;
                config.release(true);
            }
        }

        PeiState r = pei.get();
        std::string err = pei.getError();
        if (!err.empty() && !running) {
            tw::TextColored(tc::bad(), "%s", err.c_str());
        }
        else if (running && !r.connected) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the radio (port, USB mode PEI in the radio?)"));
        }
        else if (running && !r.tetra) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("The device answers, but not as a TETRA radio (other port?)"));
        }
        else if (running) {
            tw::TextColored(r.registered() ? tc::good() : tc::warn(), "%s", ui_text::T(pei::regText(r.regStat)));
            if (r.la >= 0) { tw::SameTextDisabled("  LA %d", r.la); }
            if (r.mcc >= 0) { tw::SameTextDisabled("  MCC %d MNC %d", r.mcc, r.mnc); }
            if (r.aiMode >= 0) { tw::SameTextDisabled("  %s", pei::aiModeText(r.aiMode)); }
            if (!r.itsi.empty()) { tw::TextDisabled("ITSI %s", r.itsi.c_str()); }
        }
        // AT console: only with a connected radio (no extra row otherwise)
        if (running && r.connected) {
            const char* al = ui_text::T("AT commands...");
            tw::SameLineFor(tw::buttonWidth(al));
            if (ImGui::Button(ui_text::L("AT commands...", "_tetra_atcon_open_" + name).c_str())) { atConsoleOpen = true; }
        }
    }

    // measurement stream of the TETRA radio (second USB port): port, connect, level and identity
    void drawRadioStreamConnect(float menuWidth) {
        bool running = rstream.isRunning();
        ImGui::Spacing(); instHeader(ui_text::T("Radio measurement stream"), ImGui::GetContentRegionAvail().x);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Optional: received level and C1 as measured by the TETRA radio itself,\n"
                                               "from its measurement stream (test mode, second USB port).\n"
                                               "The radio sends nothing over the air because of this."));
        }
        if (running) { style::beginDisabled(); }
        portCombo("_tetra_rstream_port_", rstreamPort, "rstreamPort", 2, menuWidth - ImGui::GetFontSize() * 6);
        if (running) { style::endDisabled(); }
        if (!running) {
            bool can = !rstreamPort.empty() && !(gps.isRunning() && sports::same(rstreamPort, gpsPort)) && !(pei.isRunning() && sports::same(rstreamPort, peiPort));
            if (!can) { style::beginDisabled(); }
            if (ImGui::Button(ui_text::L("Connect", "_tetra_rstream_on_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                rstream.start(rstreamPort);
                config.acquire();
                config.conf[name]["rstreamEnabled"] = true;
                config.release(true);
            }
            if (!can) { style::endDisabled(); }
        }
        else {
            if (ImGui::Button(ui_text::L("Disconnect", "_tetra_rstream_off_" + name).c_str(), ImVec2(-FLT_MIN, 0))) {
                rstream.stop();
                config.acquire();
                config.conf[name]["rstreamEnabled"] = false;
                config.release(true);
            }
        }

        RadioStreamState r = rstream.get();
        std::string err = rstream.getError();
        if (!err.empty() && !running) {
            tw::TextColored(tc::bad(), "%s", err.c_str());
        }
        else if (running && !r.streaming) {
            tw::TextColored(tc::warn(), "%s", ui_text::T("Waiting for the stream (test page of the radio: Data Svc > Airtracer = USB #2?)"));
        }
        else if (running) {
            if (r.haveLevel) {
                tw::TextColored(tc::good(), "%d dBm", r.rssiDbm);
                tw::SameTextDisabled("  C1 %d dB", r.c1);
            }
            else { tw::TextColored(tc::warn(), "%s", ui_text::T("Stream running, no level yet")); }
            if (r.carrierMHz() > 0) { tw::SameTextDisabled("  %.4f MHz (%d)", r.carrierMHz(), r.carrier); }
            tw::TextDisabled(ui_text::T("%u frames, %u check errors, %u lost"), r.frames, r.crcErrors, r.seqGaps);
        }
        if (running && r.hasIdentity()) { tw::TextDisabled("%s", r.identityText().c_str()); }
    }

    void drawGpsCoverage(float menuWidth) {
        ImVec4 good = tc::good();
        ImVec4 bad = tc::bad();
        drawGpsConnect(menuWidth);
        drawPositionSource(menuWidth);
        ImGui::Separator();
        drawPeiConnect(menuWidth);
        ImGui::Separator();
        drawRadioStreamConnect(menuWidth);

        // Cell lock
        ImGui::Separator();
        TetraMeasurements::CellLock lock = meas.getCellLock();
        bool decLocked = osmotetradecoder.getRxState() == 2 && osmotetradecoder.getMcc() != 0;
        if (!lock.active) {
            if (!decLocked) { style::beginDisabled(); }
            if (ImGui::Button(CONCAT("Lock current cell##_tetra_lock_", name), ImVec2(menuWidth, 0))) {
                lock.active = true;
                lock.mcc = osmotetradecoder.getMcc();
                lock.mnc = osmotetradecoder.getMnc();
                lock.cc = osmotetradecoder.getCc();
                lock.dlFreq = osmotetradecoder.getDlFreq();
                meas.setCellLock(lock);
            }
            if (!decLocked) { style::endDisabled(); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Coverage samples are marked 'no service' whenever the decoder\nis not locked to exactly this cell (MCC/MNC/CC/DL frequency)."));
            }
        }
        else {
            TetraMeasSnapshot m = meas.get();
            tw::Text(ui_text::T("Cell lock:"));
            tw::SameTextColored(m.cellMatch == 1 ? good : bad, "%03d/%03d CC %d %.4f MHz", lock.mcc, lock.mnc, lock.cc, lock.dlFreq / 1e6);
            if (!instUi && ImGui::Button(CONCAT("Unlock cell##_tetra_unlock_", name), ImVec2(menuWidth, 0))) {
                lock.active = false;
                meas.setCellLock(lock);
            }
        }

        // Map export
        ImGui::Separator();
        ImGui::SetNextItemWidth(menuWidth / 2.0f);
        if (ImGui::Combo(CONCAT("Map value##_tetra_map_metric_", name), &mapMetric, "Level\0MER\0BER\0Quality (CRC)\0Radio level\0Serving cell\0")) {
            config.acquire();
            config.conf[name]["mapMetric"] = mapMetric;
            config.release(true);
        }
        std::string logPath = meas.getLogPath();
        bool canExport = !logPath.empty() && !mapExport.busy();
        if (!canExport) { style::beginDisabled(); }
        // instrument view: softkey "Export map"
        if (!instUi && ImGui::Button(CONCAT("Export map (KMZ + OSM)##_tetra_map_exp_", name), ImVec2(menuWidth, 0))) {
            startMapExport(logPath);
        }
        if (!canExport) { style::endDisabled(); }
        if (!instUi && ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Creates a .kmz and a .kml (Google Earth) and a _map.html (OpenStreetMap)\nnext to the current/last CSV log. Start a CSV log with GPS connected first."));
        }
        if (logPath.empty()) {
            tw::TextDisabled(ui_text::T("Start a CSV log (Measurements) to record a drive."));
        }
        std::string st = mapExport.status();
        if (!st.empty()) { ImGui::TextWrapped("%s", st.c_str()); }

        ImGui::Separator();
        if (ImGui::TreeNode(CONCAT("Propagation diagram##_tetra_prop_", name))) {
            if (propView.draw(name, ImGui::GetContentRegionAvail().x, levelCalEff != 0.0f)) {
                config.acquire();
                json& pp = config.conf[name]["prop"];
                pp["bsValid"] = propView.bsValid;
                pp["bsLat"] = propView.bsLat;
                pp["bsLon"] = propView.bsLon;
                pp["metric"] = propView.metric;
                config.release(true);
            }
            ImGui::TreePop();
        }
    }

    // ---------------- Constellation & floating windows ----------------

    void drawConstellationOptions(const char* suffix) {
        if (toggle(CONCAT(std::string("8 points (pi/4)##_tetra_c8") + suffix + "_", name), &constellation8)) {
            config.acquire();
            config.conf[name]["constellation8"] = constellation8;
            config.release(true);
        }
        tw::SameLineFor(tw::checkboxWidth("Remove I/Q offset"));
        drawOffsetCompCheckbox(suffix);
    }

    // own window per section (icon in the section header)
    bool* detachFlag(int id) {
        switch (id) {
        case S_CONST: return &constDetached;
        case S_MEAS: return &measDetached;
        case S_GPS: return &gpsDetached;
        case S_TXA: return &txaDetached;
        case S_TREND: return &trendDetached;
        case S_CARR: return &carrDetached;
        case S_BURST: return &burstDetached;
        case S_MP: return &mpDetached;
        case S_NET: return &netDetached;
        case S_SUBS: return &subsDetached;
        default: return nullptr;
        }
    }
    void setDetached(int id, bool on) {
        bool* f = detachFlag(id);
        if (!f) { return; }
        if (on && inTiles(id)) { removeFromTiles(id); }
        *f = on;
        if (id == S_MP) { saveMpConfig(); }
        else {
            static const struct { int id; const char* key; } keys[] = { { S_CONST, "constDetached" }, { S_TXA, "txaDetached" }, { S_TREND, "trendDetached" },
                                                                       { S_CARR, "carrDetached" }, { S_BURST, "burstDetached" }, { S_NET, "netDetached" }, { S_SUBS, "subsDetached" },
                                                                       { S_MEAS, "measDetached" }, { S_GPS, "gpsDetached" } };
            for (auto& k : keys) {
                if (k.id != id) { continue; }
                config.acquire();
                config.conf[name][k.key] = on;
                config.release(true);
            }
        }
        if (!on) { return; }
        switch (id) {
        case S_CONST: focusConstWin = true; break;
        case S_TXA: focusTxaWin = true; break;
        case S_TREND: focusTrendWin = true; break;
        case S_CARR: focusCarrWin = true; break;
        case S_BURST: focusBurstWin = true; break;
        case S_MP: focusMpWin = true; break;
        case S_NET: focusNetWin = true; break;
        case S_SUBS: focusSubsWin = true; break;
        case S_MEAS: focusMeasWin = true; break;
        case S_GPS: focusGpsWin = true; break;
        default: break;
        }
    }

    void drawMeasWindow(float w) {
        drawMeasurements(this, w);
        drawVem(w);
    }

    // layout presets: which sections get their own window and where (fractions
    // of the main window's work area); the menu and waterfall stay on the left
    // layout presets: start assignments of the tile column (right of the
    // waterfall) and the strip below it; 0 = classic (everything in the menu)
    void applyLayout(int preset) {
        static const int all[] = { S_CONST, S_MEAS, S_TXA, S_TREND, S_CARR, S_BURST, S_MP, S_NET, S_SUBS, S_GPS };
        for (int id : all) { if (bool* f = detachFlag(id)) { if (*f) { setDetached(id, false); } } }
        tiles.clear();
        tileBottom = false;
        if (preset == 1) {   // measuring station
            tiles = { { S_CONST, 0.42f }, { S_MEAS, 0.38f }, { S_TREND, 0.20f } };
            tileBottom = stationsOn;
        }
        else if (preset == 2) {   // drive test
            tiles = { { S_GPS, 0.45f }, { S_MEAS, 0.35f }, { S_TREND, 0.20f } };
        }
        else if (preset == 3) {   // touch: big values first
            tiles = { { S_VALUES, 1.0f }, { S_CONST, 1.0f }, { S_MEAS, 1.0f }, { S_GPS, 1.0f }, { S_NET, 1.0f } };
        }
        tilePreset = preset;
        saveTiles();
        static const char* names[] = { "classic (all in the menu)", "measuring station", "drive test", "touch" };
        meas.addEvent(std::string("Layout: ") + names[std::clamp(preset, 0, 3)]);
    }

    // ---------------- "Listen to": voice selection ----------------

    void saveListen() {
        config.acquire();
        json& l = config.conf[name]["listen"];
        l = json::object();
        l["mode"] = listenMode;
        l["ts"] = listenTs;
        l["others"] = listenOthers;
        l["muteEncrypted"] = listenMuteEnc;
        json arr = json::array();
        for (auto& e : listenList) { json j; j["ssi"] = e.ssi; j["group"] = e.group; arr.push_back(j); }
        l["list"] = arr;
        config.release(true);
    }

    void listenAddTop(uint32_t ssi, bool group) {
        listenList.erase(std::remove_if(listenList.begin(), listenList.end(), [&](const ListenEntry& e) { return e.ssi == ssi && e.group == group; }), listenList.end());
        listenList.insert(listenList.begin(), { ssi, group });
        listenMode = 2;
        saveListen();
    }
    void listenAddEnd(uint32_t ssi, bool group) {
        for (auto& e : listenList) { if (e.ssi == ssi && e.group == group) { return; } }
        listenList.push_back({ ssi, group });
        saveListen();
    }
    bool listenHas(uint32_t ssi, bool group) {
        for (auto& e : listenList) { if (e.ssi == ssi && e.group == group) { return true; } }
        return false;
    }
    void listenRemove(uint32_t ssi, bool group) {
        listenList.erase(std::remove_if(listenList.begin(), listenList.end(), [&](const ListenEntry& e) { return e.ssi == ssi && e.group == group; }), listenList.end());
        saveListen();
    }

    // context menu for an ISSI / GSSI cell in the tables (right-click)
    void listenContext(uint32_t ssi, bool group) {
        std::string id = std::string("##_listen_ctx_") + (group ? "g" : "s") + std::to_string(ssi) + name;
        if (ImGui::BeginPopupContextItem(id.c_str())) {
            tw::TextDisabled("%s %u", group ? ui_text::T("Group") : ui_text::T("Station"), ssi);
            if (ImGui::MenuItem(ui_text::T("Listen to this one (top of the priority list)"))) { listenAddTop(ssi, group); }
            if (!listenHas(ssi, group)) { if (ImGui::MenuItem(ui_text::T("Add to the end of the priority list"))) { listenAddEnd(ssi, group); } }
            else if (ImGui::MenuItem(ui_text::T("Remove from the priority list"))) { listenRemove(ssi, group); }
            ImGui::EndPopup();
        }
    }

    // every frame: which timeslots may be played
    void listenLoop() {
        int mask = 0;
        int encMuted = 0;   // speech muted now: 1 encrypted call, 2 encryption unknown
        auto slotTraffic = [&](int ts) { return osmotetradecoder.getTimeslotContent(ts - 1) == 4; };
        // fail-safe: a timeslot is only played when its call is known to be clear
        // "Play anyway" for a call whose encryption is unknown (setup not received):
        // only for that timeslot, only while the state stays unknown, and only until
        // its traffic stops for longer than the hang time - the next call setup
        // decides automatically again
        double tNow = playNow();
        int unknownMask = 0;
        for (int ts = 1; ts <= 4; ts++) {
            if (!listenUnkPlay[ts - 1]) { continue; }
            if (subscribers.listenEncState(ts) != TetraSubscriberTable::LISTEN_UNKNOWN) { listenUnkPlay[ts - 1] = false; continue; }
            if (slotTraffic(ts)) { listenUnkLast[ts - 1] = tNow; }
            else if (tNow - listenUnkLast[ts - 1] > LISTEN_UNK_HANG_S) { listenUnkPlay[ts - 1] = false; }
        }
        auto allowed = [&](int ts) {
            if (!listenMuteEnc) { return true; }
            int st = subscribers.listenEncState(ts);
            if (st == TetraSubscriberTable::LISTEN_CLEAR) { return true; }
            if (st == TetraSubscriberTable::LISTEN_UNKNOWN && listenUnkPlay[ts - 1]) { return true; }
            if (slotTraffic(ts)) {
                encMuted = (st == TetraSubscriberTable::LISTEN_ENCRYPTED || encMuted == 1) ? 1 : 2;
                if (st == TetraSubscriberTable::LISTEN_UNKNOWN) { unknownMask |= 1 << (ts - 1); }
            }
            return false;
        };
        // audio recording with a group filter: those groups go through the codec first
        // (it decodes one call at a time - otherwise a call of another group could
        // hide the wanted one from the recording)
        int recTs = 0;
        if (voiceRec.active()) {
            for (uint32_t g : voiceRecFilter) {
                int ts = subscribers.slotOf(g, false);
                if (ts >= 1 && ts <= 4 && slotTraffic(ts) && allowed(ts)) { recTs = ts; break; }
            }
        }
        if (recTs) { mask = 1 << (recTs - 1); }
        else if (listenMode == 1) {
            if (allowed(listenTs)) { mask = 1 << (listenTs - 1); }
        }
        else if (listenMode == 2) {
            for (auto& e : listenList) {
                int ts = subscribers.slotOf(e.ssi, !e.group);
                if (ts >= 1 && ts <= 4 && slotTraffic(ts) && allowed(ts)) { mask = 1 << (ts - 1); break; }
            }
            if (!mask && listenOthers) {
                for (int ts = 1; ts <= 4; ts++) { if (allowed(ts)) { mask |= 1 << (ts - 1); } }
            }
        }
        else {
            for (int ts = 1; ts <= 4; ts++) { if (allowed(ts)) { mask |= 1 << (ts - 1); } }
        }
        osmotetradecoder.setListenMask(mask);
        listenUnknownMask = unknownMask;
        // What is played: driven by the speech bursts that really went through the
        // codec (not by the timeslot content of the current frame, which is
        // signalling now and then). A "Durchgang" (one PTT) starts with the first
        // speech burst of a new talker and ends 2 s after the last one (hang time).
        double t = playNow();
        uint32_t ok = osmotetradecoder.getVoiceBurstsOk(), bad = osmotetradecoder.getVoiceBurstsBad();
        if (ok + bad != playSeenOk + playSeenBad) {
            int vt = osmotetradecoder.getVoiceTn();
            // call and talker from the call on the timeslot (see TetraSubscriberTable::callOnSlot);
            // an address still unknown (0) does not start a new transmission
            TetraSubscriberTable::SlotCall o = subscribers.callOnSlot(vt);
            if (vt == 0) {
                // direct mode speech (no timeslot of a cell): call and talker from the DM-MAC
                dmo::Status ds = dmoRx.status();
                o.called = ds.dst;
                o.talker = ds.src;
                o.individual = !ds.group;
            }
            bool same = play.valid && play.ts == vt && (o.called == 0 || play.group == 0 || play.group == o.called)
                        && (o.talker == 0 || play.talker == 0 || play.talker == o.talker);
            if (!same) {
                if (play.valid) { playLast = play; }
                if (o.called != playCallGroup || t - playLastVoiceAny > 10.0) { playCallStart = t; playCallGroup = o.called; }
                play = PlayInfo();
                play.valid = true;
                play.ts = vt;
                play.group = o.called;
                play.individual = o.individual;
                play.start = t;
                play.ok0 = playSeenOk;
                play.bad0 = playSeenBad;
            }
            if (!play.group && o.called) { play.group = o.called; play.individual = o.individual; }
            if (!play.talker && o.talker) { play.talker = o.talker; }
            play.lastVoice = t;
            play.ok = ok;
            play.bad = bad;
            playLastVoiceAny = t;
            playSeenOk = ok;
            playSeenBad = bad;
        }
        {
            std::lock_guard<std::mutex> lk(simPlayMtx);
            if (simPlay.mode) {
                PlayInfo q;
                q.valid = true; q.ts = simPlay.ts; q.group = simPlay.group; q.talker = simPlay.talker;
                q.ok0 = 0; q.bad0 = 0; q.ok = simPlay.ok; q.bad = simPlay.bad;
                if (simPlay.fresh) { simPlayT0 = t; simPlay.fresh = false; }
                if (simPlay.mode == 1) {
                    q.start = simPlayT0 - simPlay.sec; q.lastVoice = t;
                    play = q; playCallStart = q.start; playLastVoiceAny = t;
                }
                else {
                    q.start = simPlayT0 - simPlay.sec - 8.0; q.lastVoice = simPlayT0 - simPlay.sec;
                    playLast = q; play.valid = false;
                }
            }
        }
        if (play.valid && t - play.lastVoice > PLAY_HANG_S) { playLast = play; play.valid = false; }
        aqLoop(t);
        dmoCsvLoop();
        // the message holds over short gaps of the speech bursts (hang time)
        if (encMuted) { listenMutedEnc = encMuted; listenMutedEncT = t; }
        else if (t - listenMutedEncT > PLAY_HANG_S) { listenMutedEnc = 0; }
        (void)slotTraffic;
    }

    // timeslot of the speech played: "TS1".."TS4", direct mode (no timeslot): "DMO"
    static std::string tsText(int ts) { return ts == 0 ? std::string("DMO") : "TS" + std::to_string(ts); }
    static double playNow() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
    static std::string playClock(double s) {
        long v = (long)(std::max)(0.0, s);
        char b[24];
        if (v >= 3600) { snprintf(b, sizeof(b), "%ld:%02ld:%02ld", v / 3600, (v / 60) % 60, v % 60); }
        else { snprintf(b, sizeof(b), "%02ld:%02ld", v / 60, v % 60); }
        return b;
    }

    // "Playing" as a fixed instrument block (see the manual):
    //   wide:    what (timeslot, group) | who (talker) | duration | frames OK
    //   normal:  what            duration
    //            who             frames OK
    //   narrow:  what / who / duration  frames OK
    // The numbers are right-aligned in their own column, a field wraps only
    // inside itself, and the block keeps the height of its tallest content at
    // this width, also when nothing is played (grey "last:").
    void drawPlaying() {
        tw::Text("Playing:");
        float x0 = 0.0f;
        bool sameLine = tw::takeValueColumn(x0);
        const float em = ImGui::GetFontSize();
        const float gap = em * 1.5f;
        const float spY = ImGui::GetStyle().ItemSpacing.y;
        const float right = tw::rightEdge();
        float y0;
        if (sameLine) { y0 = ImGui::GetItemRectMin().y; ImGui::SameLine(0, 0); }
        else { y0 = ImGui::GetCursorScreenPos().y; }
        float A = (std::max)(em * 6.0f, right - x0);
        float full = tw::fullWidth();
        bool widthChanged = std::fabs(full - playModeAtW) > 0.5f;
        if (widthChanged) {
            // one line from 40 characters of value width (tile, wide menu), two lines
            // from 13 (the normal menu), below that three
            int target = A >= 40.0f * em ? 1 : (A >= 13.0f * em ? 2 : 3);
            // hysteresis: keep the current arrangement within 2 em of its limit
            bool keep = playModeAtW >= 0.0f && ((playMode == 1 && A >= 38.0f * em) || (playMode == 2 && A >= 11.0f * em && A < 42.0f * em) || (playMode == 3 && A < 15.0f * em));
            if (!keep) { playMode = target; }
            playModeAtW = full;
        }

        // field texts
        double t = playNow();
        bool live = play.valid;
        const PlayInfo& p = live ? play : playLast;
        std::string what, who, dur, fok;
        ImVec4 cWhat = tc::val(), cWho = tc::good(), cDur = tc::val(), cFok = tc::val();
        uint32_t nOk = 0, nBad = 0;
        if (p.valid) {
            std::string gc, gi;
            char b[200];
            if (p.group && p.individual) {
                // individual call: the called station, ISSI and call sign
                snprintf(b, sizeof(b), "%s  %s %s", tsText(p.ts).c_str(), ui_text::T("individual call to"), issiText(p.group).c_str());
            }
            else if (p.group) {
                describeSsi(p.group, TetraSubscriber::KIND_GROUP, gc, gi);
                snprintf(b, sizeof(b), "%s  %u%s", tsText(p.ts).c_str(), p.group, gi.empty() ? "" : ("  " + gi).c_str());
            }
            else { snprintf(b, sizeof(b), "%s", tsText(p.ts).c_str()); }
            what = b;
            if (p.talker) {
                std::string tcs, ti;
                describeSsi(p.talker, TetraSubscriber::KIND_INDIVIDUAL, tcs, ti);
                who = std::to_string(p.talker) + (tcs.empty() ? "" : "  " + tcs);
            }
            else { who = "talker not signalled"; }
            nOk = p.ok - p.ok0;
            nBad = p.bad - p.bad0;
            uint32_t n = nOk + nBad;
            if (n) {
                double pct = 100.0 * nOk / n;
                snprintf(b, sizeof(b), "%.0f %%", pct);
                fok = b;
                cFok = pct >= 98.0 ? tc::good() : (pct >= 90.0 ? tc::warn() : tc::bad());
            }
            else { fok = "-- %"; }
            if (live) { dur = playClock(t - p.start); }
            else {
                who = "last: " + who;
                long ago = (long)(t - p.lastVoice);
                dur = ago < 3600 ? std::to_string(ago) + " s ago" : playClock((double)ago) + " ago";
                cWhat = cWho = cDur = cFok = tc::grey();
            }
        }
        else { what = "-"; cWhat = tc::grey(); }
        if (!live && listenMutedEnc) { what = listenMutedEnc == 2 ? "encryption unknown - muted" : "encrypted call - muted"; cWhat = tc::warn(); }

        // geometry
        ImFont* font = ImGui::GetFont();
        const float fs = ImGui::GetFontSize();
        auto tw_ = [&](const std::string& s) { return ImGui::CalcTextSize(s.c_str()).x; };
        auto th = [&](const std::string& s, float w) { return (std::max)(ImGui::GetTextLineHeight(), ImGui::CalcTextSize(s.c_str(), nullptr, false, w).y); };
        float wDur = (std::max)(tw_("00:00"), tw_(dur));
        float wFok = (std::max)(tw_("100 %"), tw_(fok));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        auto put = [&](float x, float y, const ImVec4& c, const std::string& s, float wrap) {
            dl->AddText(font, fs, ImVec2(x, y), ImGui::GetColorU32(c), s.c_str(), nullptr, wrap);
        };
        auto putR = [&](float xr, float y, const ImVec4& c, const std::string& s) { put(xr - tw_(s), y, c, s, 0.0f); };
        float H = 0.0f;
        if (playMode == 1) {
            float T = (std::max)(em * 4.0f, A - (wDur + gap + wFok) - gap);
            float wWhat = T * 0.55f, wWho = T - wWhat - em;
            put(x0, y0, cWhat, what, wWhat);
            put(x0 + wWhat + em, y0, cWho, who, wWho);
            putR(right - wFok - gap, y0, cDur, dur);
            putR(right, y0, cFok, fok);
            H = (std::max)(th(what, wWhat), th(who, wWho));
        }
        else if (playMode == 2) {
            float T = (std::max)(em * 4.0f, A - (std::max)(wDur, wFok) - gap);
            float h1 = th(what, T);
            put(x0, y0, cWhat, what, T);
            putR(right, y0, cDur, dur);
            float y1 = y0 + h1 + spY;
            put(x0, y1, cWho, who, T);
            putR(right, y1, cFok, fok);
            H = h1 + spY + th(who, T);
        }
        else {
            float h1 = th(what, A);
            put(x0, y0, cWhat, what, A);
            float y1 = y0 + h1 + spY;
            float h2 = th(who, A);
            put(x0, y1, cWho, who, A);
            float y2 = y1 + h2 + spY;
            put(x0, y2, cDur, dur, 0.0f);
            put(x0 + wDur + gap, y2, cFok, fok, 0.0f);
            H = h1 + spY + h2 + spY + ImGui::GetTextLineHeight();
        }
        // fixed room: the tallest arrangement seen at this width (also when idle)
        int lines = playMode == 1 ? 1 : (playMode == 2 ? 2 : 3);
        float minH = lines * ImGui::GetTextLineHeight() + (lines - 1) * spY;
        if (widthChanged || std::fabs(full - playMaxHAtW) > 0.5f) { playMaxH = 0.0f; playMaxHAtW = full; }
        playMaxH = (std::max)(playMaxH, (std::max)(H, minH));

        // the block as one item: room in the layout, tooltip, right-click menu
        ImGui::SetCursorScreenPos(ImVec2(x0, y0));
        ImGui::InvisibleButton(CONCAT("##_tetra_playing_", name), ImVec2(A, playMaxH));
        if (ImGui::IsItemHovered()) {
            std::string tip;
            if (p.valid) {
                char b[512];
                snprintf(b, sizeof(b),
                         "%s on timeslot %d\n"
                         "Group / call: %u\n"
                         "Talker: %s\n"
                         "This transmission (PTT): %s\n"
                         "Call (all transmissions of the group): %s\n"
                         "Speech bursts: %u OK, %u with CRC error (bad frame indicator of the\n"
                         "channel decoding, EN 300 395-2); bursts stolen for signalling not counted\n"
                         "Hang time: %.0f s after the last speech burst\n"
                         "Right-click: priority list",
                         live ? "Playing" : "Last played", p.ts, p.group, p.talker ? std::to_string(p.talker).c_str() : "not signalled",
                         playClock((live ? t : p.lastVoice) - p.start).c_str(),
                         playClock((live ? t : p.lastVoice) - playCallStart).c_str(), nOk, nBad, PLAY_HANG_S);
                tip = b;
            }
            else { tip = "Nothing played yet. Shows the call on the loudspeaker: timeslot and group,\ntalker, duration of the transmission and the share of speech bursts without errors."; }
            ImGui::SetTooltip("%s", tip.c_str());
        }
        if (ImGui::BeginPopupContextItem(CONCAT("##_tetra_playing_ctx_", name))) {
            auto entry = [&](uint32_t ssi, bool group) {
                if (!ssi) { return; }
                tw::TextDisabled("%s %u", group ? ui_text::T("Group") : ui_text::T("Station"), ssi);
                ImGui::PushID((int)ssi + (group ? 0x40000000 : 0));
                if (ImGui::MenuItem(ui_text::T("Listen to this one (top of the priority list)"))) { listenAddTop(ssi, group); }
                if (!listenHas(ssi, group)) { if (ImGui::MenuItem(ui_text::T("Add to the end of the priority list"))) { listenAddEnd(ssi, group); } }
                else if (ImGui::MenuItem(ui_text::T("Remove from the priority list"))) { listenRemove(ssi, group); }
                ImGui::PopID();
            };
            entry(p.group, true);
            entry(p.talker, false);
            if (!p.valid) { tw::TextDisabled(ui_text::T("nothing played yet")); }
            ImGui::EndPopup();
        }
    }

    void drawListen(float menuWidth) {
        (void)menuWidth;
        tw::Text("Listen to:");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(130.0f * style::uiScale);
        if (ImGui::Combo(CONCAT("##_tetra_listen_", name), &listenMode, "Auto\0One timeslot\0Priority list\0")) { saveListen(); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Which voice call goes to the loudspeaker (one at a time - the ETSI codec\n"
                              "has a single state, two calls decoded in turn would mix):\n"
                              "Auto: the first active traffic timeslot.\n"
                              "One timeslot: only this timeslot.\n"
                              "Priority list: the first listed group / station that has a call now\n"
                              "(scanner); right-click a GSSI / ISSI in Stations & Traffic to add it."));
        }
        if (listenMode == 1) {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70.0f * style::uiScale);
            int t = listenTs - 1;
            if (ImGui::Combo(CONCAT("##_tetra_listen_ts_", name), &t, "TS1\0TS2\0TS3\0TS4\0")) { listenTs = t + 1; saveListen(); }
        }
        if (listenMode == 2) {
            if (tw::SameSmallButton(CONCAT("List...##_tetra_listen_list_", name))) { ImGui::OpenPopup(CONCAT("##_tetra_listen_pop_", name)); }
        }
        if (ImGui::BeginPopup(CONCAT("##_tetra_listen_pop_", name))) {
            tw::TextDisabled(ui_text::T("Priority list (top = highest). Right-click a GSSI / ISSI in\nStations & Traffic to add it, or enter it here."));
            int del = -1, up = -1;
            for (size_t i = 0; i < listenList.size(); i++) {
                auto& e = listenList[i];
                std::string c, inf;
                describeSsi(e.ssi, e.group ? TetraSubscriber::KIND_GROUP : TetraSubscriber::KIND_INDIVIDUAL, c, inf);
                std::string sid = std::to_string(i) + name;
                if (ImGui::SmallButton(("^##_ll_up_" + sid).c_str()) && i > 0) { up = (int)i; }
                ImGui::SameLine();
                if (ImGui::SmallButton(("x##_ll_del_" + sid).c_str())) { del = (int)i; }
                ImGui::SameLine();
                tw::Text("%zu. %s %u %s", i + 1, e.group ? "group" : "station", e.ssi, e.group ? inf.c_str() : c.c_str());
            }
            if (up > 0) { std::swap(listenList[up], listenList[up - 1]); saveListen(); }
            if (del >= 0) { listenList.erase(listenList.begin() + del); saveListen(); }
            ImGui::Separator();
            ImGui::SetNextItemWidth(110.0f * style::uiScale);
            ImGui::InputScalar(CONCAT("##_ll_add_", name), ImGuiDataType_U32, &listenAddSsi);
            ImGui::SameLine();
            {
                int gs = listenAddGroup ? 0 : 1;
                if (tw::Segmented(CONCAT("_ll_grp_", name), &gs, "Group\0Station\0")) { listenAddGroup = (gs == 0); }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton(CONCAT("Add##_ll_addb_", name)) && listenAddSsi > 0 && listenAddSsi <= 0xFFFFFF) { listenAddEnd(listenAddSsi, listenAddGroup); }
            if (toggle(CONCAT("Other calls when no listed one is active##_ll_oth_", name), &listenOthers)) { saveListen(); }
            ImGui::EndPopup();
        }
        // instrument view: the softkey "Mute encrypted" does this
        if (!instUi) {
            if (tw::SameCheckbox(CONCAT("Mute encrypted##_tetra_listen_enc_", name), &listenMuteEnc)) { saveListen(); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Encrypted speech cannot be decoded (no decryption in this program); played\n"
                                  "anyway it is only noise. Applies when the call is marked encrypted\n"
                                  "(air interface encryption or end-to-end flag of the call setup)."));
            }
        }
        // classic layout; the instrument view has the softkey "Play anyway"
        if (!instUi && listenUnknownMask && tw::SameSmallButton(CONCAT("Play anyway##_tetra_listen_any_", name))) { listenPlayAnyway(); }
        drawPlaying();
    }

    // ---------------- Tile column / strip below the waterfall ----------------

    static constexpr int S_VALUES = 100;   // pseudo section: big value tiles
    struct TileCfg { int sec; float w; };

    bool tileable(int sec) {
        switch (sec) {
        case S_VALUES: case S_CONST: case S_MEAS: case S_TXA: case S_TREND: case S_CARR:
        case S_BURST: case S_MP: case S_GPS: return true;
        case S_NET: return decoder_mode == 0;
        case S_SUBS: return decoder_mode == 0 && stationsOn;
        default: return false;
        }
    }
    const char* tileTitle(int sec) {
        switch (sec) {
        case S_VALUES: return "Values (large)";
        case S_CONST: return "Constellation";
        case S_MEAS: return "Measurements";
        case S_TXA: return "TX analysis";
        case S_TREND: return "Trends & timeslots";
        case S_CARR: return "Carriers";
        case S_BURST: return "Burst analysis";
        case S_MP: return "Multipath";
        case S_GPS: return "GPS & coverage";
        case S_NET: return "Network & cell";
        case S_SUBS: return "Stations & Traffic";
        default: return "?";
        }
    }
    // menu header labels (same IDs as in drawSection)
    std::string sectionLabel(int id) {
        switch (id) {
        case S_MEAS: return "Measurements##_tetra_meas_";
        case S_CONST: return "Constellation##_tetra_const_";
        case S_TXA: return "TX analysis (spectrum)##_tetra_txa_";
        case S_TREND: return "Trends & timeslots##_tetra_trend_";
        case S_CARR: return "Carriers (multi-carrier)##_tetra_carr_";
        case S_BURST: return "Burst analysis (uplink)##_tetra_burst_";
        case S_MP: return "Multipath (downlink)##_tetra_mp_";
        case S_GPS: return "GPS & coverage map##_tetra_gps_";
        case S_NET: return "Network & cell##_tetra_net_";
        case S_SUBS: return "Stations & Traffic##_tetra_subs_";
        default: return "?##_tetra_unk_";
        }
    }
    bool bottomActive() { return tileBottom && tileable(S_SUBS); }
    bool tilesActive() { return enabled && (!tiles.empty() || touch::enabled()); }
    bool inTiles(int sec) {
        if (!enabled) { return false; }
        if (sec == S_SUBS && bottomActive()) { return true; }
        if (tiles.empty() && !touch::enabled()) { return false; }
        for (auto& t : tiles) { if (t.sec == sec && tileable(sec)) { return true; } }
        return false;
    }
    void removeFromTiles(int sec) {
        tiles.erase(std::remove_if(tiles.begin(), tiles.end(), [sec](const TileCfg& t) { return t.sec == sec; }), tiles.end());
        if (sec == S_SUBS) { tileBottom = false; }
        saveTiles();
    }

    void saveTiles() {
        config.acquire();
        json& t = config.conf[name]["tiles"];
        t = json::object();
        json arr = json::array();
        for (auto& x : tiles) {
            json e;
            e["sec"] = x.sec == S_VALUES ? std::string("values") : std::string(sectionKey(x.sec));
            e["w"] = x.w;
            arr.push_back(e);
        }
        t["column"] = arr;
        t["width"] = tileColW / style::uiScale;
        t["bottom"] = tileBottom;
        t["bottomHeight"] = tileBottomH / style::uiScale;
        t["preset"] = tilePreset;
        t["touchStep"] = touchStepIdx;
        config.conf[name]["layoutPreset"] = tilePreset;
        config.release(true);
        tilesDirty = false;
    }

    void loadTiles() {
        json& c = config.conf[name];
        if (!c.contains("tiles") || !c["tiles"].is_object()) {
            // from v0.22: the presets opened own windows - turn them into tiles once
            if (c.contains("layoutPreset")) {
                int p = c["layoutPreset"];
                if (p == 1 || p == 2) { tilesMigrate = p; }
            }
            return;
        }
        json& t = c["tiles"];
        tiles.clear();
        if (t.contains("column") && t["column"].is_array()) {
            for (auto& e : t["column"]) {
                if (!e.contains("sec")) { continue; }
                std::string k = e["sec"];
                int sec = -1;
                if (k == "values") { sec = S_VALUES; }
                for (int i = 0; i < S_COUNT; i++) { if (k == sectionKey(i)) { sec = i; } }
                if (sec < 0) { continue; }
                float w = e.contains("w") ? (float)e["w"] : 1.0f;
                tiles.push_back({ sec, std::clamp(w, 0.02f, 50.0f) });
            }
        }
        if (t.contains("width")) { tileColW = (float)t["width"] * style::uiScale; }
        if (t.contains("bottom")) { tileBottom = t["bottom"]; }
        if (t.contains("bottomHeight")) { tileBottomH = (float)t["bottomHeight"] * style::uiScale; }
        if (t.contains("preset")) { tilePreset = t["preset"]; }
        if (t.contains("touchStep")) { touchStepIdx = std::clamp((int)t["touchStep"], 0, 4); }
    }

    // every frame (GUI thread): register / remove the panels in the main window
    void updatePanels() {
        // manual in the top bar (button; also the key F1); the label follows the language
        if (enabled) {
            std::string ml = ui_text::T("Manual");
            if (ml != manualLabelSet) { gui::mainWindow.setManual([this]() { openManual(); }, ml); manualLabelSet = ml; }
            if (!topItemsSet) { gui::mainWindow.setTopItems([this]() { return topItemsWidth(); }, [this]() { drawTopItems(); }); topItemsSet = true; }
        }
        // instrument UI (test version) replaces the tile column and its presets
        if (instUi && enabled) {
            if (!instActive) { removePanels(); instActive = true; }
            updateInstPanels();
            return;
        }
        if (instActive) { removeInstPanels(); }
        if (tilesMigrate > 0) { int p = tilesMigrate; tilesMigrate = 0; applyLayout(p); }
        { int lr = layoutReq.exchange(-1); if (lr >= 0) { applyLayout(lr); } }
        if (touch::enabled() && enabled && tiles.empty()) { applyLayout(3); }
        bool side = tilesActive();
        bool bottom = enabled && bottomActive() && !touch::enabled();
        if (side != sideRegistered) {
            if (side) { gui::mainWindow.setSidePanel([this]() { drawSidePanel(); }, &tileColW); }
            else { gui::mainWindow.setSidePanel(nullptr, nullptr); }
            sideRegistered = side;
        }
        if (bottom != bottomRegistered) {
            if (bottom) { gui::mainWindow.setBottomPanel([this]() { drawBottomPanel(); }, &tileBottomH); }
            else { gui::mainWindow.setBottomPanel(nullptr, nullptr); }
            bottomRegistered = bottom;
        }
        // splitters of the main window changed a size: save once the mouse is released
        if ((side || bottom) && gui::mainWindow.splitterActive()) { tilesDirty = true; }
        if (tilesDirty && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) { saveTiles(); }
    }
    void removePanels() {
        if (!manualLabelSet.empty()) { gui::mainWindow.setManual(nullptr, ""); manualLabelSet.clear(); }
        if (topItemsSet) { gui::mainWindow.setTopItems(nullptr, nullptr); topItemsSet = false; }
        if (sideRegistered) { gui::mainWindow.setSidePanel(nullptr, nullptr); sideRegistered = false; }
        if (bottomRegistered) { gui::mainWindow.setBottomPanel(nullptr, nullptr); bottomRegistered = false; }
        if (instActive) { removeInstPanels(); }
    }

    void drawTileBody(int sec, float w, float h) {
        switch (sec) {
        case S_VALUES: drawBigValues(w); break;
        case S_CONST: {
            drawConstellationOptions("t");
            float side = (std::min)(w, (std::max)(80.0f * style::uiScale, h - ImGui::GetFrameHeightWithSpacing() * 1.5f));
            float x0 = ImGui::GetCursorPosX();
            if (w > side) { ImGui::SetCursorPosX(x0 + (w - side) * 0.5f); }
            drawConstellation(side);
            break;
        }
        case S_MEAS: drawMeasWindow(w); break;
        case S_TXA: drawTxAnalysis(w); break;
        case S_TREND: drawTrends(w); break;
        case S_CARR: drawCarriers(w); break;
        case S_BURST: drawBursts(w); break;
        case S_MP: { bool was = mpRun; drawMultipath(w); if (was != mpRun) { saveMpConfig(); } break; }
        case S_GPS: drawGpsCoverage(w); break;
        case S_NET: drawNetworkBody(w); break;
        case S_SUBS: drawSubscribersBody(w, 0); break;
        default: break;
        }
    }

    // tile header: section choice, close; returns false if the tile was closed
    bool tileHeader(int i) {
        std::string id = std::to_string(i) + "_" + name;
        float bw = ImGui::GetFrameHeight();
        ImGui::SetNextItemWidth((std::max)(60.0f, ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x));
        if (ImGui::BeginCombo(("##_tile_sec_" + id).c_str(), tileTitle(tiles[i].sec))) {
            static const int order[] = { S_VALUES, S_CONST, S_MEAS, S_NET, S_SUBS, S_TXA, S_TREND, S_CARR, S_BURST, S_MP, S_GPS };
            for (int sec : order) {
                if (!tileable(sec)) { continue; }
                bool used = false;
                for (size_t k = 0; k < tiles.size(); k++) { if (k != (size_t)i && tiles[k].sec == sec) { used = true; } }
                if (sec == S_SUBS && bottomActive()) { used = true; }
                if (ImGui::Selectable(tileTitle(sec), tiles[i].sec == sec, used ? ImGuiSelectableFlags_Disabled : 0)) {
                    if (bool* f = detachFlag(sec)) { if (*f) { setDetached(sec, false); } }
                    tiles[i].sec = sec;
                    saveTiles();
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button(("x##_tile_close_" + id).c_str(), ImVec2(bw, bw))) {
            tiles.erase(tiles.begin() + i);
            saveTiles();
            return false;
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Close this tile (the section goes back into the menu)")); }
        return true;
    }

    void addTile() {
        static const int order[] = { S_CONST, S_MEAS, S_NET, S_TREND, S_GPS, S_TXA, S_CARR, S_BURST, S_MP, S_SUBS, S_VALUES };
        for (int sec : order) {
            if (!tileable(sec) || inTiles(sec)) { continue; }
            if (bool* f = detachFlag(sec)) { if (*f) { setDetached(sec, false); } }
            float w = 0.0f;
            for (auto& t : tiles) { w += t.w; }
            tiles.push_back({ sec, tiles.empty() ? 1.0f : w / tiles.size() });
            saveTiles();
            return;
        }
    }

    void drawSidePanel() {
        if (touch::enabled()) { drawTouchPanel(); return; }
        const float split = 6.0f * style::uiScale;
        // tool row
        if (ImGui::SmallButton(CONCAT("+ Tile##_tile_add_", name))) { addTile(); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Add a tile below (choose its content in the tile header)")); }
        if (stationsOn && decoder_mode == 0) {
            ImGui::SameLine();
            bool b = tileBottom;
            if (toggle(CONCAT("Stations below##_tile_bottom_", name), &b)) {
                if (b) { removeFromTiles(S_SUBS); if (subsDetached) { setDetached(S_SUBS, false); } }
                tileBottom = b;
                saveTiles();
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Stations & Traffic as a wide strip below the waterfall")); }
        }
        ImGui::SameLine();
        if (ImGui::SmallButton(CONCAT("Reset##_tile_reset_", name))) { applyLayout(tilePreset); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Back to the chosen layout preset (Layout... in the TETRA menu)")); }
        // drop sections that are not available in the current mode (e.g. NETSYMS)
        std::vector<int> vis;
        for (size_t i = 0; i < tiles.size(); i++) { if (tileable(tiles[i].sec)) { vis.push_back((int)i); } }
        if (vis.empty()) {
            tw::TextDisabled(ui_text::T("No tiles. Add one with '+ Tile' or choose a\nlayout preset (Layout... in the TETRA menu)."));
            return;
        }
        float avail = ImGui::GetContentRegionAvail().y - split * (vis.size() - 1);
        float wsum = 0.0f;
        for (int i : vis) { wsum += tiles[i].w; }
        const float minH = ImGui::GetFrameHeightWithSpacing() * 2.0f;
        for (size_t n = 0; n < vis.size(); n++) {
            int i = vis[n];
            float h = (std::max)(minH, avail * tiles[i].w / wsum);
            if (n + 1 == vis.size()) { h = 0.0f; }   // last one takes the rest
            std::string cid = "##_tile_" + std::to_string(i) + "_" + name;
            ImGui::BeginChild(cid.c_str(), ImVec2(0, h), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            bool alive = tileHeader(i);
            if (alive) {
                ImGui::BeginChild((cid + "_body").c_str(), ImVec2(0, 0), false);
                ImVec2 a = ImGui::GetContentRegionAvail();
                drawTileBody(tiles[i].sec, a.x, a.y);
                touch::dragScroll();
                ImGui::EndChild();
            }
            ImGui::EndChild();
            if (!alive) { return; }   // indices changed: redraw next frame
            if (n + 1 < vis.size()) {
                int j = vis[n + 1];
                ImGui::InvisibleButton((cid + "_split").c_str(), ImVec2(ImGui::GetContentRegionAvail().x, split));
                bool hov = ImGui::IsItemHovered(), act = ImGui::IsItemActive();
                if (hov || act) { ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS); }
                ImGui::GetWindowDrawList()->AddRectFilled(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(),
                                                         ImGui::GetColorU32(act ? ImGuiCol_SeparatorActive : hov ? ImGuiCol_SeparatorHovered : ImGuiCol_Separator));
                if (act) {
                    float dy = ImGui::GetIO().MouseDelta.y;
                    float dw = dy / (std::max)(1.0f, avail) * wsum;
                    float lo = minH / (std::max)(1.0f, avail) * wsum;
                    if (tiles[i].w + dw < lo) { dw = lo - tiles[i].w; }
                    if (tiles[j].w - dw < lo) { dw = tiles[j].w - lo; }
                    tiles[i].w += dw;
                    tiles[j].w -= dw;
                    tilesDirty = true;
                }
            }
        }
    }

    void drawBottomPanel() {
        ImVec2 a = ImGui::GetContentRegionAvail();
        tw::Text(ui_text::T("Stations & Traffic"));
        ImGui::SameLine();
        if (ImGui::SmallButton(CONCAT("x##_tile_bclose_", name))) { tileBottom = false; saveTiles(); return; }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Close the strip (back into the menu)")); }
        ImGui::BeginChild(CONCAT("##_tile_bottom_body_", name), ImVec2(0, 0), false);
        drawSubscribersBody(a.x, 0);
        touch::dragScroll();
        ImGui::EndChild();
    }

    // ---------------- Touch layout: tabs, large values, frequency keys ----------------

    void drawBigValues(float w) {
        TetraMeasSnapshot m = meas.get();
        bool cal = levelCalEff != 0.0f;
        GpsFix g = posFix();
        char v[6][48];
        snprintf(v[0], 48, (m.valid && m.sdrActive) ? (cal ? "%.1f dBm" : "%.1f dBFS") : "--", m.levelDbfs + (cal ? levelCalEff : 0.0f));
        snprintf(v[1], 48, (m.valid && m.symSync) ? "%.1f dB" : "--", m.merDb);
        snprintf(v[2], 48, (m.valid && m.symSync) ? "%.1f %%" : "--", m.evmPct);
        if (m.absErrValid) { snprintf(v[3], 48, "%+.0f Hz", m.absErrHz); }
        else if (m.valid && m.symSync) { snprintf(v[3], 48, "%+.0f Hz*", m.carrierOffsetHz); }
        else { snprintf(v[3], 48, "--"); }
        snprintf(v[4], 48, "%d", (int)subscribers.snapshot().size());
        if (!posRunning()) { snprintf(v[5], 48, "%s", ui_text::T("off")); }
        else if (!g.valid) { snprintf(v[5], 48, ui_text::T("no fix (%d sat)"), g.sats); }
        else { snprintf(v[5], 48, ui_text::T("fix, %d sat"), g.sats); }
        static const char* keys[6] = { "Level", "MER", "Decoder EVM", "Freq. error", "Stations", "GPS" };
        static const char* tips[6] = { nullptr, nullptr, nullptr,
                                       "Carrier frequency against the frequency announced by the cell (SYSINFO).\n* = against the TETRA VFO only (no SYSINFO yet).",
                                       "Stations seen since the start (amateur radio mode).",
                                       "GPS receiver: fix and satellites." };
        int cols = w > 360.0f * style::uiScale ? 2 : 1;
        float cw = (w - (cols - 1) * ImGui::GetStyle().ItemSpacing.x) / cols;
        for (int k = 0; k < 6; k++) {
            if (k % cols != 0) { ImGui::SameLine(); }
            // tile height from its content: title row with the info button and the value in the big font
            float th = (std::max)(ImGui::GetFontSize() * 4.2f, ImGui::GetStyle().WindowPadding.y * 2.0f + ImGui::GetFrameHeight() +
                                  ImGui::GetStyle().ItemSpacing.y + style::bigFont->FontSize);
            ImGui::BeginChild((std::string("##_bigv_") + std::to_string(k) + name).c_str(), ImVec2(cw, th), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            tw::TextDisabled("%s", ui_text::T(keys[k]));
            float bs = ImGui::GetFrameHeight() * 1.2f;
            ImGui::SameLine(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - bs - ImGui::GetStyle().ItemSpacing.x);
            ImGui::SmallButton((std::string("i##_bigvi_") + std::to_string(k) + name).c_str());
            bool tipHere = ImGui::IsItemHovered() || ImGui::IsItemActive();
            if (tipHere) {
                if (k == 0) { ImGui::SetTooltip("%s", tetra_help::text(tetra_help::LEVEL)); }
                else if (k == 1 || k == 2) { ImGui::SetTooltip("%s", tetra_help::text(tetra_help::MER)); }
                else { ImGui::SetTooltip("%s", ui_text::T(tips[k])); }
            }
            ImGui::PushFont(style::bigFont);
            ImGui::TextColored(tc::val(), "%s", v[k]);
            ImGui::PopFont();
            ImGui::EndChild();
        }
    }

    void drawTouchPanel() {
        static const double steps[5] = { 6250.0, 12500.0, 25000.0, 100000.0, 1000000.0 };
        static const char* stepTxt = "6.25 kHz\0" "12.5 kHz\0" "25 kHz\0" "100 kHz\0" "1 MHz\0";
        float bh = ImGui::GetFrameHeight() * 1.6f;
        // frequency keys
        if (vfo) {
            double f = mainVfoFreq();
            double st = steps[std::clamp(touchStepIdx, 0, 4)];
            if (ImGui::Button(CONCAT("-##_touch_fdn_", name), ImVec2(bh * 1.3f, bh))) { tuner::tune(tuner::TUNER_MODE_NORMAL, name, std::round(f / st) * st - st); }
            ImGui::SameLine();
            ImGui::PushFont(style::bigFont);
            ImGui::Text("%.4f", f / 1e6);
            ImGui::PopFont();
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("+##_touch_fup_", name), ImVec2(bh * 1.3f, bh))) { tuner::tune(tuner::TUNER_MODE_NORMAL, name, std::round(f / st) * st + st); }
            ImGui::SameLine();
            ImGui::SetNextItemWidth((std::max)(70.0f * style::uiScale, ImGui::GetContentRegionAvail().x));
            if (ImGui::Combo(CONCAT("##_touch_step_", name), &touchStepIdx, stepTxt)) { saveTiles(); }
        }
        std::vector<int> vis;
        for (size_t i = 0; i < tiles.size(); i++) { if (tileable(tiles[i].sec)) { vis.push_back((int)i); } }
        if (vis.empty()) { return; }
        touchTab = std::clamp(touchTab, 0, (int)vis.size() - 1);
        float tabH = ImGui::GetFrameHeight() * 1.8f;
        ImGui::BeginChild(CONCAT("##_touch_body_", name), ImVec2(0, -(tabH + ImGui::GetStyle().ItemSpacing.y)), true);
        ImVec2 a = ImGui::GetContentRegionAvail();
        drawTileBody(tiles[vis[touchTab]].sec, a.x, a.y);
        touch::dragScroll();
        ImGui::EndChild();
        // tabs at the bottom
        float tw_ = (ImGui::GetContentRegionAvail().x - (vis.size() - 1) * ImGui::GetStyle().ItemSpacing.x) / vis.size();
        for (size_t n = 0; n < vis.size(); n++) {
            if (n > 0) { ImGui::SameLine(); }
            bool act = (int)n == touchTab;
            if (act) { ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive)); }
            if (ImGui::Button((std::string(tileTitle(tiles[vis[n]].sec)) + "##_touch_tab_" + std::to_string(n) + name).c_str(), ImVec2(tw_, tabH))) { touchTab = (int)n; }
            if (act) { ImGui::PopStyleColor(); }
        }
    }

    // ---------------- Instrument UI (test version): one surface like a measuring instrument ----------------
    // Status bar on top, mode and softkey column on the right, message line at the
    // bottom; each mode has a fixed arrangement. There is no SDR menu: its sections
    // (source, audio, display, modules ...) are pages of the Settings dialog, the
    // source section also opens from the "RF / Gain" softkey.

    enum InstMode { IM_MONITOR = 0, IM_MEASURE, IM_DRIVE, IM_ALIGN, IM_COUNT };
    enum InstView { IV_SPECTRUM = 0, IV_CONST, IV_TXA, IV_BURST, IV_CARR, IV_TREND, IV_MP, IV_AUDIO, IV_M17MOD, IV_M17MAP, IV_FM, IV_DMR, IV_COUNT };
    enum InstState { ST_NONE = 0, ST_OK, ST_WARN, ST_BAD };

    static const char* instModeName(int m) {
        static const char* n[IM_COUNT] = { "Monitor", "Measure", "Drive test", "Alignment" };
        return n[std::clamp(m, 0, IM_COUNT - 1)];
    }
    static const char* instViewName(int v) {
        static const char* n[IV_COUNT] = { "Spectrum", "Constellation", "TX spectrum (ACP)", "Burst (uplink)", "Carriers", "Trends", "Multipath", "Audio quality", "4FSK modulation", "Station map", "FM modulation", "Burst (time slot)" };
        return n[std::clamp(v, 0, IV_COUNT - 1)];
    }
    static ImVec4 instColor(int st) {
        switch (st) {
        case ST_OK: return tc::good();
        case ST_WARN: return tc::warn();
        case ST_BAD: return tc::bad();
        default: return tc::grey();
        }
    }

    // KMZ/KML + HTML map from a CSV log; the legend texts use the program font
    void startMapExport(const std::string& logPath) {
        core::configManager.acquire();
        std::string res = core::configManager.conf.contains("resourcesDirectory") ? core::configManager.conf["resourcesDirectory"].get<std::string>() : std::string();
        core::configManager.release();
        mapExport.fontPath = res.empty() ? std::string() : res + "/fonts/Roboto-Medium.ttf";
        mapExport.crcLimit = evalView.crcLimit;
        mapExport.exportAsync(logPath, (CoverageMapExporter::Metric)mapMetric, meas.getCellLock().active);
    }

    void loadInstConfig() {
        json& c = config.conf[name];
        // the classic layout is no longer offered: always the instrument view (debug command "ui" for tests)
        instUi = true;
        if (c.contains("instMode")) { instMode = std::clamp((int)c["instMode"], 0, IM_COUNT - 1); }
        if (c.contains("instView")) { instView = std::clamp((int)c["instView"], 0, IV_COUNT - 1); }
        if (c.contains("instSideW")) { instSideW = (float)c["instSideW"] * style::uiScale; }
        if (c.contains("instBottomH")) { instBottomH = (float)c["instBottomH"] * style::uiScale; }
        if (c.contains("alignMs")) { alignMs = c["alignMs"]; }
        if (c.contains("uiLang")) { ui_text::lang() = (c["uiLang"] == "de") ? ui_text::DE : ui_text::EN; }
    }
    void saveInstConfig() {
        config.acquire();
        json& c = config.conf[name];
        c["instUi"] = instUi;
        c["instMode"] = instMode;
        c["instView"] = instView;
        c["instSideW"] = instSideW / style::uiScale;
        c["instBottomH"] = instBottomH / style::uiScale;
        c["alignMs"] = alignMs;
        c["uiLang"] = ui_text::lang() == ui_text::DE ? "de" : "en";
        config.release(true);
        instDirty = false;
    }

    // main view: -1 = the normal waterfall, otherwise an own view
    int instMainKey() {
        if (instPage > 0 && (instMode == IM_MONITOR || instMode == IM_MEASURE)) { return 400 + instPage; }
        switch (instMode) {
        case IM_MEASURE: return instView == IV_SPECTRUM ? -1 : 100 + instView;
        case IM_DRIVE: return 200;
        case IM_ALIGN: return 300;
        default: return -1;
        }
    }

    // every frame (GUI thread)
    void updateInstPanels() {
        const float k = style::uiScale;
        // all settings are in the Settings dialog: no SDR menu column, no menu button
        gui::mainWindow.menuDisabled = true;
        // one VFO, normal tuning, level and MER in the status bar
        gui::mainWindow.compactTopBar = true;
        // an analysis starts when its view is chosen (like a measuring instrument)
        int vk = instMode * 100 + instView;
        if (vk != instViewSeen) {
            if (instViewSeen >= 100 && instViewSeen < 200) { instViewLeft(instViewSeen - 100); }
            if (instViewSeen >= 300 && instViewSeen < 400) { instViewLeft(IV_TXA); }   // alignment uses the TX analysis (ACP)
            instViewSeen = vk;
            if (instMode == IM_MEASURE) { instViewEntered(instView); }
            if (instMode == IM_ALIGN) { instViewEntered(IV_TXA); }
        }
        if (!sideRegistered) {
            gui::mainWindow.setSidePanel([this]() { drawInstSide(); }, &instSideW);
            sideRegistered = true;
        }
        // softkey column on the right and content column on the far left, both with a
        // fixed width (the width the content needs, no splitter)
        instSideW = instSoftW();
        gui::mainWindow.sidePanelFixed = true;
        float leftW = instContentW();
        if (!instLeftReg || std::fabs(leftW - instLeftW) > 0.5f) {
            instLeftW = leftW;
            gui::mainWindow.setLeftPanel([this]() { drawInstContent(); }, instLeftW);
            instLeftReg = true;
        }
        // strip below the main view only in Monitor (stations / network); the trends
        // are a view of their own (recorded in the background all the time)
        // (not with M17, FM, DMR, C4FM, P25 and NXDN: the stations and network lists are those of TETRA)
        bool wantBottom = (instMode == IM_MONITOR && instPage == 0 && radioStd == 0);
        if (wantBottom && !bottomRegistered) {
            gui::mainWindow.setBottomPanel([this]() { drawInstBottom(); }, &instBottomH);
            bottomRegistered = true;
        }
        else if (!wantBottom && bottomRegistered) {
            gui::mainWindow.setBottomPanel(nullptr, nullptr);
            bottomRegistered = false;
        }
        float topH = (std::max)(ImGui::GetFrameHeight(), style::valueFont->FontSize + 4.0f * k) + 10.0f * k;
        if (!instTopReg || std::fabs(topH - instTopH) > 0.5f) {
            instTopH = topH;
            gui::mainWindow.setTopPanel([this]() { drawStatusBar(); }, instTopH);
            instTopReg = true;
        }
        float msgH = ImGui::GetFrameHeight() + 4.0f * k;
        if (!instMsgReg || std::fabs(msgH - instMsgH) > 0.5f) {
            instMsgH = msgH;
            gui::mainWindow.setMessageBar([this]() { drawMessageBar(); }, instMsgH);
            instMsgReg = true;
        }
        int key = instMainKey();
        if (key != instMainCur) {
            if (key < 0) { gui::mainWindow.setMainView(nullptr); }
            else { gui::mainWindow.setMainView([this]() { drawInstMain(); }); }
            instMainCur = key;
        }
        if (gui::mainWindow.splitterActive()) { instDirty = true; }
        if (instDirty && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) { saveInstConfig(); }
    }
    void removeInstPanels() {
        if (sideRegistered) { gui::mainWindow.setSidePanel(nullptr, nullptr); sideRegistered = false; }
        if (bottomRegistered) { gui::mainWindow.setBottomPanel(nullptr, nullptr); bottomRegistered = false; }
        if (instTopReg) { gui::mainWindow.setTopPanel(nullptr, 0.0f); instTopReg = false; }
        if (instMsgReg) { gui::mainWindow.setMessageBar(nullptr, 0.0f); instMsgReg = false; }
        if (instMainCur != -1) { gui::mainWindow.setMainView(nullptr); instMainCur = -1; }
        gui::mainWindow.menuDisabled = false;
        gui::mainWindow.compactTopBar = false;
        gui::mainWindow.sidePanelFixed = false;
        instViewSeen = -1;
        if (instLeftReg) { gui::mainWindow.setLeftPanel(nullptr, 0.0f); instLeftReg = false; }
        rfOpen = false;
        instActive = false;
    }
    // what the operating mode in use offers: TETRA DMO has no cell, so only the modes,
    // views and keys that work without one (a later standard gets its own list here)
    bool opDmo() { return decoder_mode == 0 && dmoShown(); }
    // standard M17 (M17 Protocol Specification) instead of TETRA on the VFO frequency
    bool opM17() { return decoder_mode == 0 && radioStd == 1; }
    // analogue FM voice (EN 300 086)
    bool opFm() { return decoder_mode == 0 && radioStd == 2; }
    // DMR (TS 102 361-1)
    bool opDmr() { return decoder_mode == 0 && radioStd == 3; }
    // C4FM (System Fusion, Yaesu Amateur Radio Digital Standards 1.02)
    bool opYsf() { return decoder_mode == 0 && radioStd == 4; }
    // P25 phase 1 (TIA-102)
    bool opP25() { return decoder_mode == 0 && radioStd == 5; }
    // NXDN (NXDN TS 1-A), 4800 and 9600 bit/s
    bool opNxdn() { return decoder_mode == 0 && radioStd == 6; }
    // operating mode for the keys: 0 TETRA TMO, 1 TETRA DMO, 2 M17, 3 FM, 4 DMR, 5 C4FM, 6 P25, 7 NXDN
    static constexpr int OP_COUNT = 8;
    int opNow() { return opNxdn() ? 7 : opP25() ? 6 : opYsf() ? 5 : opDmr() ? 4 : opFm() ? 3 : opM17() ? 2 : opDmo() ? 1 : 0; }
    bool modeOffered(int m) { return modeOffered(m, opNow()); }
    bool viewOffered(int v) { return viewOffered(v, opNow()); }
    bool modeOffered(int m, int op) { return op == 0 || m == IM_MONITOR || m == IM_MEASURE; }
    bool viewOffered(int v, int op) {
        if (op == 2) { return v == IV_SPECTRUM || v == IV_M17MOD || v == IV_M17MAP; }
        if (op == 3) { return v == IV_SPECTRUM || v == IV_FM; }
        if (op == 4) { return v == IV_SPECTRUM || v == IV_M17MOD || v == IV_DMR; }
        if (op == 5 || op == 6 || op == 7) { return v == IV_SPECTRUM || v == IV_M17MOD; }
        if (v == IV_M17MOD || v == IV_M17MAP || v == IV_FM || v == IV_DMR) { return false; }
        return op == 0 || v == IV_SPECTRUM || v == IV_TXA || v == IV_AUDIO;
    }
    int viewsOffered() { int n = 0; for (int v = 0; v < IV_COUNT; v++) { if (viewOffered(v)) { n++; } } return n; }

    void setInstMode(int m) {
        instMode = std::clamp(m, 0, IM_COUNT - 1);
        instPage = 0;
        saveInstConfig();
    }

    // a filled header line over the full width (like the panel headers of an instrument)
    void instHeader(const char* txt, float w, const char* right = nullptr) {
        ImVec2 p = ImGui::GetCursorScreenPos();
        float h = ImGui::GetFrameHeight();
        ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(ImGuiCol_TableHeaderBg), 3.0f);
        ImVec2 pad = ImGui::GetStyle().FramePadding;
        ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + pad.x, p.y + pad.y), ImGui::GetColorU32(ImGuiCol_Text), txt);
        // the right text only when it fits beside the left one (narrow windows)
        if (right && pad.x + ImGui::CalcTextSize(txt).x + ImGui::GetFontSize() + ImGui::CalcTextSize(right).x + pad.x <= w) {
            float rw = ImGui::CalcTextSize(right).x;
            ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + w - rw - pad.x, p.y + pad.y), ImGui::GetColorU32(ImGuiCol_TextDisabled), right);
        }
        ImGui::Dummy(ImVec2(w, h));
    }
    static void instDot(int st) {
        ImVec2 p = ImGui::GetCursorScreenPos();
        float r = ImGui::GetFontSize() * 0.28f;
        ImVec2 c(p.x + r + 1.0f, p.y + ImGui::GetTextLineHeight() * 0.5f);
        if (st == ST_NONE) { ImGui::GetWindowDrawList()->AddCircle(c, r, ImGui::GetColorU32(instColor(st)), 12, 1.5f); }
        else { ImGui::GetWindowDrawList()->AddCircleFilled(c, r, ImGui::GetColorU32(instColor(st)), 12); }
        ImGui::Dummy(ImVec2(2.0f * r + 2.0f, ImGui::GetTextLineHeight()));
    }

    // ---- status bar ----
    // widest: longest text the value can have - the field keeps that width, so
    // nothing moves when a value changes its length; right: numbers right-aligned
    void statusItem(const char* label, ImVec4 col, const char* value, const char* widest = nullptr, bool right = false) {
        // all items of the bar start on the same line top (lineY); the label in the
        // smaller base font is moved down to sit centred next to the value
        ImGui::SameLine(0.0f, ImGui::GetFontSize() * 1.1f);
        float lineY = ImGui::GetCursorPosY();
        ImGui::SetCursorPosY(lineY + 0.5f * (style::valueFont->FontSize - style::baseFont->FontSize));
        ImGui::TextDisabled("%s", ui_text::T(label));
        ImGui::SameLine(0.0f, ImGui::GetFontSize() * 0.35f);
        ImGui::PushFont(style::valueFont);
        float tw = ImGui::CalcTextSize(value).x;
        float fw = widest ? (std::max)(tw, ImGui::CalcTextSize(widest).x) : tw;
        ImVec2 start(ImGui::GetCursorPosX(), lineY);
        ImGui::SetCursorPos(start);
        if (right) { ImGui::SetCursorPosX(start.x + fw - tw); }
        ImGui::TextColored(col, "%s", value);
        float lh = ImGui::GetItemRectSize().y;
        ImGui::PopFont();
        ImGui::SetCursorPos(start);
        ImGui::Dummy(ImVec2(fw, lh));
    }
    // longest of several translated texts (field width of a status item)
    const char* longestT(std::initializer_list<const char*> l) {
        const char* best = "";
        float bw = -1.0f;
        for (const char* t : l) { float w = ImGui::CalcTextSize(ui_text::T(t)).x; if (w > bw) { bw = w; best = ui_text::T(t); } }
        return best;
    }
    // SDR overload in any mode: whole-band ADC peak (band monitor, last second), peak
    // at the TETRA demodulator input, or a DM burst above -3 dBFS; held for 3 s so a
    // short overload (one burst) is seen. pk: highest of the peaks that caused it.
    double ovlUntil = -1.0;
    float ovlPeak = -200.0f;
    bool sdrOverload(const TetraMeasSnapshot& m, float& pk) {
        double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        float p = -200.0f;
        if (bandRes.valid && !std::isnan(bandRes.peakDbfs)) { p = (std::max)(p, bandRes.peakDbfs); }
        if (m.valid && m.sdrActive) { p = (std::max)(p, m.peakDbfs); }
        double dPk = -200.0;
        if (now - dmoRx.lastOverload(dPk) <= 1.0) { p = (std::max)(p, (float)dPk); }
        if (p > -3.0f) {
            if (now > ovlUntil) { ovlPeak = p; }
            else { ovlPeak = (std::max)(ovlPeak, p); }
            ovlUntil = now + 3.0;
        }
        pk = ovlPeak;
        return now <= ovlUntil;
    }
    void drawStatusBar() {
        // tooltips of the frequency display (core widget) in the language of the analyzer
        gui::freqSelect.unitTip = ui_text::T("Enter the frequency (MHz)\nDouble click on the digits or key F");
        gui::freqSelect.entryTip = ui_text::T("Frequency in MHz (433.45 or 433,45)\nalso with unit: 433450k, 433450000 Hz, 0.43345 GHz\nEnter: tune   Esc: cancel");
        const float k = style::uiScale;
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 3.0f * k);
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 6.0f * k);
        // application badge (the shell is prepared for further standards); for TETRA a
        // button: shows the operating mode in use (TMO / DMO) and switches it
        const bool dmoNow = dmoShown();
        {
            const bool modeKey = decoder_mode == 0;
            const bool m17Now = opM17(), fmNow = opFm(), dmrNow = opDmr(), ysfNow = opYsf(), p25Now = opP25(), nxdnNow = opNxdn();
            const char* txt = !modeKey ? "TETRA" : nxdnNow ? "NXDN" : p25Now ? "P25" : ysfNow ? "C4FM" : dmrNow ? "DMR" : fmNow ? "FM" : m17Now ? "M17" : dmoNow ? "TETRA DMO" : "TETRA TMO";
            ImVec2 p = ImGui::GetCursorScreenPos();
            ImVec2 ts = ImGui::CalcTextSize(txt);
            ImVec2 pad(8.0f * k, 2.0f * k);
            ImVec2 sz(ts.x + 2 * pad.x, ts.y + 2 * pad.y);
            bool click = false, hov = false;
            if (modeKey) {
                click = ImGui::InvisibleButton(CONCAT("##_tetra_opmode_", name), sz);
                hov = ImGui::IsItemHovered();
            }
            else { ImGui::Dummy(sz); }
            ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + sz.x, p.y + sz.y),
                                                      ImGui::GetColorU32(hov ? ImGuiCol_ButtonHovered : ImGuiCol_ButtonActive), 3.0f);
            ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + pad.x, p.y + pad.y), IM_COL32(255, 255, 255, 255), txt);
            if (hov) {
                std::string tip = std::string(ui_text::T(nxdnNow ? "NXDN (NXDN TS 1-A) - measurements not yet checked with real transmitters" : p25Now ? "P25 phase 1 (TIA-102) - measurements not yet checked with real transmitters" : ysfNow ? "C4FM (System Fusion, Yaesu 1.02) - measurements not yet checked with real transmitters" : dmrNow ? "DMR (TS 102 361) - measurements not yet checked with real transmitters" : fmNow ? "FM (analogue voice, EN 300 086)" : m17Now ? "M17 (M17 Protocol Specification 2.2.0)" : dmoNow ? "Direct mode (DMO, EN 300 396)" : "Trunked mode (TMO, cell)")) + "\n";
                if (!m17Now && !fmNow && !dmrNow && !ysfNow && !p25Now && !nxdnNow && dmoMode == 0) { tip += std::string(ui_text::T("Operating mode Auto: DMO is shown when DM bursts are received.")) + "\n"; }
                tip += ui_text::T("Click: choose the operating mode (TETRA TMO, TETRA DMO, M17, FM, DMR, C4FM, P25, NXDN)");
                ImGui::SetTooltip("%s", tip.c_str());
            }
            if (click) { ImGui::OpenPopup(CONCAT("##_tetra_opmode_pop_", name)); }
            ImGui::SetNextWindowPos(ImVec2(p.x, p.y + sz.y));
            if (ImGui::BeginPopup(CONCAT("##_tetra_opmode_pop_", name))) {
                // the TETRA keys set the operating mode TMO / DMO as before (Auto only in the settings)
                if (ImGui::Selectable("TETRA TMO", radioStd == 0 && !dmoNow)) { setRadioStd(0); dmoMode = 1; config.acquire(); config.conf[name]["dmoMode"] = dmoMode; config.release(true); }
                if (ImGui::Selectable("TETRA DMO", radioStd == 0 && dmoNow)) { setRadioStd(0); dmoMode = 2; config.acquire(); config.conf[name]["dmoMode"] = dmoMode; config.release(true); }
                if (ImGui::Selectable("M17", m17Now)) { setRadioStd(1); }
                if (ImGui::Selectable("FM", fmNow)) { setRadioStd(2); }
                if (ImGui::Selectable(ui_text::T("DMR (untested)"), dmrNow)) { setRadioStd(3); }
                if (ImGui::Selectable(ui_text::T("C4FM (untested)"), ysfNow)) { setRadioStd(4); }
                if (ImGui::Selectable(ui_text::T("P25 phase 1 (untested)"), p25Now)) { setRadioStd(5); }
                if (ImGui::Selectable(ui_text::T("NXDN (untested)"), nxdnNow)) { setRadioStd(6); }
                ImGui::EndPopup();
            }
        }
        TetraMeasSnapshot m = meas.get();
        char b[96];
        // SDR overloaded (whole band, TETRA channel or DM bursts): a red bar over the
        // rest of the row instead of the measured values, which are not valid then
        float ovlPk = 0.0f;
        if (sdrOverload(m, ovlPk)) {
            ImGui::SameLine(0.0f, 12.0f * k);
            ImVec2 p = ImGui::GetCursorScreenPos();
            float h = ImGui::GetFrameHeight();
            float x1 = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
            char t[192];
            snprintf(t, sizeof(t), "%s  (%s %+.1f dBFS)", ui_text::T("SDR OVERLOADED - reduce the gain - measured values not valid"), ui_text::T("peak"), ovlPk);
            ImGui::Dummy(ImVec2((std::max)(10.0f, x1 - p.x), h));
            ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(x1, p.y + h), IM_COL32(200, 0, 0, 255), 3.0f);
            ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + 10.0f * k, p.y + 0.5f * (h - ImGui::GetFontSize())), IM_COL32(255, 255, 255, 255), t);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("A signal drives the ADC of the SDR to full scale (peak above -3 dBFS),\n"
                                                   "in the TETRA channel or anywhere in the received band. The receiver then\n"
                                                   "distorts: level, MER, vector error and spectrum are not valid.\n"
                                                   "Reduce the gain (RF / Gain) or add an attenuator in front of the SDR."));
            }
            return;
        }
        // sync / decoder
        int st = osmotetradecoder.getRxState();
        bool sym = symbolExtractor.sync;
        const char* wSync = longestT({ "Locked", "Searching", "No sync", "NETSYMS", "DM bursts" });
        // no samples arriving (SDR stopped): live values grey or "--", the last cell stays grey
        const bool live = m.valid && m.sdrActive;
        if (!live) { statusItem("Sync", tc::grey(), "--", wSync); }
        else if (decoder_mode != 0) { statusItem("Sync", sym ? tc::good() : tc::bad(), sym ? "NETSYMS" : ui_text::T("No sync"), wSync); }
        else if (opM17()) {
            // M17: a transmission being received, or frames in the last 2 s
            if (m17Rx.recent(2.0)) { statusItem("Sync", tc::good(), "M17", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (opFm()) {
            if (fmRx.recent(1.0)) { statusItem("Sync", tc::good(), "FM", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (opDmr()) {
            if (dmrRx.recent(2.0)) { statusItem("Sync", tc::good(), "DMR", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (opNxdn()) {
            if (nxdnRx.recent(2.0)) { statusItem("Sync", tc::good(), "NXDN", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (opP25()) {
            if (p25Rx.recent(2.0)) { statusItem("Sync", tc::good(), "P25", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (opYsf()) {
            if (ysfRx.recent(2.0)) { statusItem("Sync", tc::good(), "C4FM", wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (dmoNow) {
            // direct mode: DM bursts in the last 2 s (a DM channel is idle between calls)
            if (dmoRx.recent(2.0)) { statusItem("Sync", tc::good(), ui_text::T("DM bursts"), wSync); }
            else { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        }
        else if (st == 2) { statusItem("Sync", tc::good(), ui_text::T("Locked"), wSync); }
        else if (sym) { statusItem("Sync", tc::warn(), ui_text::T("Searching"), wSync); }
        else { statusItem("Sync", tc::bad(), ui_text::T("No sync"), wSync); }
        if (opM17()) {
            TetraM17Receiver::Snapshot ms = m17Rx.get();
            if (ms.hasCur && ms.cur.lsfValid) { statusItem("Source", live ? tc::val() : tc::grey(), m17::decodeAddress(ms.cur.lsf.src).c_str(), "888-88888 CC 88"); }
            else { statusItem("Source", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (opFm()) {
            TetraFmReceiver::Snapshot fs = fmRx.get();
            std::string s = fs.hasCur ? fmSubText(fs.cur) : std::string();
            statusItem("Signalling", live && fs.cur.active && !s.empty() ? tc::val() : tc::grey(), s.empty() ? "--" : s.c_str(), "888-88888 CC 88");
        }
        else if (opDmr()) {
            TetraDmrReceiver::Snapshot ds = dmrRx.get();
            if (ds.m.valid && ds.m.cc >= 0) { snprintf(b, sizeof(b), "%d", ds.m.cc); statusItem("Colour code", live && ds.active ? tc::val() : tc::grey(), b, "888-88888 CC 88"); }
            else { statusItem("Colour code", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (opNxdn()) {
            TetraNxdnReceiver::Snapshot ns = nxdnRx.get();
            if (ns.hasCur && ns.cur.ran >= 0) { snprintf(b, sizeof(b), "%d", ns.cur.ran); statusItem("RAN", live && ns.active ? tc::val() : tc::grey(), b, "888-88888 CC 88"); }
            else { statusItem("RAN", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (opP25()) {
            TetraP25Receiver::Snapshot ps = p25Rx.get();
            if (ps.hasCur) { snprintf(b, sizeof(b), "%03X", ps.cur.nac & 0xfff); statusItem("NAC", live && ps.active ? tc::val() : tc::grey(), b, "888-88888 CC 88"); }
            else { statusItem("NAC", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (opYsf()) {
            TetraYsfReceiver::Snapshot ys = ysfRx.get();
            if (ys.hasCur) { snprintf(b, sizeof(b), "%s %s", ui_text::T(ysfTypeText(ys.cur.fich)), ui_text::T(ys.cur.fich.narrow() ? "narrow" : "wide")); statusItem("Type", live && ys.active ? tc::val() : tc::grey(), b, "888-88888 CC 88"); }
            else { statusItem("Type", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (decoder_mode == 0 && dmoNow) {
            dmo::Status ds = dmoRx.status();
            if (ds.mni) { snprintf(b, sizeof(b), "%03u-%u", ds.mni >> 14, ds.mni & 0x3fff); statusItem("MNI", live ? tc::val() : tc::grey(), b, "888-88888 CC 88"); }
            else { statusItem("MNI", tc::grey(), "--", "888-88888 CC 88"); }
        }
        else if (decoder_mode == 0 && st == 2 && osmotetradecoder.getMcc() != 0) {
            snprintf(b, sizeof(b), "%03d-%d CC %d", osmotetradecoder.getMcc(), osmotetradecoder.getMnc(), osmotetradecoder.getCc());
            statusItem("Cell", live ? tc::val() : tc::grey(), b, "888-88888 CC 88");
        }
        else { statusItem("Cell", tc::grey(), "--", "888-88888 CC 88"); }
        snprintf(b, sizeof(b), "%.4f MHz", mainVfoFreq() / 1e6);
        statusItem(radioStd != 0 ? "Freq." : "DL", tc::val(), b, "8888.8888 MHz", true);
        bool cal = levelCalEff != 0.0f;
        if (m.valid && m.sdrActive) { snprintf(b, sizeof(b), cal ? "%.1f dBm" : "%.1f dBFS", m.levelDbfs + (cal ? levelCalEff : 0.0f)); }
        else { snprintf(b, sizeof(b), "--"); }
        statusItem("Level", m.valid && m.peakDbfs > -3.0f ? tc::bad() : tc::val(), b, cal ? "-188.8 dBm" : "-188.8 dBFS", true);
        if (opM17()) {
            // M17: channel bit errors before FEC, frequency of the transmitter against the
            // VFO (indicative: includes the SDR's own error) and lost frames of the last transmission
            TetraM17Receiver::Snapshot ms = m17Rx.get();
            bool have = ms.hasCur && ms.cur.bitsTotal > 0;
            bool cur = have && ms.active;
            if (have) { snprintf(b, sizeof(b), "%.2f %%", 100.0 * ms.cur.ber()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("BER", cur ? tc::val() : tc::grey(), b, "88.88 %", true);
            if (have) { snprintf(b, sizeof(b), "%+.0f Hz*", ms.cur.meas.valid() ? ms.cur.meas.carrierHz : ms.cur.freqHz()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", cur ? tc::val() : tc::grey(), b, "+88888 Hz*", true);
            int tot = ms.cur.frames + ms.cur.lost;
            if (have && tot > 0) { snprintf(b, sizeof(b), "%.1f %%", 100.0 * ms.cur.lost / tot); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Lost frames", cur ? tc::val() : tc::grey(), b, "188.8 %", true);
        }
        else if (opFm()) {
            // signal to noise, frequency against the VFO (indicative: includes the SDR's own
            // error) and peak deviation of the last transmission
            TetraFmReceiver::Snapshot fs = fmRx.get();
            const bool have = fs.hasCur && fs.cur.blocks > 0;
            const ImVec4 c = have && fs.cur.active ? tc::val() : tc::grey();
            if (have) { snprintf(b, sizeof(b), "%.1f dB", fs.cur.cnrDb); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("C/N", c, b, "88.8 dB", true);
            if (have) { snprintf(b, sizeof(b), "%+.0f Hz*", fs.cur.carrierRef()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", c, b, "+88888 Hz*", true);
            const bool pk = have && fs.cur.peakValid;
            if (pk) { snprintf(b, sizeof(b), "%.0f Hz", fs.cur.devPeak()); } else { snprintf(b, sizeof(b), "--"); }
            const bool over = pk && fs.cur.devPeak() - fs.cur.noisePeakHz > fm::mpfdHz(fs.cur.raster);
            statusItem("Peak deviation", over ? tc::bad() : c, b, "88888 Hz", true);
        }
        else if (opDmr()) {
            // bit errors of the newest transmission; frequency against the VFO (indicative)
            // and deviation of the transmitter measured last
            TetraDmrReceiver::Snapshot ds = dmrRx.get();
            const TetraDmrReceiver::Call* n = ds.newest();
            const bool have = n && n->tx.bitsTotal > 0;
            if (have) { snprintf(b, sizeof(b), "%.2f %%", 100.0 * n->tx.ber()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("BER", have && n->tx.active ? tc::val() : tc::grey(), b, "88.88 %", true);
            const ImVec4 c = ds.active ? tc::val() : tc::grey();
            if (ds.m.valid) { snprintf(b, sizeof(b), "%+.0f Hz*", ds.m.meas.carrierHz); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", c, b, "+88888 Hz*", true);
            if (ds.m.valid) { snprintf(b, sizeof(b), "%.0f Hz", ds.m.meas.devOuter); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Deviation", c, b, "88888 Hz", true);
        }
        else if (opNxdn()) {
            // the current or last transmission; frequency against the VFO (indicative)
            TetraNxdnReceiver::Snapshot ns = nxdnRx.get();
            const ImVec4 c = ns.active ? tc::val() : tc::grey();
            const bool have = ns.hasCur && ns.cur.meas.valid();
            if (ns.hasCur && ns.cur.bitsTotal > 0) { snprintf(b, sizeof(b), "%.2f %%", 100.0 * ns.cur.ber()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("BER", c, b, "88.88 %", true);
            if (have) { snprintf(b, sizeof(b), "%+.0f Hz*", ns.cur.meas.carrierHz); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", c, b, "+88888 Hz*", true);
            if (have) { snprintf(b, sizeof(b), "%.0f Hz", ns.cur.meas.devOuter); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Deviation", c, b, "88888 Hz", true);
        }
        else if (opP25()) {
            // the current or last transmission; frequency against the VFO (indicative)
            TetraP25Receiver::Snapshot ps = p25Rx.get();
            const ImVec4 c = ps.active ? tc::val() : tc::grey();
            const bool have = ps.hasCur && ps.cur.meas.valid();
            if (ps.hasCur && ps.cur.bitsTotal > 0) { snprintf(b, sizeof(b), "%.2f %%", 100.0 * ps.cur.ber()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("BER", c, b, "88.88 %", true);
            if (have) { snprintf(b, sizeof(b), "%+.0f Hz*", ps.cur.meas.carrierHz); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", c, b, "+88888 Hz*", true);
            if (have) { snprintf(b, sizeof(b), "%.0f Hz", ps.cur.meas.devOuter); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Deviation", c, b, "88888 Hz", true);
        }
        else if (opYsf()) {
            // the current or last transmission; frequency against the VFO (indicative)
            TetraYsfReceiver::Snapshot ys = ysfRx.get();
            const ImVec4 c = ys.active ? tc::val() : tc::grey();
            const bool have = ys.hasCur && ys.cur.meas.valid();
            if (ys.hasCur && ys.cur.bitsTotal > 0) { snprintf(b, sizeof(b), "%.2f %%", 100.0 * ys.cur.ber()); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("BER", c, b, "88.88 %", true);
            if (have) { snprintf(b, sizeof(b), "%+.0f Hz*", ys.cur.meas.carrierHz); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Freq. error", c, b, "+88888 Hz*", true);
            if (have) { snprintf(b, sizeof(b), "%.0f Hz", ys.cur.meas.devOuter); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("Deviation", c, b, "88888 Hz", true);
        }
        else {
        if (live && m.symSync) { snprintf(b, sizeof(b), "%.1f dB", m.merDb); } else { snprintf(b, sizeof(b), "--"); }
        statusItem("MER", tc::val(), b, "88.8 dB", true);
        if (!live) { snprintf(b, sizeof(b), "--"); }
        else if (m.absErrValid) { snprintf(b, sizeof(b), "%+.0f Hz", m.absErrHz); }
        else if (m.symSync) { snprintf(b, sizeof(b), "%+.0f Hz*", m.carrierOffsetHz); }
        else { snprintf(b, sizeof(b), "--"); }
        statusItem("Freq. error", tc::val(), b, "+88888 Hz*", true);
        if (decoder_mode == 0) {
            uint32_t ok = 0, fail = 0;
            for (int i = 0; i < 4; i++) { ok += m.crcOk[i]; fail += m.crcFail[i]; }
            if (ok + fail > 0) { snprintf(b, sizeof(b), "%.1f %%", 100.0 * fail / (ok + fail)); } else { snprintf(b, sizeof(b), "--"); }
            statusItem("CRC errors", live ? tc::val() : tc::grey(), b, "188.8 %", true);
        }
        }
        // right: what matters in this mode (GPS and radio are in the top bar, topItems)
        struct RightItem { const char* label; std::string value; ImVec4 col; int click; const char* tip; };
        std::vector<RightItem> items;
        if (instMode == IM_ALIGN) {
            static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
            items.push_back({ "Reference", std::string(alignRef.set ? ui_text::T("set") : ui_text::T("not set")) + " | " + ui_text::T(refs[std::clamp(freqRef, 0, 2)]),
                              freqRef == 0 ? tc::warn() : tc::good(), 0, nullptr });
        }
        else if (instMode == IM_MEASURE && radioStd == 0) {
            double t = playNow();
            if (play.valid && t - play.lastVoice <= PLAY_HANG_S) {
                // talker always as "ISSI call sign" or "ISSI", never a bare 0 (unambiguous)
                std::string tk = play.talker ? issiText(play.talker) : std::string(ui_text::T("talker not signalled"));
                if (play.group && play.individual) { snprintf(b, sizeof(b), "%s  %s -> %s", tsText(play.ts).c_str(), tk.c_str(), issiText(play.group).c_str()); }
                else if (play.group) { snprintf(b, sizeof(b), "%s  %s %u  %s", tsText(play.ts).c_str(), ui_text::T("Group"), play.group, tk.c_str()); }
                else { snprintf(b, sizeof(b), "%s  %s", tsText(play.ts).c_str(), tk.c_str()); }
                items.push_back({ "Playing", b, tc::val(), 0, nullptr });
            }
            else { items.push_back({ "Playing", ui_text::T("nothing"), tc::grey(), 0, nullptr }); }
        }
        if (items.empty()) { return; }
        float gap = ImGui::GetFontSize() * 0.35f, sep = ImGui::GetFontSize() * 1.4f;
        auto itemW = [&](const RightItem& it) { return ImGui::CalcTextSize(ui_text::T(it.label)).x + gap + ImGui::CalcTextSize(it.value.c_str()).x; };
        ImGui::SameLine();
        // narrow window: the items at the front are left out rather than drawn over the values
        float x0 = ImGui::GetCursorPosX() + ImGui::GetFontSize();
        size_t first = 0;
        float rw = 0.0f;
        for (;;) {
            rw = 0.0f;
            for (size_t i = first; i < items.size(); i++) { rw += itemW(items[i]) + (i > first ? sep : 0.0f); }
            if (ImGui::GetWindowContentRegionMax().x - rw >= x0 || first + 1 >= items.size()) { break; }
            first++;
        }
        float x = ImGui::GetWindowContentRegionMax().x - rw;
        if (x < x0) { return; }
        ImGui::SetCursorPosX(x);
        for (size_t i = first; i < items.size(); i++) {
            const RightItem& it = items[i];
            if (i > first) { ImGui::SameLine(0.0f, sep); }
            ImGui::BeginGroup();
            ImGui::TextDisabled("%s", ui_text::T(it.label));
            ImGui::SameLine(0.0f, gap);
            ImGui::TextColored(it.col, "%s", it.value.c_str());
            ImGui::EndGroup();
            if (it.click && ImGui::IsItemHovered()) {
                // clickable: underlined, hand cursor, tooltip with the target
                ImVec2 a = ImGui::GetItemRectMin(), e = ImGui::GetItemRectMax();
                ImGui::GetWindowDrawList()->AddLine(ImVec2(a.x, e.y), e, ImGui::GetColorU32(it.col), 1.0f);
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                ImGui::SetTooltip("%s", ui_text::T(it.tip));
                if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                    if (it.click == 1) { gpsDlgOpen = true; }
                    else if (msgCfg.on) { msgOpen = true; }
                    else { settingsOpen = true; settingsPage = 13; }
                }
            }
        }
    }
    // ---- top bar: GPS receiver and radio, in every mode; a click opens the GPS
    // dialog / the messages (without messenger the settings page of the radio) ----
    // dot: 0 none, 1 steady, 2 pulsing (data flowing); widest: the field keeps this width
    struct TopItem { std::string label, value; ImVec4 col; int click; int dot = 0; std::string widest; };
    std::vector<TopItem> topItems() {
        std::vector<TopItem> v;
        char b[64];
        // SDR: running only when samples really arrive (not just the play state)
        {
            TetraMeasSnapshot m = meas.get();
            bool play = gui::mainWindow.sdrIsRunning();
            double sr = sigpath::iqFrontEnd.getSampleRate();
            double tol = 3.0 * m.inputRateUncPpm + 50.0;
            bool loss = m.inputRate > 0.0 && m.inputRatePpm < -tol;
            bool over = m.valid && m.sdrActive && (m.peakDbfs > -3.0f || (bandRes.valid && bandRes.peakDbfs > -3.0f));
            std::string widest = std::string(ui_text::T("running")) + " 99.99 MS/s";
            if (!play) { v.push_back({ "SDR", ui_text::T("stopped"), tc::grey(), 4, 1, widest }); }
            else if (!(m.valid && m.sdrActive)) { v.push_back({ "SDR", ui_text::T("no data"), tc::bad(), 4, 1, widest }); }
            else if (loss) { v.push_back({ "SDR", ui_text::T("samples lost"), tc::bad(), 4, 2, widest }); }
            else if (over) { v.push_back({ "SDR", ui_text::T("overload"), tc::bad(), 4, 2, widest }); }
            else { snprintf(b, sizeof(b), "%s %.2f MS/s", ui_text::T("running"), sr / 1e6); v.push_back({ "SDR", b, tc::good(), 4, 2, widest }); }
            // running I/Q recording: duration and size; a click stops it (in every mode)
            if (iqRec.recording) { v.push_back({ "REC", std::string(ui_text::T("I/Q")) + "  " + iqRecText(), tc::bad(), 5, 2, std::string(ui_text::T("I/Q")) + "  999:59  9.99 GB" }); }
        }
        // only for hardware that is connected and answers: GPS mouse with NMEA data
        // or the radio as position source; the radio when it answers on the PEI
        PeiState p = pei.get();
        bool peiUp = pei.isRunning() && p.connected;
        if (posRunning()) {
            GpsFix g = posFix();
            bool up = posSource == 1 ? peiUp : g.connected;
            if (up) {
                if (!g.valid) { snprintf(b, sizeof(b), ui_text::T("no fix (%d sat)"), g.sats); v.push_back({ "GPS", b, tc::warn(), 1 }); }
                else { snprintf(b, sizeof(b), ui_text::T("fix, %d sat"), g.sats); v.push_back({ "GPS", b, tc::good(), 1 }); }
            }
        }
        if (peiUp) {
            std::string val = p.registered() ? ui_text::T("registered") : ui_text::T("not registered");
            v.push_back({ ui_text::T("Radio"), val, p.registered() ? tc::good() : tc::bad(), 2 });
            if (msgCfg.on) {
                int n = msgUnreadTotal();
                v.push_back({ ui_text::T("Messages"), std::to_string(n), n > 0 ? tc::warn() : tc::grey(), 3 });
            }
        }
        return v;
    }
    float topItemW(const TopItem& it) {
        float pad = ImGui::GetStyle().FramePadding.x;
        float vw = (std::max)(ImGui::CalcTextSize(it.value.c_str()).x, ImGui::CalcTextSize(it.widest.c_str()).x);
        float dw = it.dot ? ImGui::GetFontSize() * 0.9f : 0.0f;
        return dw + ImGui::CalcTextSize(it.label.c_str()).x + ImGui::GetFontSize() * 0.4f + vw + 2.0f * pad;
    }
    float topItemsWidth() {
        if (!enabled || !instUi) { return 0.0f; }   // the dialogs they open belong to the instrument view
        auto v = topItems();
        float w = 0.0f;
        for (size_t i = 0; i < v.size(); i++) { w += topItemW(v[i]) + (i ? ImGui::GetStyle().ItemSpacing.x : 0.0f); }
        return w;
    }
    // like a button (frame, hover), the value in its state colour
    void drawTopItems() {
        if (!enabled || !instUi) { return; }
        auto v = topItems();
        float h = 32.0f * style::uiScale;
        for (size_t i = 0; i < v.size(); i++) {
            const TopItem& it = v[i];
            if (i) { ImGui::SameLine(); }
            float w = topItemW(it);
            ImVec2 p = ImGui::GetCursorScreenPos();
            bool click = ImGui::InvisibleButton(("##_top_item_" + std::to_string(i) + name).c_str(), ImVec2(w, h));
            bool hov = ImGui::IsItemHovered();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(hov ? ImGuiCol_ButtonHovered : ImGuiCol_Button), ImGui::GetStyle().FrameRounding);
            float ty = p.y + 0.5f * (h - ImGui::GetTextLineHeight());
            float x = p.x + ImGui::GetStyle().FramePadding.x;
            if (it.dot) {
                // pulses once a second while data flows, steady otherwise
                ImVec4 c = it.col;
                if (it.dot == 2) { double ph = std::fmod(ImGui::GetTime(), 1.0); c.w = (float)(0.35 + 0.65 * (0.5 + 0.5 * std::cos(2.0 * 3.14159265 * ph))); }
                float r = ImGui::GetFontSize() * 0.28f;
                dl->AddCircleFilled(ImVec2(x + r, p.y + 0.5f * h), r, ImGui::GetColorU32(c), 16);
                x += ImGui::GetFontSize() * 0.9f;
            }
            dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(ImGuiCol_TextDisabled), it.label.c_str());
            x += ImGui::CalcTextSize(it.label.c_str()).x + ImGui::GetFontSize() * 0.4f;
            dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(it.col), it.value.c_str());
            if (hov) {
                const char* tip = it.click == 1 ? "GPS receiver" : it.click == 3 ? "Messages" : it.click == 4 ? "SDR: running only while samples arrive; red on sample loss or ADC overload. Click: SDR settings" : it.click == 5 ? "I/Q recording running. Click: stop" : "Settings: TETRA radio";
                ImGui::SetTooltip("%s", ui_text::T(tip));
            }
            if (click) {
                if (it.click == 1) { gpsDlgOpen = true; }
                else if (it.click == 3) { msgOpen = true; }
                else if (it.click == 4) { settingsOpen = true; settingsPage = 2; }
                else if (it.click == 5) { if (iqRec.recording) { iqRecToggle(); } }
                else { settingsOpen = true; settingsPage = 13; }
            }
        }
    }
    // unread received messages of all conversations (for the status bar)
    int msgUnreadTotal() {
        uint64_t ver = pei.msgVersion();
        if (ver != msgSeenVer) { msgList = pei.messages(); msgSeenVer = ver; }
        int n = 0;
        for (auto& m : msgList) {
            if (m.out) { continue; }
            auto it = msgRead.find((m.group ? "G" : "I") + m.peer);
            if (it == msgRead.end() || m.id > it->second) { n++; }
        }
        return n;
    }

    // result of the last map export / map image, shown for 15 s in the message line
    const std::string& exportNotice() {
        std::string st = mapExport.busy() ? std::string() : mapExport.status();
        if (st != exportRaw) {
            exportRaw = st;
            exportNoticeT = ImGui::GetTime();
            // short form: what was written, file name only
            auto fileOf = [](const std::string& p) { size_t i = p.find_last_of("/\\"); return i == std::string::npos ? p : p.substr(i + 1); };
            exportOk = st.rfind("Saved ", 0) == 0 || st.rfind("Exported ", 0) == 0;
            if (st.rfind("Saved ", 0) == 0) { exportLast = std::string(ui_text::T("Image saved:")) + " " + fileOf(st.substr(6)); }
            else if (st.rfind("Exported ", 0) == 0 && st.find(".kmz") != std::string::npos) {
                size_t e = st.find(".kmz"), b = st.rfind(": ", e);
                exportLast = std::string(ui_text::T("Map exported:")) + " " + fileOf(st.substr(b + 2, e + 4 - b - 2)) + " (+ .kml, .html)";
            }
            else { exportLast = st; }
        }
        static const std::string empty;
        return (!exportLast.empty() && ImGui::GetTime() - exportNoticeT < 15.0) ? exportLast : empty;
    }

    // ---- message line ----
    void drawMessageBar() {
        const float k = style::uiScale;
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 6.0f * k);
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 2.0f * k);
        TetraMeasSnapshot m = meas.get();
        std::string notice = exportNotice();   // every frame: the 15 s start when the export ends
        const bool dmoOp = opDmo();
        std::string msg;
        ImVec4 col = tc::grey();
        double tol = 3.0 * m.inputRateUncPpm + 50.0;
        if (alarmSt.enabled && alarms.any()) { msg = std::string(ui_text::T("ALARM")) + ": " + alarms.activeText(); col = tc::bad(); }
        else if (float pk = 0.0f; sdrOverload(m, pk)) { msg = ui_text::T("ADC overload - reduce the gain"); col = tc::bad(); }
        else if (m.inputRate > 0.0 && m.inputRatePpm < -tol) { msg = ui_text::T("Samples lost (USB / CPU)"); col = tc::bad(); }
        // M17: no cell; transmissions come and go
        else if (opM17() && !m17Rx.recent(2.0)) { msg = ui_text::T("M17: no transmission on this frequency"); col = tc::grey(); }
        else if (opM17()) { msg = !notice.empty() ? notice : std::string(ui_text::T("M17: receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        else if (opFm() && !fmRx.recent(1.0)) { msg = ui_text::T("FM: no carrier on this frequency"); col = tc::grey(); }
        else if (opFm()) { msg = !notice.empty() ? notice : std::string(ui_text::T("FM: receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        else if (opDmr() && !dmrRx.recent(2.0)) { msg = ui_text::T("DMR (untested): no bursts on this frequency"); col = tc::grey(); }
        else if (opDmr()) { msg = !notice.empty() ? notice : std::string(ui_text::T("DMR (untested): receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        else if (opNxdn() && !nxdnRx.recent(2.0)) { msg = ui_text::T("NXDN (untested): no signal on this frequency"); col = tc::grey(); }
        else if (opNxdn()) { msg = !notice.empty() ? notice : std::string(ui_text::T("NXDN (untested): receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        else if (opP25() && !p25Rx.recent(2.0)) { msg = ui_text::T("P25 (untested): no signal on this frequency"); col = tc::grey(); }
        else if (opP25()) { msg = !notice.empty() ? notice : std::string(ui_text::T("P25 (untested): receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        else if (opYsf() && !ysfRx.recent(2.0)) { msg = ui_text::T("C4FM (untested): no signal on this frequency"); col = tc::grey(); }
        else if (opYsf()) { msg = !notice.empty() ? notice : std::string(ui_text::T("C4FM (untested): receiving")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::good(); }
        // direct mode: no cell expected, the limits of the cell measurements do not apply
        else if (dmoOp && !dmoRx.recent(2.0)) { msg = ui_text::T("Direct mode: no DM bursts on this frequency"); col = tc::warn(); }
        else if (!dmoOp && decoder_mode == 0 && m.valid && m.rxState != 2) { msg = ui_text::T("No cell: the decoder is not locked"); col = tc::warn(); }
        else if ((instMode == IM_MEASURE || instMode == IM_ALIGN) && vfo && std::fabs(vfo->getOffset()) < 15e3) {
            msg = ui_text::T("SDR centre on the channel - move it ~100 kHz away"); col = tc::warn();
        }
        else if (dmoOp) { msg = !notice.empty() ? notice : std::string(ui_text::T("Ready")); col = !notice.empty() ? (exportOk ? tc::good() : tc::warn()) : tc::grey(); }
        else if ((instMode == IM_MEASURE || instMode == IM_ALIGN) && instWorst == ST_OK) { msg = ui_text::T("All measured values within the limits"); col = tc::good(); }
        else if (instMode == IM_MEASURE && instWorst == ST_BAD) { msg = instWorstText; col = tc::bad(); }
        else if (!notice.empty()) { msg = notice; col = exportOk ? tc::good() : tc::warn(); }
        else { msg = ui_text::T("Ready"); }
        ImGui::TextColored(col, "%s", msg.c_str());
        // right: log state and time
        char tb[16];
        time_t now = time(nullptr);
        struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &now);
#else
        localtime_r(&now, &lt);
#endif
        strftime(tb, sizeof(tb), "%H:%M:%S", &lt);
        bool logging = meas.isLogging();
        std::string r = std::string(ui_text::T("Log")) + ": " + ui_text::T(logging ? "running" : "off") + "   " + tb;
        float rw = ImGui::CalcTextSize(r.c_str()).x;
        // just saved: file name and "Open folder" left of the log state (the file
        // name is left out if the line is too short)
        std::string fb = ui_text::L("Open folder", "_msg_fld_" + name);
        float bw = fileNoticeOn ? ImGui::CalcTextSize(ui_text::T("Open folder")).x + 2.0f * ImGui::GetStyle().FramePadding.x : 0.0f;
        float sp = ImGui::GetStyle().ItemSpacing.x;
        float nw = fileNoticeOn ? ImGui::CalcTextSize(fileNoticeText.c_str()).x + sp : 0.0f;
        ImGui::SameLine();
        float x = ImGui::GetWindowContentRegionMax().x - rw - 6.0f * k;
        if (fileNoticeOn) {
            float xb = x - bw - 2.0f * sp;
            bool withText = xb - nw > ImGui::GetCursorPosX();
            if (withText) { ImGui::SetCursorPosX(xb - nw); ImGui::TextColored(tc::good(), "%s", fileNoticeText.c_str()); ImGui::SameLine(); }
            else if (xb > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(xb); }
            if (ImGui::SmallButton(fb.c_str())) { openFolder(fileNoticeFolder); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", fileNoticeFolder.c_str()); }
            ImGui::SameLine();
        }
        if (x > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(x); }
        ImGui::TextColored(logging ? tc::bad() : tc::grey(), "%s", r.c_str());
    }

    // ---- side panel: content + softkey column ----
    // label in the base font next to a value in style::valueFont: centred on the value's line
    void baseTextBesideValue(bool disabled, const char* txt) {
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 0.5f * (style::valueFont->FontSize - style::baseFont->FontSize));
        ImGui::PushFont(style::baseFont);
        if (disabled) { ImGui::TextDisabled("%s", txt); } else { ImGui::TextUnformatted(txt); }
        ImGui::PopFont();
    }
    // softkey column: as wide as the longest softkey text in the current language
    float instSoftW() {
        static const char* keys[] = { "Monitor", "Measure", "Drive test", "Alignment", "Spectrum", "Constellation",
                                      "TX spectrum (ACP)", "Burst (uplink)", "Carriers", "Trends", "Multipath", "Audio quality", "Clear talkers",
                                      "Reset statistics", "Events", "Start CSV log", "Stop CSV log", "Create report", "Open log...",
                                      "Lock cell", "Unlock cell", "Export map", "Map as image", "Load drive...", "Back to live", "Cell site...", "Set reference", "Play anyway", "Cell details", "DMO details", "Calibrate",
                                      "RF / Gain", "Settings", "Limits: mobile station", "Limits: base station" };
        static const char* toggles[] = { "Mute encrypted", "Hide call control", "8 points (pi/4)", "Remove I/Q offset",
                                         "Analysis", "Channel raster", "Overload check", "Ramp spectrum", "Delta to reference", "Hold",
                                         "I/Q recording", "Audio recording" };
        float w = 0.0f;
        for (const char* k : keys) { w = (std::max)(w, ImGui::CalcTextSize(ui_text::T(k)).x); }
        float st = ImGui::GetStyle().ItemSpacing.x + softSwitchW();
        for (const char* k : toggles) { w = (std::max)(w, ImGui::CalcTextSize(ui_text::T(k)).x + st); }
        return w + 2.0f * ImGui::GetStyle().FramePadding.x + 2.0f * ImGui::GetStyle().WindowPadding.x;
    }
    // fixed column widths of the measured values: longest label / value / limit
    // in the current language
    void measColWidths(float& a, float& b, float& c) {
        static const char* labels[] = { "EVM rms / peak", "Error phase / ampl.", "Residual carrier", "I/Q imbalance (IRR)",
                                        "Mod. accuracy 10.1.3", "Freq. error 10.2.2", "UL mod. accuracy", "UL mod. acc. (decisions)",
                                        "Carrier error", "Symbol clock", "UL frequency error", "UL MS vs. BS", "Reference", "Level",
                                        "Raw BER", "CRC errors", "Re-locks with slip", "Bursts/s | sync lost", "Input rate", "Audio drops",
                                        "Modulation", "Frequency and clock", "Reception", "System",
                                        "Mod. accuracy 6.6.1.2", "Mod. acc. (speech)", "Freq. error 7.4", "SNR", "Overdriven", "Not measurable",
                                        "Time mask 6.4.6", "ACP 6.4.3.2.1", "Transients 6.4.3.2.2", "Receiver floor", "Slave sync 7.5",
                                        "Deviation outer 1.5", "Deviation inner 1.5", "Carrier 1.5", "Symbol rate 1.5", "FSK error",
                                        "Raw bit errors", "BER (PRBS9)", "Tone 1.3", "Carrier (tone)", "Symbol rate (tone)",
                                        "Peak deviation 7.4", "Adjacent channel 7.5", "CTCSS deviation 6.2", "DCS deviation 6.2",
                                        "Distortion | SINAD", "Noise in pauses", "Hum below 300 Hz" };
        a = 0.0f;
        for (const char* l : labels) { a = (std::max)(a, ImGui::CalcTextSize(ui_text::T(l)).x); }
        ImGui::PushFont(style::valueFont);
        b = ImGui::CalcTextSize("+1234 Hz | +2.345 ppm").x;   // longest value (value font)
        ImGui::PopFont();
        const char* lims[] = { "-26 dB (5 %)", "10 / 30 %", "±0.2 ppm", ui_text::T("guide"), ui_text::T("indicative"), "-55/-70/-70", "+6 / +3 / -70" };
        c = 0.0f;
        for (const char* l : lims) { c = (std::max)(c, ImGui::CalcTextSize(l).x); }
    }
    // width of the content column: the measured values table or two large value tiles
    float instContentW() {
        const ImGuiStyle& st = ImGui::GetStyle();
        float a, b, c;
        measColWidths(a, b, c);
        float table = a + b + c + ImGui::GetFontSize() + 8.0f * st.CellPadding.x;
        ImGui::PushFont(style::bigFont);
        float big = ImGui::CalcTextSize("-100.0 dBFS").x;
        ImGui::PopFont();
        float tiles = 2.0f * (big + 2.0f * st.WindowPadding.x) + st.ItemSpacing.x;
        return (std::max)(table, tiles) + st.ScrollbarSize + st.ItemSpacing.x;
    }
    // ---- mini trends (Measure, below the measured values): last 10 minutes ----
    std::vector<TetraTrendPoint> miniPts;
    double miniT = 0.0;
    void drawMiniTrends(float w, float plotH = 0.0f) {
        miniH = plotH > 0.0f ? plotH : ImGui::GetFontSize() * 2.2f;
        double t = playNow();
        if (t - miniT > 1.0) { miniT = t; miniPts = meas.trend().copy(time(nullptr) - 600); }
        ImGui::Spacing();
        instHeader(ui_text::T("Trends (10 min)"), w);
        double dl = mainVfoFreq();
        // freq. error: against the SYSINFO frequency (ppb) where known, else the carrier offset
        // values outside what the decoder can lock to are start-up artefacts: left out
        auto fErr = [&](const TetraTrendPoint& p) -> float {
            float v = (!std::isnan(p.ppb) && dl > 1e6) ? (float)(p.ppb * dl * 1e-9) : p.carrierHz;
            return (std::fabs(v) <= 15000.0f) ? v : NAN;
        };
        miniPlot("Level", w, [](const TetraTrendPoint& p) { return p.level > -149.0f ? p.level : NAN; }, (miniPts.empty() || !miniPts.back().calibrated) ? "%.1f dBFS" : "%.1f dBm", 3.0f);
        miniPlot("MER", w, [](const TetraTrendPoint& p) { return p.mer; }, "%.1f dB", 3.0f);
        miniPlot("Freq. error", w, fErr, "%+.0f Hz", 20.0f);
    }
    template <class F>
    void miniPlot(const char* title, float w, F get, const char* fmt, float minSpan) {
        const float k = style::uiScale;
        float lo = INFINITY, hi = -INFINITY, last = NAN;
        for (const auto& p : miniPts) {
            float v = get(p);
            if (std::isnan(v)) { continue; }
            lo = (std::min)(lo, v); hi = (std::max)(hi, v); last = v;
        }
        char vb[48] = "--";
        if (!std::isnan(last)) { snprintf(vb, sizeof(vb), fmt, last); }
        ImGui::TextDisabled("%s", ui_text::T(title));
        ImGui::SameLine();
        ImGui::PushFont(style::valueFont);
        float vw = ImGui::CalcTextSize(vb).x;
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (std::max)(0.0f, ImGui::GetContentRegionAvail().x - vw));
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() - 0.5f * (style::valueFont->FontSize - style::baseFont->FontSize));
        ImGui::TextColored(tc::val(), "%s", vb);
        ImGui::PopFont();
        float h = miniH;
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), ImGui::GetColorU32(ImGuiCol_FrameBg), 2.0f);
        dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), ImGui::GetColorU32(ImGuiCol_Border), 2.0f);
        if (lo <= hi && miniPts.size() > 1) {
            if (hi - lo < minSpan) { float c = 0.5f * (hi + lo); lo = c - 0.5f * minSpan; hi = c + 0.5f * minSpan; }
            time_t t1 = time(nullptr), t0 = t1 - 600;
            auto X = [&](time_t t) { return p0.x + 2.0f + (float)(t - t0) / 600.0f * (w - 4.0f); };
            auto Y = [&](float v) { return p0.y + h - 3.0f - (v - lo) / (hi - lo) * (h - 6.0f); };
            ImU32 col = ImGui::GetColorU32(ImGuiCol_PlotLines);
            bool have = false;
            ImVec2 prev;
            for (const auto& p : miniPts) {
                float v = get(p);
                if (std::isnan(v)) { have = false; continue; }
                ImVec2 pt(X(p.t), Y(v));
                if (have) { dl->AddLine(prev, pt, col, 1.2f * k); }
                prev = pt;
                have = true;
            }
            char rb[48];
            snprintf(rb, sizeof(rb), fmt, hi);
            dl->AddText(ImVec2(p0.x + 4.0f, p0.y + 1.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled), rb);
            snprintf(rb, sizeof(rb), fmt, lo);
            dl->AddText(ImVec2(p0.x + 4.0f, p0.y + h - ImGui::GetFontSize() - 1.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled), rb);
        }
        ImGui::Dummy(ImVec2(w, h));
    }

    // ---- last results of the analyses (they run only in their own view) ----
    void drawLastResults(float w) {
        ImGui::Spacing();
        instHeader(ui_text::T("Last analysis results"), w);
        if (!ImGui::BeginTable(CONCAT("##_inst_lastres_", name), 2, ImGuiTableFlags_SizingFixedFit)) { return; }
        auto row = [&](const char* l) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); ImGui::TextDisabled("%s", ui_text::T(l)); ImGui::TableSetColumnIndex(1); };
        TxAnalysisResult r = txa.get();
        row("ACP (±25 kHz)");
        if (r.valid) {
            int sd = r.acpDbc[2] >= r.acpDbc[3] ? 2 : 3;
            bool lim = r.acpDbc[sd] - r.acpFloorDbc[sd] < 3.0;
            ImGui::TextColored(lim ? tc::grey() : (r.acpDbc[sd] <= txaEffLimit(0) ? tc::good() : tc::bad()), "%.1f dBc%s", r.acpDbc[sd], lim ? " *" : "");
            if (lim && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("receiver limited")); }
            row("Occupied BW");
            ImGui::TextColored(tc::val(), "%.2f kHz", r.obwHz / 1000.0);
        }
        else { ImGui::TextDisabled("%s", ui_text::T("not measured yet")); }
        TetraBurstResult br = burstAn.get();
        row("Burst length / ramps");
        if (br.state == 2 && !std::isnan(br.lengthSym)) {
            ImGui::TextColored(tc::val(), "%.1f sym  %.1f / %.1f sym", br.lengthSym, br.riseSym, br.fallSym);
        }
        else { ImGui::TextDisabled("%s", ui_text::T("not measured yet")); }
        TetraChannelResult mr = chanAn.get();
        row("Strongest echo");
        if (mr.valid && !std::isnan(mr.mp.echoDelayUs)) { ImGui::TextColored(tc::warn(), "%+.0f us  %.1f dB", mr.mp.echoDelayUs, mr.mp.echoLevelDb); }
        else if (mr.valid) { ImGui::TextColored(tc::good(), "%s", ui_text::T("none")); }
        else { ImGui::TextDisabled("%s", ui_text::T("not measured yet")); }
        ImGui::EndTable();
    }

    // Measure: the table of measured values has priority; the mini trends take
    // the height that is left (plots between 1.4 and 2.2 lines), then the last
    // analysis results. What does not fit is left out (trends are also a view of
    // their own), so the column never scrolls. Heights of the parts without the
    // plots come from the previous frame.
    void drawMeasureSide(float w) {
        // TETRA DMO: the measured values of the cell do not apply; the DM channel and
        // the DMO transmitter measurements of EN 300 396-2 instead
        if (opDmo()) { drawDmoCompact(w); ImGui::Spacing(); drawDmoMeasTable(w); return; }
        if (opM17()) { drawM17Compact(w, true); ImGui::Spacing(); drawM17MeasTable(w); return; }
        if (opFm()) { drawFmCompact(w, true); ImGui::Spacing(); drawFmMeasTable(w); return; }
        if (opDmr()) { drawDmrCompact(w, true); ImGui::Spacing(); drawDmrMeasTable(w); return; }
        if (opYsf()) { drawYsfCompact(w, true); ImGui::Spacing(); drawYsfMeasTable(w); return; }
        if (opP25()) { drawP25Compact(w, true); ImGui::Spacing(); drawP25MeasTable(w); return; }
        if (opNxdn()) { drawNxdnCompact(w, true); ImGui::Spacing(); drawNxdnMeasTable(w); return; }
        // the two lines with the standard below the table only when they fit
        drawMeasTable(w, measTableH <= 0.0f || measTableH + measNotesH <= ImGui::GetContentRegionAvail().y);
        float avail = ImGui::GetContentRegionAvail().y;
        float fs = ImGui::GetFontSize();
        float hMax = fs * 2.2f, hMin = fs * 1.4f;
        bool showRes = miniFixedH <= 0.0f || avail >= miniFixedH + 3.0f * hMin + lastResH;
        float left = avail - (showRes ? lastResH : 0.0f);
        bool showTrends = miniFixedH <= 0.0f || left >= miniFixedH + 3.0f * hMin;
        if (showTrends) {
            float ph = miniFixedH > 0.0f ? std::clamp((left - miniFixedH) / 3.0f, hMin, hMax) : hMax;
            float y0 = ImGui::GetCursorPosY();
            drawMiniTrends(w, ph);
            miniFixedH = ImGui::GetCursorPosY() - y0 - 3.0f * ph;
        }
        if (showRes) {
            float y0 = ImGui::GetCursorPosY();
            drawLastResults(w);
            lastResH = ImGui::GetCursorPosY() - y0;
        }
    }

    // height of the plot of a view in the main view: what is left of the main
    // view after the other parts of the view (their height from the previous
    // frame), between minH and maxGrow x nominal; so the view fills the main view
    // without scrolling
    float mainFlex(float minH, float nominal, float maxGrow) {
        float rest = mainFlexRest[std::clamp(instView, 0, (int)IV_COUNT - 1)];
        float h = rest > 0.0f ? std::clamp(mainFlexAvail - rest - ImGui::GetStyle().ItemSpacing.y, minH, nominal * maxGrow) : nominal;
        mainFlexUsed += h;
        return h;
    }

    // content column (far left): what belongs to the mode
    void drawInstContent() {
        ImGui::BeginChild(CONCAT("##_inst_content_", name), ImVec2(0, 0), false);
        float w = ImGui::GetContentRegionAvail().x;
        switch (instMode) {
        case IM_MONITOR: drawInstMonitorSide(w); break;
        case IM_MEASURE: drawMeasureSide(w); break;
        case IM_DRIVE: drawInstDriveSide(w); break;
        case IM_ALIGN: drawAlignSide(w); break;
        default: break;
        }
        touch::dragScroll();
        ImGui::EndChild();
    }
    void drawInstSide() {
        // texts of the on/off switches in the user's language (also in the views)
        tw::toggleOffText() = ui_text::T("Off");
        tw::toggleOnText() = ui_text::T("On");
        // windows whose content does not fit (would scroll) in the last frame: the
        // instrument view has none (checked by the headless test, "inst state")
        {
            std::string ov;
            for (ImGuiWindow* win : ImGui::GetCurrentContext()->Windows) {
                if (!win->WasActive || win->Hidden) { continue; }
                if (win->ScrollMax.x > 0.5f || win->ScrollMax.y > 0.5f) {
                    std::string n = win->Name;
                    size_t h = n.find("###");
                    if (h != std::string::npos) { n = n.substr(0, h); }
                    for (auto& c : n) { if (c == '"' || c == '\\' || (unsigned char)c < 0x20) { c = '_'; } }
                    char b[64];
                    snprintf(b, sizeof(b), " %.0fx%.0f", win->ScrollMax.x, win->ScrollMax.y);
                    ov += (ov.empty() ? "" : "; ") + n + b;
                }
            }
            std::lock_guard<std::mutex> lck(overflowMtx);
            overflowList = ov;
        }
        ImGui::BeginChild(CONCAT("##_inst_soft_", name), ImVec2(0, 0), true);
        drawSoftkeys();
        ImGui::EndChild();
        drawSettingsDialog();
        drawGpsDialog();
        drawSiteDialog();
        drawMapsDialog();
        drawRfWindow();
        drawMsgWindow();
        drawAtConsoleWindow();
        msgTick();
    }

    // on: -1 plain key, 0/1 toggle: an "Off | On" switch at the right end of the
    // key like the switches of the dialogs (stateText false: no switch, 1 =
    // filled, for the selected mode, view or page)
    bool softkey(const char* label, const std::string& id, int on = -1, const char* right = nullptr, bool stateText = true) {
        softCount++;
        if (softDry) { return false; }
        float w = ImGui::GetContentRegionAvail().x;
        float h = softH;
        bool sw = on >= 0 && stateText;
        ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
        if (on == 1 && !sw) { ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive)); }
        std::string txt = std::string(ui_text::T(label));
        if (right) { txt += std::string("  ") + right; }
        bool r = ImGui::Button((txt + "###_sk_" + id + name).c_str(), ImVec2(w, h));
        if (on == 1 && !sw) { ImGui::PopStyleColor(); }
        ImGui::PopStyleVar();
        if (sw) { softSwitch(on == 1); }
        return r;
    }
    // width of the switch of a softkey ("Off | On", both cells as wide as the wider text)
    float softSwitchW() const {
        float cw = (std::max)(ImGui::CalcTextSize(tw::toggleOffText()).x, ImGui::CalcTextSize(tw::toggleOnText()).x) + ImGui::GetStyle().FramePadding.x;
        return 2.0f * cw + 1.0f;
    }
    // switch drawn into the right end of the key before
    void softSwitch(bool on) {
        ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        const ImGuiStyle& st = ImGui::GetStyle();
        float cw = 0.5f * (softSwitchW() - 1.0f);
        float ch = (std::min)(b.y - a.y - 2.0f * st.FramePadding.y * 0.5f, ImGui::GetTextLineHeight() + st.FramePadding.y);
        float x0 = b.x - st.FramePadding.x - 2.0f * cw - 1.0f;
        float y0 = 0.5f * (a.y + b.y - ch);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        bool dis = (ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0;
        for (int k = 0; k < 2; k++) {
            bool sel = (k == 1) == on;
            ImVec2 p0(x0 + k * (cw + 1.0f), y0), p1(p0.x + cw, y0 + ch);
            dl->AddRectFilled(p0, p1, ImGui::GetColorU32(sel ? ImGuiCol_ButtonActive : ImGuiCol_FrameBg, dis ? 0.5f : 1.0f), 2.0f);
            const char* t = k ? tw::toggleOnText() : tw::toggleOffText();
            ImVec2 ts = ImGui::CalcTextSize(t);
            dl->AddText(ImVec2(p0.x + 0.5f * (cw - ts.x), p0.y + 0.5f * (ch - ts.y)), ImGui::GetColorU32(sel && !dis ? ImGuiCol_Text : ImGuiCol_TextDisabled), t);
        }
    }
    // tooltip of the key before (also when it is disabled): why it cannot be used now
    void softTip(const char* why) {
        if (softDry) { return; }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) { ImGui::SetTooltip("%s", ui_text::T(why)); }
    }
    void softGroup(const char* txt) {
        softGroups++;
        if (softDry) { return; }
        ImGui::Spacing();
        ImGui::TextDisabled("%s", ui_text::T(txt));
    }

    void instStartLog() {
        std::string err;
        if (!meas.startLog(logFolder.expandString(logFolder.path), err)) {
            logError = err;
            meas.addEvent("CSV log: " + err);
            return;
        }
        logError.clear();
        std::string lp = meas.getLogPath();
        if (carrierMon.count() > 0 && lp.size() > 4) { carrierMon.startLog(lp.substr(0, lp.size() - 4) + "_carriers.csv", levelCalEff); }
    }
    void instStopLog() {
        voiceRecStop();
        meas.stopLog();
        carrierMon.stopLog();
    }
    void instReport() {
        reportPath = makeReport();
        if (!reportPath.empty() && reportPath[0] != '!') { opener.open(reportPath); setFileNotice("Report created:", reportPath); }
        else if (!reportPath.empty()) { meas.addEvent(reportPath.substr(1)); }
    }

    // Key height: one height for every mode, view and operating mode, so that
    // no key changes its size when the mode or view changes. The tallest column
    // of all of them (dry runs that only count keys and group headings) must fit
    // without scrolling: full height (34 px) when it does, otherwise lower down
    // to the normal frame height. If even that is not enough, the views of
    // Measure collapse into one key with a selection list (compact), like a
    // submenu of an instrument. Recording and setup are fixed groups at the
    // bottom of the column in every mode.
    float softGroupH() const { return ImGui::GetStyle().ItemSpacing.y * 2.0f + ImGui::GetTextLineHeight(); }
    // order of the modes and views on the keys (the numbers in the config stay the same)
    static constexpr int instModeOrder[IM_COUNT] = { IM_MONITOR, IM_MEASURE, IM_ALIGN, IM_DRIVE };
    static constexpr int instViewOrder[IV_COUNT] = { IV_SPECTRUM, IV_CARR, IV_CONST, IV_TXA, IV_BURST, IV_MP, IV_AUDIO, IV_TREND, IV_M17MOD, IV_DMR, IV_M17MAP, IV_FM };
    void drawSoftkeys() {
        const float hMax = (std::max)(ImGui::GetFrameHeight() * 1.45f, 34.0f * style::uiScale);
        const float hMin = ImGui::GetFrameHeight();
        const float sp = ImGui::GetStyle().ItemSpacing.y;
        if (decoder_mode != 0 && instPage == 1) { instPage = 0; }   // no cell data without the built-in decoder
        // a mode or view the operating mode does not offer: back to Monitor / Spectrum (not saved)
        // dmoOp: no cell (TETRA DMO, M17, FM, DMR, C4FM, P25 or NXDN): the keys of the cell are left out
        const int op = opNow();
        const bool dmoOp = op != 0;
        if (!modeOffered(instMode)) { instMode = IM_MONITOR; instPage = 0; }
        if (!viewOffered(instView)) { instView = IV_SPECTRUM; }
        if (dmoOp && instPage == 2) { instPage = 0; }
        // tallest column of all modes and views of all operating modes, with the full list of views and compact
        float avail = ImGui::GetContentRegionAvail().y;
        float hFull = hMax, hCompact = hMax;
        {
            const int sMode = instMode, sView = instView, sPage = instPage;
            const bool sCompact = softCompact;
            instPage = 0;
            softDry = true;
            for (int d = 0; d < OP_COUNT; d++) {
                for (int m = 0; m < IM_COUNT; m++) {
                    if (!modeOffered(m, d)) { continue; }
                    for (int v = 0; v < IV_COUNT; v++) {
                        if (!viewOffered(v, d) || (m != IM_MEASURE && v != IV_SPECTRUM)) { continue; }
                        for (int c = 0; c < 2; c++) {
                            softCompact = c == 1;
                            softCount = 0;
                            softGroups = 0;
                            softColumn(m, v, d);
                            softBottom(m, d != 0);
                            float h = (avail - softGroups * softGroupH()) / (std::max)(softCount, 1) - sp;
                            if (c == 0) { hFull = (std::min)(hFull, h); }
                            else { hCompact = (std::min)(hCompact, h); }
                        }
                    }
                }
            }
            softDry = false;
            instMode = sMode;
            instView = sView;
            instPage = sPage;
            softCompact = sCompact;
        }
        softCompact = hFull < hMin;
        // compact and still short (Burst view at 700 px): keys a little lower
        // than the normal frame height rather than a scrolling column
        float hFloor = softCompact ? ImGui::GetTextLineHeight() + 2.0f * style::uiScale : hMin;
        softH = std::clamp(softCompact ? hCompact : hFull, (std::min)(hFloor, hMin), hMax);
        softCount = 0;
        softGroups = 0;
        softColumn(instMode, instView, op);
        // fixed groups at the bottom of the column: their height from a dry run
        int n0 = softCount, g0 = softGroups;
        softDry = true;
        softBottom(instMode, dmoOp);
        softDry = false;
        int nb = softCount - n0, gb = softGroups - g0;
        softCount = n0;
        softGroups = g0;
        float y = ImGui::GetWindowContentRegionMax().y - gb * softGroupH() - nb * (softH + sp) + sp;
        if (y > ImGui::GetCursorPosY()) { ImGui::SetCursorPosY(y); }
        softBottom(instMode, dmoOp);
    }
    // key of a page of the main area (cell / DMO details, events): a second click goes back to the view
    void softPageKey(const char* label, const char* id, int page) {
        if (softkey(label, id, instPage == page ? 1 : 0, nullptr, false)) { instPage = instPage == page ? 0 : page; }
    }
    // disabled keys with a tooltip that says why (nothing in dry runs)
    void softDisBegin(bool d) { if (d && !softDry) { style::beginDisabled(); } }
    void softDisEnd(bool d, const char* why) { if (d && !softDry) { style::endDisabled(); softTip(why); } }
    // upper part of the column: mode, then the groups of the mode (and view)
    void softColumn(int m, int v, int op) {
        // dmo: no cell (TETRA DMO, M17, FM, DMR, C4FM, P25 or NXDN), the keys of the cell are left out
        const bool dmo = op != 0;
        const char* detKey = op == 7 ? "NXDN transmissions" : op == 6 ? "P25 transmissions" : op == 5 ? "C4FM transmissions" : op == 4 ? "DMR transmissions" : op == 3 ? "FM transmissions" : op == 2 ? "M17 transmissions" : dmo ? "DMO details" : "Cell details";
        softGroup("MODE");
        for (int k = 0; k < IM_COUNT; k++) {
            int i = instModeOrder[k];
            if (!modeOffered(i, op)) { continue; }
            if (softkey(instModeName(i), std::string("mode") + std::to_string(i), m == i ? 1 : 0, nullptr, false)) { setInstMode(i); }
        }
        switch (m) {
        case IM_MONITOR:
            // DMO: encrypted calls are never played (DM-MAC), no call control of a cell
            if (!dmo) {
                softGroup("PLAYBACK");
                if (softkey("Mute encrypted", "muteenc", listenMuteEnc ? 1 : 0)) { listenMuteEnc = !listenMuteEnc; saveListen(); }
                if (listenUnknownMask && softkey("Play anyway", "playany")) { listenPlayAnyway(); }
                if (stationsOn && decoder_mode == 0) {
                    if (softkey("Hide call control", "hidecc", trafficHideControl ? 1 : 0)) { trafficHideControl = !trafficHideControl; }
                }
            }
            if (decoder_mode == 0) {
                softGroup("DISPLAY");
                softPageKey(detKey, "celldet", 1);
                if (!dmo) { softPageKey("Events", "events", 2); }
            }
            break;
        case IM_MEASURE:
            // views and the pages of the main area (cell / DMO details, events) in one group
            softGroup("VIEW");
            if (softCompact) {
                const char* cur = instPage == 1 ? detKey : instPage == 2 ? "Events" : instViewName(v);
                std::string lbl = std::string(ui_text::T("View:")) + " " + ui_text::T(cur) + "  >";
                if (softkey(lbl.c_str(), "viewsel", -1, nullptr, false) && !softDry) { ImGui::OpenPopup(CONCAT("##_sk_viewsel_pop_", name)); }
                if (!softDry) {
                    ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y));
                    if (ImGui::BeginPopup(CONCAT("##_sk_viewsel_pop_", name))) {
                        for (int k = 0; k < IV_COUNT; k++) {
                            int i = instViewOrder[k];
                            if (!viewOffered(i, op)) { continue; }
                            if (ImGui::Selectable(ui_text::T(instViewName(i)), v == i && instPage == 0)) { instView = i; instPage = 0; saveInstConfig(); }
                        }
                        if (decoder_mode == 0) {
                            ImGui::Separator();
                            if (ImGui::Selectable(ui_text::T(detKey), instPage == 1)) { instPage = 1; }
                            if (!dmo && ImGui::Selectable(ui_text::T("Events"), instPage == 2)) { instPage = 2; }
                        }
                        ImGui::EndPopup();
                    }
                }
            }
            else {
                for (int k = 0; k < IV_COUNT; k++) {
                    int i = instViewOrder[k];
                    if (!viewOffered(i, op)) { continue; }
                    if (softkey(instViewName(i), std::string("view") + std::to_string(i), (v == i && instPage == 0) ? 1 : 0, nullptr, false)) { instView = i; instPage = 0; saveInstConfig(); }
                }
                if (decoder_mode == 0) {
                    softPageKey(detKey, "celldet", 1);
                    if (!dmo) { softPageKey("Events", "events", 2); }
                }
            }
            // calibration wizard: its own keys instead of those of the measurement
            if (!softDry && v == IV_AUDIO && instPage == 0 && aqWiz.active()) { aqWizSoftkeys(); break; }
            {
                int c0 = softCount;
                softGroup("MEASUREMENT");
                // statistics of the cell (TMO), of the DM channel (DMO) or of the M17 / FM transmissions
                if (softkey("Reset statistics", "reset")) { if (op == 7) { nxdnRx.clear(); } else if (op == 6) { p25Rx.clear(); } else if (op == 5) { ysfRx.clear(); } else if (op == 4) { dmrRx.clear(); } else if (op == 3) { fmRx.clear(); } else if (op == 2) { m17Rx.clear(); } else if (dmo) { dmoRx.clearMeasurements(); } else { meas.resetTotals(); } }
                switch (v) {
                case IV_CONST:
                    if (softkey("8 points (pi/4)", "c8", constellation8 ? 1 : 0)) { constellation8 = !constellation8; config.acquire(); config.conf[name]["constellation8"] = constellation8; config.release(true); }
                    if (softkey("Remove I/Q offset", "iqoff", compOriginOffset ? 1 : 0)) {
                        compOriginOffset = !compOriginOffset;
                        config.acquire();
                        config.conf[name]["compOriginOffset"] = compOriginOffset;
                        config.release(true);
                    }
                    break;
                case IV_TXA:
                    if (softkey("Analysis", "txarun", txaRun ? 1 : 0)) { txaRun = !txaRun; saveTxaConfig(); }
                    if (softkey("Channel raster", "raster", chanRaster ? 1 : 0)) {
                        chanRaster = !chanRaster;
                        config.acquire();
                        config.conf[name]["chanRaster"] = chanRaster;
                        config.release(true);
                    }
                    break;
                case IV_BURST:
                    if (softkey("Analysis", "burstrun", burstRun ? 1 : 0)) { burstRun = !burstRun; saveBurstConfig(); }
                    if (softkey("Overload check", "ovl", burstSt.overloadCheck ? 1 : 0)) { burstSt.overloadCheck = !burstSt.overloadCheck; burstAn.reset(); saveBurstConfig(); }
                    if (softkey("Ramp spectrum", "ramp", burstSt.transients ? 1 : 0)) { burstSt.transients = !burstSt.transients; burstAn.reset(); saveBurstConfig(); }
                    break;
                case IV_MP:
                    if (softkey("Analysis", "mprun", mpRun ? 1 : 0)) { mpRun = !mpRun; saveMpConfig(); }
                    break;
                case IV_TREND:
                    if (softkey("Open log...", "openlog")) { trendFile.openDialog(); }
                    break;
                case IV_AUDIO:
                    if (softkey("Clear talkers", "aqclear")) { aqLive.resetAll(); }
                    if (softkey("Calibrate", "aqcal")) { aqWizOpen(); }
                    // room for the keys of the calibration wizard (at most four)
                    if (softDry) { softCount = (std::max)(softCount, c0 + 4); }
                    break;
                case IV_M17MAP:
                    if (softkey("Fit map", "m17fit")) { m17Map.requestFit(); }
                    break;
                case IV_FM:
                    if (softkey("25 kHz raster", "fmraster", fmRaster == 1 ? 1 : 0)) { fmRaster = fmRaster == 1 ? 0 : 1; saveFmConfig(); }
                    if (softkey("Standard test tone", "fmstd", fmStdTone ? 1 : 0)) { fmStdTone = !fmStdTone; saveFmConfig(); }
                    softTip(fmStdToneTip);
                    break;
                default: break;
                }
            }
            break;
        case IM_DRIVE: {
            // CELL: lock (live only) and the site of the cell for the map
            softGroup("CELL");
            if (!driveLoaded) {
                TetraMeasurements::CellLock lock = meas.getCellLock();
                bool decLocked = osmotetradecoder.getRxState() == 2 && osmotetradecoder.getMcc() != 0;
                if (lock.active) {
                    if (softkey("Unlock cell", "lock")) { lock.active = false; meas.setCellLock(lock); }
                }
                else {
                    softDisBegin(!decLocked);
                    if (softkey("Lock cell", "lock")) {
                        lock.active = true;
                        lock.mcc = osmotetradecoder.getMcc();
                        lock.mnc = osmotetradecoder.getMnc();
                        lock.cc = osmotetradecoder.getCc();
                        lock.dlFreq = osmotetradecoder.getDlFreq();
                        meas.setCellLock(lock);
                    }
                    softDisEnd(!decLocked, "only when the decoder is locked to a cell");
                }
            }
            if (softkey("Cell site...", "sitedlg")) { siteDlgOpen = true; }
            // EVALUATION: loaded drives and the map
            softGroup("EVALUATION");
            if (driveLoaded) {
                if (softkey("Back to live", "live")) { closeDrive(); }
            }
            if (softkey("Load drive...", "loaddrive")) { driveFile.openDialog(); }
            std::string logPath = driveLoaded ? driveLoadedPath : meas.getLogPath();
            bool busy = mapExport.busy();
            bool canExport = !logPath.empty() && !busy;
            softDisBegin(!canExport);
            if (softkey("Export map", "map")) {
                startMapExport(logPath);
            }
            softDisEnd(!canExport, busy ? "while a map export is running" : "only with a CSV log or a loaded drive");
            softDisBegin(busy);
            if (softkey("Map as image", "mapimg")) { saveMapImage(); }
            softDisEnd(busy, "while a map export is running");
            break;
        }
        case IM_ALIGN:
            softGroup("ALIGNMENT");
            if (softkey("Set reference", "ref", -1)) { alignSetReference(); }
            if (softkey("Delta to reference", "delta", alignDelta ? 1 : 0)) { alignDelta = !alignDelta; }
            if (softkey("Hold", "hold", alignHold ? 1 : 0)) { alignHold = !alignHold; if (alignHold) { alignHoldSnap = meas.get(); } }
            if (softkey(alignMs ? "Limits: mobile station" : "Limits: base station", "lim")) { alignMs = !alignMs; saveInstConfig(); }
            break;
        default: break;
        }
    }
    // lower part of the column, the same in every mode: RECORDING (they run in
    // every mode, so they can be stopped in every mode) and SETUP
    void softBottom(int m, bool dmo) {
        softGroup("RECORDING");
        bool logging = meas.isLogging();
        // a loaded drive: a running log can be stopped, a new one not started
        bool noStart = m == IM_DRIVE && driveLoaded && !logging;
        softDisBegin(noStart);
        if (softkey(logging ? "Stop CSV log" : "Start CSV log", "log")) { if (logging) { instStopLog(); } else { instStartLog(); } }
        softDisEnd(noStart, "not while a drive is loaded");
        if (m == IM_DRIVE) {
            bool noVoice = driveLoaded && !voiceRecOn;
            std::string vt = softDry ? std::string() : voiceRecText();
            softDisBegin(noVoice);
            if (softkey("Audio recording", "voicerec", voiceRecOn ? 1 : 0, vt.empty() ? nullptr : vt.c_str())) { voiceRecOn = !voiceRecOn; saveVoiceRec(); }
            softDisEnd(noVoice, "not while a drive is loaded");
        }
        {
            std::string rt = softDry ? std::string() : iqRecText();
            if (softkey("I/Q recording", "iqrec", iqRec.recording ? 1 : 0, rt.empty() ? nullptr : rt.c_str())) { iqRecToggle(); }
        }
        // the report is that of the cell (TMO)
        if (!dmo && softkey("Create report", "report")) { instReport(); }
        softGroup("SETUP");
        if (softkey("RF / Gain", "rf", rfOpen ? 1 : 0, nullptr, false)) { rfOpen = !rfOpen; }
        if (softkey("Settings", "settings")) { settingsOpen = true; }
    }

    // ---- content of the side panel per mode ----
    void drawInstMonitorSide(float w) {
        instHeader(ui_text::T("Audio"), w);
        tw::Text("%s:", ui_text::T("Audio"));
        ImGui::SameLine();
        // width without the 2 px frame on both sides of the mute button (no sideways overflow)
        sigpath::sinkManager.showVolumeSlider(name, "##_inst_vol_", w - ImGui::GetCursorPosX() - 2.0f * 2.0f, 0, 2, false);
        // M17: one transmission at a time, no choice of what is played
        if (opM17()) {
            TetraM17Receiver::Snapshot ms = m17Rx.get();
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            if (ms.active && ms.cur.playable && ms.cur.lsfValid) {
                std::string pl = m17::decodeAddress(ms.cur.lsf.src) + " -> " + m17::decodeAddress(ms.cur.lsf.dst);
                ImGui::TextColored(tc::good(), "%s", pl.c_str());
            }
            else if (ms.active && ms.cur.lsfValid && !ms.cur.playable) { ImGui::TextColored(tc::warn(), "%s", ui_text::T("not played (no speech or encrypted)")); }
            else { ImGui::TextDisabled("-"); }
        }
        else if (opFm()) {
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            if (fmVoice && fmRx.get().cur.active) { ImGui::TextColored(tc::good(), "%s", ui_text::T("FM speech")); }
            else { ImGui::TextDisabled("%s", fmVoice ? "-" : ui_text::T("off")); }
        }
        else if (opDmr()) {
            TetraDmrReceiver::Snapshot ds = dmrRx.get();
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            const TetraDmrReceiver::Call* pc = nullptr;
            for (const auto& c : ds.call) { if (c.valid && ds.playing && c.tx.id == ds.playing) { pc = &c; } }
            const TetraDmrReceiver::Call* n = ds.newest();
            if (pc) { ImGui::TextColored(tc::good(), "%s", dmrWhoText(pc->tx).c_str()); }
            else if (n && n->tx.active && n->tx.encrypted) { ImGui::TextColored(tc::warn(), "%s", ui_text::T("not played (no speech or encrypted)")); }
            else { ImGui::TextDisabled("%s", dmrVoice ? "-" : ui_text::T("off")); }
        }
        else if (opNxdn()) {
            TetraNxdnReceiver::Snapshot ns = nxdnRx.get();
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            if (ns.playing) { ImGui::TextColored(tc::good(), "%s", nxdnWhoText(ns.cur).c_str()); }
            else if (nxdnVoice && ns.active && ns.cur.encrypted()) { ImGui::TextColored(tc::warn(), "%s", ui_text::T("not played (no speech or encrypted)")); }
            else { ImGui::TextDisabled("%s", nxdnVoice ? "-" : ui_text::T("off")); }
        }
        else if (opP25()) {
            TetraP25Receiver::Snapshot ps = p25Rx.get();
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            if (ps.playing) { ImGui::TextColored(tc::good(), "%s", p25WhoText(ps.cur).c_str()); }
            else if (p25Voice && ps.active && ps.cur.encrypted()) { ImGui::TextColored(tc::warn(), "%s", ui_text::T("not played (no speech or encrypted)")); }
            else { ImGui::TextDisabled("%s", p25Voice ? "-" : ui_text::T("off")); }
        }
        else if (opYsf()) {
            TetraYsfReceiver::Snapshot ys = ysfRx.get();
            tw::Text("%s", ui_text::T("Playing:"));
            ImGui::SameLine();
            if (ys.playing) { ImGui::TextColored(tc::good(), "%s", ysfWhoText(ys.cur).c_str()); }
            else { ImGui::TextDisabled("%s", ysfVoice ? "-" : ui_text::T("off")); }
        }
        else { drawListen(w); }
        ImGui::Spacing();
        if (opNxdn()) {
            instHeader("NXDN", w, ui_text::T("untested"));
            drawNxdnCompact(w);
        }
        else if (opP25()) {
            instHeader("P25", w, ui_text::T("untested"));
            drawP25Compact(w);
        }
        else if (opYsf()) {
            instHeader("C4FM", w, ui_text::T("untested"));
            drawYsfCompact(w);
        }
        else if (opDmr()) {
            instHeader("DMR", w, ui_text::T("untested"));
            drawDmrCompact(w);
        }
        else if (opFm()) {
            instHeader("FM", w);
            drawFmCompact(w);
        }
        else if (opM17()) {
            instHeader("M17", w);
            drawM17Compact(w);
        }
        else if (decoder_mode == 0 && dmoShown()) {
            instHeader(ui_text::T("Direct mode (DMO)"), w);
            drawDmoCompact(w);
        }
        else if (decoder_mode == 0) {
            instHeader(ui_text::T("Cell (compact)"), w, ui_text::T("Cell details"));
            drawCellCompact(w);
        }
    }

    // ---------------- M17 ----------------
    // standard on the VFO frequency; on the decoder pages of TETRA, M17, FM, DMR, C4FM, P25 and NXDN (also the key of the status bar)
    void drawRadioStdSelector() {
        instHeader(ui_text::T("Standard"), ImGui::GetContentRegionAvail().x);
        static const char* stips[7] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr };
        stips[0] = ui_text::T("TETRA (EN 300 392 / EN 300 396): cell and direct mode.");
        stips[1] = ui_text::T("M17 (M17 Protocol Specification 2.2.0): 4FSK voice and data, Codec 2.");
        stips[2] = ui_text::T("FM (EN 300 086, TS 103 236): analogue voice with CTCSS / DCS.");
        stips[3] = ui_text::T("DMR (TS 102 361): 4FSK in two time slots, speech and transmitter measurements.\nMeasurements not yet checked with real transmitters.");
        stips[4] = ui_text::T("C4FM (System Fusion, Yaesu 1.02): 4FSK, speech, call signs and transmitter measurements.\nMeasurements not yet checked with real transmitters.");
        stips[5] = ui_text::T("P25 phase 1 (TIA-102): 4FSK, speech, addresses and transmitter measurements.\nMeasurements not yet checked with real transmitters.");
        stips[6] = ui_text::T("NXDN (NXDN TS 1-A): 4FSK with 4800 or 9600 bit/s, speech, addresses and transmitter measurements.\nMeasurements not yet checked with real transmitters.");
        std::string sitems = std::string("TETRA") + '\0' + "M17" + '\0' + "FM" + '\0' + "DMR" + '\0' + "C4FM" + '\0' + "P25" + '\0' + "NXDN" + '\0';
        int rs = radioStd;
        if (tw::Segmented(CONCAT("_inst_radiostd_", name), &rs, sitems.c_str(), stips)) { setRadioStd(rs); }
    }
    // settings page "M17 receiver"
    void drawM17Settings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x, "Codec 2");
        bool ch = false;
        if (tw::Toggle(ui_text::L("Play speech", "_inst_m17voice_" + name).c_str(), &m17Voice)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Codec 2 speech of unencrypted stream transmissions to the audio output.\n"
                                               "Display and measurements do not depend on it."));
        }
        if (m17Voice) {
            int ci = m17Can + 1;
            std::string items = std::string(ui_text::T("All")) + '\0';
            for (int c = 0; c < 16; c++) { items += std::to_string(c) + '\0'; }
            ImGui::LeftLabel(ui_text::T("Only channel access number"));
            ImGui::SetNextItemWidth(200.0f * style::uiScale);
            if (ImGui::Combo(CONCAT("##_inst_m17can_", name), &ci, items.c_str())) { m17Can = std::clamp(ci - 1, -1, 15); ch = true; }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Channel access number CAN of the link setup frame (M17 2.2.0, TYPE field):\n"
                                                   "plays only transmissions with this number. The display shows all of them\n"
                                                   "with their CAN."));
            }
        }
        if (ch) {
            config.acquire();
            config.conf[name]["m17Voice"] = m17Voice;
            config.conf[name]["m17Can"] = m17Can;
            config.release(true);
            m17Rx.setVoice(m17Voice, m17Can);
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Measurement"), ImGui::GetContentRegionAvail().x, "M17 2.2.0 1.5");
        tw::TextDisabled("%s", ui_text::T("Deviation, carrier and symbol rate are judged against the limits of the\n"
                                          "specification (1.5). Carrier and symbol rate only with an external\n"
                                          "reference or a calibrated SDR (page Calibration & reference)."));
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, ui_text::T("Reference EN 300 113"));
        bool pc = false;
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_m17pk_" + name).c_str(), &m17PowerKnown)) { pc = true; }
        if (m17PowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_m17pw_", name), &m17PowerDbm, 1.0f, 3.0f, "%.1f")) { m17PowerDbm = std::clamp(m17PowerDbm, -30.0f, 50.0f); pc = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Output power of the M17 transmitter at its antenna (e.g. 37 dBm for 5 W). EN 300 113\n"
                                               "asks no adjacent channel power below -37 dBm and no transients below -27 dBm;\n"
                                               "over the air only this value converts that to dBc."));
        }
        if (pc) {
            config.acquire();
            config.conf[name]["m17PowerKnown"] = m17PowerKnown;
            config.conf[name]["m17PowerDbm"] = m17PowerDbm;
            config.release(true);
        }
    }
    void setRadioStd(int v) {
        radioStd = std::clamp(v, 0, 6);
        config.acquire(); config.conf[name]["radioStd"] = radioStd; config.release(true);
    }

    static std::string m17TypeText(const m17::Lsf& l) {
        if (!l.stream) { return ui_text::T("packet mode"); }
        switch (l.dataType) {
        case 1: return ui_text::T("data stream");
        case 2: return std::string(ui_text::T("voice")) + ", Codec 2 3200 bit/s";
        case 3: return std::string(ui_text::T("voice + data")) + ", Codec 2 1600 bit/s";
        default: return ui_text::T("reserved data type");
        }
    }
    static std::string m17EncText(const m17::Lsf& l) {
        static const int scr[4] = { 8, 16, 24, 0 }, aes[4] = { 128, 192, 256, 0 };
        char b[64];
        switch (l.encType) {
        case 0: return ui_text::T("none");
        case 1:
            if (scr[l.encSub]) { snprintf(b, sizeof(b), "%s %d bit", ui_text::T("scrambler"), scr[l.encSub]); return b; }
            return std::string(ui_text::T("scrambler")) + " (" + ui_text::T("reserved") + ")";
        case 2:
            if (aes[l.encSub]) { snprintf(b, sizeof(b), "AES %d bit", aes[l.encSub]); return b; }
            return std::string("AES (") + ui_text::T("reserved") + ")";
        default: return ui_text::T("other / reserved");
        }
    }
    // packet mode: protocol (3.3.2, Table 3.20) and contents in one line
    static const char* m17ProtoName(uint32_t p) {
        static const char* n[7] = { "RAW", "AX.25", "APRS", "6LoWPAN", "IPv4", "SMS", "Winlink" };
        return p < 7 ? n[p] : nullptr;
    }
    static std::string m17PacketText(const m17::Transmission& t) {
        if (!t.pktComplete) { return ui_text::T("packet incomplete"); }
        if (!t.pktCrcOk) { return ui_text::T("packet with CRC error"); }
        if (t.pktDiscarded) { return ui_text::T("encrypted packet, discarded"); }
        if (!t.pktTypeValid) { return ui_text::T("invalid data type specifier"); }
        char b[48];
        const char* pn = m17ProtoName(t.pktType);
        if (pn) { snprintf(b, sizeof(b), "[%s] ", pn); } else { snprintf(b, sizeof(b), "[0x%X] ", (unsigned)t.pktType); }
        std::string r = b;
        if (t.pktType == 0x05) { return r + t.pktText; }
        // printable text as it is, otherwise hex (first 48 bytes)
        bool txt = !t.pktData.empty();
        for (unsigned char c : t.pktData) { if (c != 0 && (c < 0x20 || c == 0x7F) && c != '\r' && c != '\n') { txt = false; break; } }
        if (txt) { std::string d(t.pktData.c_str()); for (char& c : d) { if (c == '\r' || c == '\n') { c = ' '; } } return r + d; }
        for (size_t i = 0; i < t.pktData.size() && i < 48; i++) { snprintf(b, sizeof(b), "%02X ", (unsigned char)t.pktData[i]); r += b; }
        snprintf(b, sizeof(b), "(%d %s)", (int)t.pktData.size(), ui_text::T("bytes"));
        return r + b;
    }
    static const char* m17EndText(const m17::Transmission& t) {
        switch (t.endReason) {
        case 0: return t.active ? "running" : "";
        case 1: return "last frame";
        case 2: return "end marker (EoT)";
        case 3: return "signal lost";
        case 4: return "new transmission";
        default: return "";
        }
    }

    // compact block (side panel of the instrument view), same layout as drawDmoCompact
    // meas: Measure side (the transmitter values follow in their own table)
    void drawM17Compact(float w, bool meas = false) {
        TetraM17Receiver::Snapshot sn = m17Rx.get();
        const m17::Transmission& t = sn.cur;
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit;
        if (!ImGui::BeginTable(CONCAT("##_inst_m17_", name), 2, tf, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        bool live = sn.active;
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!sn.hasCur) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (live) {
            const char* k = t.bert ? "BERT (bit error rate test)" : !t.lsfValid ? "transmission (LSF not yet received)" : !t.lsf.stream ? "packet" : (t.lsf.dataType == 2 || t.lsf.dataType == 3) ? "speech" : "data";
            ImGui::TextColored(tc::good(), "%s", ui_text::T(k));
        }
        else { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        if (sn.hasCur && t.bert) {
            ImVec4 c = live ? tc::val() : tc::grey();
            lbl("Frames");
            ImGui::TextColored(c, "%d %s | %d %s", t.frames, ui_text::T("received"), t.lost, ui_text::T("lost"));
            lbl("BER (PRBS9)");
            if (t.bertSynced || t.bertBits > 0) { ImGui::TextColored(c, "%.2e (%ld %s)", t.bertBer(), t.bertBits, ui_text::T("bits")); }
            else { ImGui::TextColored(tc::warn(), "%s", ui_text::T("not synchronised")); }
        }
        else if (sn.hasCur) {
            ImVec4 c = live ? tc::val() : tc::grey();
            // Measure: short (the measured values below need the height), source -> destination
            if (meas) {
                lbl("Source");
                std::string sd = t.lsfValid ? m17::decodeAddress(t.lsf.src) + " > " + m17::decodeAddress(t.lsf.dst) : std::string("--");
                ImGui::TextColored(live ? tc::good() : tc::grey(), "%s", sd.c_str());
                if (t.lsfValid) {
                    lbl("Type");
                    ImGui::TextColored(c, "%s | CAN %d", m17TypeText(t.lsf).c_str(), t.lsf.can);
                }
                lbl("Frames");
                ImGui::TextColored(c, "%d %s | %d %s", t.frames, ui_text::T("received"), t.lost, ui_text::T("lost"));
                ImGui::EndTable();
                ImGui::PopFont();
                return;
            }
            lbl("Source");
            ImGui::TextColored(live ? tc::good() : tc::grey(), "%s", t.lsfValid ? m17::decodeAddress(t.lsf.src).c_str() : "--");
            lbl("Destination");
            ImGui::TextColored(c, "%s", t.lsfValid ? m17::decodeAddress(t.lsf.dst).c_str() : "--");
            if (t.lsfValid) {
                lbl("Type");
                ImGui::TextColored(c, "%s | CAN %d", m17TypeText(t.lsf).c_str(), t.lsf.can);
                lbl("Encryption");
                bool enc = t.lsf.encType != 0;
                ImGui::TextColored(enc ? tc::warn() : c, "%s%s", m17EncText(t.lsf).c_str(), (enc && t.lsf.stream) ? ui_text::T(" - not played") : "");
                if (t.lsf.signedStream) { lbl("Signature"); ImGui::TextColored(c, "%s", ui_text::T("signed stream (ECDSA, not checked)")); }
            }
            if (t.extCallValid) {
                lbl("Via");
                std::string v = t.extCall1 + (t.extCall2.empty() ? "" : " / " + t.extCall2);
                ImGui::TextColored(c, "%s", v.c_str());
            }
            if (!t.text.empty()) {
                lbl("Text");
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextColored(c, "%s%s", t.text.c_str(), t.textComplete ? "" : " ...");
                ImGui::PopTextWrapPos();
            }
            if (t.gnssValid && t.gnss.posValid) {
                lbl("Position");
                ImGui::TextColored(c, "%.5f, %.5f", t.gnss.lat, t.gnss.lon);
                if (ImGui::IsItemHovered()) {
                    char tip[160];
                    snprintf(tip, sizeof(tip), "%s %.1f m | %s %.1f km/h | %s %d deg", ui_text::T("altitude"), t.gnss.alt, ui_text::T("speed"), t.gnss.speedKmh, ui_text::T("bearing"), t.gnss.bearing);
                    ImGui::SetTooltip("%s", tip);
                }
            }
            if (t.packet && (t.pktComplete || t.frames > 0)) {
                lbl("Packet data");
                ImGui::PushTextWrapPos(0.0f);
                std::string pt = t.pktComplete ? m17PacketText(t) : std::string(ui_text::T("receiving ..."));
                ImGui::TextColored(t.pktComplete && !t.pktCrcOk ? tc::warn() : c, "%s", pt.c_str());
                ImGui::PopTextWrapPos();
            }
            lbl("Frames");
            ImGui::TextColored(c, "%d %s | %d %s", t.frames, ui_text::T("received"), t.lost, ui_text::T("lost"));
            if (t.bitsTotal > 0) {
                lbl("BER");
                ImGui::TextColored(c, "%.2f %%", 100.0 * t.ber());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Channel bit errors before the error correction: received bits against the\n"
                                                       "re-encoded decoded frame (LSF and stream frames)."));
                }
            }
            if (t.nMeas > 0 && !meas) {
                lbl("Carrier");
                const bool dm = t.meas.valid();
                ImGui::TextColored(c, "%+.0f Hz* | %s %.0f Hz | %.1f dBFS", dm ? t.meas.carrierHz : t.freqHz(), ui_text::T("dev."), dm ? t.meas.devOuter : 3.0 * t.devPerUnit(), t.levelDbfs());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Mean frequency of the transmitter against the VFO, including the SDR's own error\n"
                                                       "(indicative, *), outer deviation (nominal 2400 Hz, M17 1.3) and mean power in\n"
                                                       "the channel. Judged against the limits in the mode Measure."));
                }
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // M17 transmitter measurements (M17 Protocol Specification 1.3 / 1.5) of the current
    // or last transmission, and the calibration tone of 1.3 when one was received
    void drawM17MeasTable(float w) {
        TetraM17Receiver::Snapshot sn = m17Rx.get();
        const m17::Transmission& t = sn.cur;
        const m17::MeasResult& m = t.meas;
        const bool tone = sn.toneT != 0 && sn.tone.valid && difftime(time(nullptr), sn.toneT) < 30.0;
        instHeader(ui_text::T("M17 transmitter"), w, "M17 1.3 / 1.5");
        if (!(sn.hasCur && m.valid()) && !tone) {
            tw::TextDisabled("%s", ui_text::T("no M17 frames measured yet"));
            return;
        }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_m17meas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        auto devRow = [&](const char* label, double v, double nom, const char* limit) {
            double e = 100.0 * (v / nom - 1.0);
            measRow(label, std::fabs(e) <= 100.0 * m17::DEV_TOL ? ST_OK : ST_BAD, limit, "%.0f Hz (%+.1f %%)", v, e);
        };
        if (sn.hasCur && m.valid()) {
            std::string head = t.bert ? std::string("BERT") : t.lsfValid ? m17::decodeAddress(t.lsf.src) : std::string(ui_text::T("source not known"));
            measSection(head.c_str());
            devRow("Deviation outer 1.5", m.devOuter, m17::DEV_OUTER_HZ, "2400 Hz ±5 %");
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Half the distance between the mean symbol centres of +3 and -3 (outer) and of\n"
                                             "+1 and -1 (inner), after the receive RRC filter (M17 1.3, Table 1.1), on all\n"
                                             "symbols of the decoded frames (ideal symbols from the re-encoded contents).\n"
                                             "Levels against the carrier: -3 %.0f, -1 %.0f, +1 %.0f, +3 %.0f Hz\n"
                                             "(spread %.0f / %.0f / %.0f / %.0f Hz), %d frames."),
                                  m.level[0], m.level[1], m.level[2], m.level[3], m.levelSd[0], m.levelSd[1], m.levelSd[2], m.levelSd[3], m.nFrames);
            }
            devRow("Deviation inner 1.5", m.devInner, m17::DEV_INNER_HZ, "800 Hz ±5 %");
            if (freqRef == 0) { measRow("Carrier 1.5", ST_NONE, ui_text::T("indicative"), "%+.0f Hz (±%.0f)", m.carrierHz, m.carrierSdHz); }
            else { measRow("Carrier 1.5", std::fabs(m.carrierHz) <= m17::CARRIER_TOL_HZ ? ST_OK : ST_BAD, "±1 kHz", "%+.0f Hz (±%.0f)", m.carrierHz, m.carrierSdHz); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Mean frequency of the frames against the tuned frequency (M17 1.5: +-1 kHz),\n"
                                             "measured against the reference of the SDR. In brackets: spread of the frame means\n"
                                             "(wander of the modulator, from %+.0f to %+.0f Hz)."),
                                  m.carrierMin, m.carrierMax);
            }
            if (!m.rateValid) { measRow("Symbol rate 1.5", ST_NONE, "±100 ppm", "-- (%s)", ui_text::T("from 1 s")); }
            else if (freqRef == 0) { measRow("Symbol rate 1.5", ST_NONE, ui_text::T("indicative"), "%+.1f ppm (%.0f s)", m.ratePpm, m.rateSpanS); }
            else { measRow("Symbol rate 1.5", std::fabs(m.ratePpm) <= m17::RATE_TOL_PPM ? ST_OK : ST_BAD, "±100 ppm", "%+.1f ppm (%.0f s)", m.ratePpm, m.rateSpanS); }
            if (ImGui::IsItemHovered() && m.rateValid) {
                ImGui::SetTooltip(ui_text::T("Symbol rate against 4800 symbols/s from the frame timing over the transmission\n"
                                             "(M17 1.5: +-100 ppm), measured against the clock of the SDR; standard error\n"
                                             "%.2f ppm."),
                                  m.rateSdPpm);
            }
            measRow("FSK error", ST_NONE, ui_text::T("no limit"), "%.1f %%", m.fskErrPct);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("RMS deviation of the symbol centres from the ideal levels fitted per frame, in %\n"
                                                   "of the outer deviation. Not defined in the M17 specification (indicative)."));
            }
            measRow("Raw bit errors", ST_NONE, "", "%.2f %%", 100.0 * t.ber());
            if (t.bert) {
                if (t.bertBits > 0) { measRow("BER (PRBS9)", ST_NONE, t.bertSynced ? "" : ui_text::T("not synchronised"), "%.2e (%ld)", t.bertBer(), t.bertBits); }
                else { measRow("BER (PRBS9)", ST_NONE, "", "%s", ui_text::T("not synchronised")); }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Bit errors after the error correction against the PRBS9 of the BERT mode\n"
                                                 "(M17 2.10, Appendix G): %ld errors in %ld bits, synchronisation lost %d times.\n"
                                                 "Frames not received are stepped over, not counted."),
                                      t.bertErrors, t.bertBits, t.bertResyncs);
                }
            }
            drawM17MoreRows(t);
        }
        if (tone) {
            const m17::ToneResult& tr = sn.tone;
            measSection(ui_text::T("Calibration tone 1.3"));
            double nom = tr.outer ? m17::TONE_OUTER_HZ : m17::TONE_INNER_HZ;
            measRow("Tone 1.3", std::fabs(tr.devErrPct) <= 100.0 * m17::DEV_TOL ? ST_OK : ST_BAD, tr.outer ? "3394 Hz ±5 %" : "1131 Hz ±5 %", "%.0f Hz (%+.1f %%)", tr.ampHz, tr.devErrPct);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Repeating symbols %s give a 1.2 kHz tone of %.0f Hz peak deviation (M17 1.3),\n"
                                             "measured in front of the receive RRC filter, %.1f s."),
                                  tr.outer ? "+3 +3 -3 -3" : "+1 +1 -1 -1", nom, tr.seconds);
            }
            if (freqRef == 0) { measRow("Carrier (tone)", ST_NONE, ui_text::T("indicative"), "%+.0f Hz", tr.carrierHz); }
            else { measRow("Carrier (tone)", std::fabs(tr.carrierHz) <= m17::CARRIER_TOL_HZ ? ST_OK : ST_BAD, "±1 kHz", "%+.0f Hz", tr.carrierHz); }
            if (tr.rateValid) {
                if (freqRef == 0) { measRow("Symbol rate (tone)", ST_NONE, ui_text::T("indicative"), "%+.1f ppm", tr.ratePpm); }
                else { measRow("Symbol rate (tone)", std::fabs(tr.ratePpm) <= m17::RATE_TOL_PPM ? ST_OK : ST_BAD, "±100 ppm", "%+.1f ppm", tr.ratePpm); }
            }
        }
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Carrier and symbol rate are measured against the reference of the SDR: only\n"
                                               "with an external 10 MHz reference or a manual calibration are they judged\n"
                                               "against the limits (Frequency reference in the settings)."));
        }
    }

    // rows of the M17 transmitter table: preamble, end marker, transmit filter, settling
    // (M17 2.2.0) and adjacent channel power / transients against EN 300 113 (reference)
    void drawM17MoreRows(const m17::Transmission& t) {
        const m17::MeasResult& m = t.meas;
        if (t.preValid) {
            double e = 100.0 * (t.preDevHz / m17::DEV_OUTER_HZ - 1.0);
            bool lenOk = t.preSyms >= 192 - m17::PRE_SYMS_TOL;
            bool devOk = t.preDevHz <= 0.0 || std::fabs(e) <= 100.0 * m17::DEV_TOL;
            if (t.preDevHz > 0.0) { measRow("Preamble 1.4.1", lenOk && t.preLastOk && devOk ? ST_OK : ST_BAD, "40 ms / ±5 %", "%.0f ms, %+.1f %%", t.preSyms / 4.8, e); }
            else { measRow("Preamble 1.4.1", lenOk && t.preLastOk ? ST_OK : ST_BAD, "40 ms", "%.0f ms", t.preSyms / 4.8); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Alternating outer symbols before the first sync burst (M17 1.4.1: at least 40 ms =\n"
                                             "192 symbols; Table 2.3: LSF +3 -3, BERT -3 +3, the last one opposite to the first\n"
                                             "symbol of the sync burst): %d symbols, last symbol %s. Up to %d symbols at keying\n"
                                             "cannot be read (receive filter). Deviation of the preamble symbols %.0f Hz (1.3:\n"
                                             "2400 Hz +-5 %%)."),
                                  t.preSyms, t.preLastOk ? ui_text::T("correct") : ui_text::T("wrong"), m17::PRE_SYMS_TOL, t.preDevHz);
            }
        }
        if (!t.active || t.eotChecked) {
            if (t.eotChecked && t.eotSyms >= m17::Receiver::EOT_SYMS) { measRow("End marker 1.4.5", ST_OK, "40 ms", "%s", ui_text::T("complete")); }
            else if (t.eotChecked && t.eotSyms > 0) { measRow("End marker 1.4.5", ST_BAD, "40 ms", "%.0f ms", t.eotSyms / 4.8); }
            else if (t.eotChecked || t.endReason == 1) { measRow("End marker 1.4.5", t.eotChecked ? ST_BAD : ST_NONE, "40 ms", "%s", ui_text::T(t.eotChecked ? "missing" : "looking")); }
            else { measRow("End marker 1.4.5", ST_NONE, "40 ms", "%s", ui_text::T("not checked (end not received)")); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("End of transmission marker after the last frame (M17 1.4.5): 40 ms = 192 symbols\n"
                                                   "of 0x555D repeated. Shown: the length found in a row."));
            }
        }
        const m17::FilterResp& fr = m.filt;
        if (fr.valid) {
            bool passOk = std::fabs(fr.passDevDb) <= m17::FILT_PASS_DB;
            bool stopOk = fr.stopDb <= m17::FILT_STOP_DB;
            int st = !passOk || (!stopOk && !fr.stopLimited) ? ST_BAD : fr.stopLimited ? ST_NONE : ST_OK;
            measRow("Transmit filter 1.3", st, fr.stopLimited ? ui_text::T("±0.5 / receiver") : "±0.5 / -40 dB", "%+.2f / %.0f dB", fr.passDevDb, fr.stopDb);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Response of the transmitter from the symbols to its frequency, identified on the\n"
                                             "wideband discriminator over %d frames (M17 1.3): largest deviation from the ideal\n"
                                             "RRC (alpha 0.5) from 0 to 2.4 kHz %+.2f dB at %.1f kHz (limit 0.5 dB); highest\n"
                                             "response from 4.8 to 10 kHz %.1f dB at %.1f kHz (limit -40 dB). Noise of the\n"
                                             "estimate %.0f dB: within 10 dB of -40 dB the stopband is limited by the receiver.\n"
                                             "Curve in the view 4FSK modulation."),
                                  fr.frames, fr.passDevDb, fr.passAtHz / 1000.0, fr.stopDb, fr.stopAtHz / 1000.0, fr.noiseDb);
            }
        }
        if (m.settleValid) {
            measRow("Carrier settling", ST_NONE, ui_text::T("no limit"), "%+.0f Hz", m.settleHz);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Carrier in the first 200 ms after keying minus the carrier from 1 s on (not in\n"
                                                   "the M17 specification). Course in the view 4FSK modulation."));
            }
        }
        // EN 300 113 V3.1.1, 12.5 kHz, reference only
        const m17::RfResult& rf = t.rf;
        if (rf.frames > 0) {
            measSection(ui_text::T("EN 300 113 (reference)"));
            double acpLim = fsk4::EN113_ACP_DBC, trLim = fsk4::EN113_TRANS_DBC;
            if (m17PowerKnown) {
                acpLim = (std::max)(acpLim, fsk4::EN113_ACP_DBM - (double)m17PowerDbm);
                trLim = (std::max)(trLim, fsk4::EN113_TRANS_DBM - (double)m17PowerDbm);
            }
            char lim[48];
            const double adj = rf.acpAdj(), alt = rf.acpAlt();
            const double fl = rf.floorValid ? (std::max)((std::max)(rf.floorDbc[1], rf.floorDbc[2]), (std::max)(rf.floorDbc[0], rf.floorDbc[3])) : 0.0;
            bool lim1 = rf.floorValid && (adj < rf.floorDbc[1] + fsk4::EN113_LIMITED_DB || adj < rf.floorDbc[2] + fsk4::EN113_LIMITED_DB) && adj <= acpLim;
            bool lim2 = rf.floorValid && alt < (std::max)(rf.floorDbc[0], rf.floorDbc[3]) + fsk4::EN113_LIMITED_DB && alt <= acpLim;
            int st = !rf.floorValid ? ST_NONE : (adj > acpLim || alt > acpLim) ? ST_BAD : (lim1 || lim2) ? ST_NONE : ST_OK;
            if (!rf.floorValid) { snprintf(lim, sizeof(lim), "%s", ui_text::T("no noise value")); }
            else if (lim1 || lim2) { snprintf(lim, sizeof(lim), "%.0f / %s", acpLim, ui_text::T("receiver")); }
            else { snprintf(lim, sizeof(lim), "%.0f dBc", acpLim); }
            measRow("Adjacent channel 7.4", st, lim, "%.1f / %.1f dBc", adj, alt);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Power through the filter of EN 300 113 annex C (-6 dB at +-4.25 kHz) at +-12.5 kHz\n"
                                             "(adjacent) and +-25 kHz (alternate) from the tuned frequency, against the same\n"
                                             "filter on the transmitter, modulated (7.4.2): -12.5 %.1f / +12.5 %.1f, -25 %.1f /\n"
                                             "+25 %.1f dBc over %d frames. Limit -60 dBc, not below -37 dBm (7.4.3; with the\n"
                                             "transmit power on the settings page M17). Noise of the receiver %.1f dBc.\n"
                                             "M17 itself (+-2400 Hz, RRC 0.5) gives about -49.5 dBc in the adjacent channel.\n"
                                             "Amateur radio equipment is not subject to EN 300 113: reference only."),
                                  rf.acpDbc[1], rf.acpDbc[2], rf.acpDbc[0], rf.acpDbc[3], rf.frames, fl);
            }
            if (rf.transValid()) {
                const double tr = rf.trans();
                bool limT = rf.floorValid && tr < rf.transFloorDbc + fsk4::EN113_LIMITED_PEAK_DB && tr <= trLim;
                int st2 = !rf.floorValid ? ST_NONE : tr > trLim ? ST_BAD : limT ? ST_NONE : ST_OK;
                snprintf(lim, sizeof(lim), "%.0f dBc", trLim);
                measRow("Transients 7.9", st2, limT ? ui_text::T("receiver") : lim, "%.1f dBc", tr);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Peak envelope through the annex C filter at +-12.5 kHz over 50 ms around switching\n"
                                                 "on and off (EN 300 113 7.9.3.3.2, from the power at -30 dB, 7.9.4.1): on %s,\n"
                                                 "off %s dBc. Limit for constant envelope -50 dBc, not below -27 dBm (7.9.4.2.1).\n"
                                                 "M17 keys with the preamble modulated: the peaks of the modulation alone are\n"
                                                 "%s dBc; a value close to them comes from the modulation, not from switching."),
                                      rf.onValid ? fmtDb((std::max)(rf.onDbc[0], rf.onDbc[1])).c_str() : "--",
                                      rf.offValid ? fmtDb((std::max)(rf.offDbc[0], rf.offDbc[1])).c_str() : "--",
                                      rf.modPeakValid ? fmtDb(rf.modPeakDbc).c_str() : "--");
                }
            }
        }
    }
    static std::string fmtDb(double v) {
        char b[24];
        snprintf(b, sizeof(b), "%.1f", v);
        return b;
    }

    // main view "4FSK modulation": eye diagram of the RRC output (the last two frames,
    // +-1 symbol around every symbol centre, against the carrier of the frame) and the
    // histogram of the symbol centres of the transmission on the same frequency axis
    void drawM17Mod(float w) {
        if (m17Rx.getEye(m17Eye, m17EyeSerial)) { m17EyeSerial = m17Eye.serial; }
        TetraM17Receiver::Snapshot sn = m17Rx.get();
        Fsk4Look k;
        k.outerHz = (float)m17::DEV_OUTER_HZ;
        k.tol = (float)m17::DEV_TOL;
        k.alpha = 0.5;
        k.filterLimits = true;
        k.filterTitle = "Transmit filter 1.3 (against 0 Hz)";
        k.none = "no M17 frames measured yet";
        k.units = "frames";
        k.foot = "Eye: RRC output of the last two frames against the carrier of each frame; bands: nominal level +-5 % (M17 1.3).";
        k.who = sn.cur.bert ? std::string("BERT") : sn.cur.lsfValid ? m17::decodeAddress(sn.cur.lsf.src) : std::string("--");
        draw4fskMod(w, m17Eye, sn.cur.meas, k);
    }
    // what the 4FSK view shows of a standard
    struct Fsk4Look {
        float outerHz = 0.0f;          // nominal deviation of the outer symbols
        float tol = 0.0f;              // its tolerance (band), 0: none
        double alpha = 0.5;            // roll-off of the ideal transmit filter
        double (*ideal)(double) = nullptr;   // ideal transmit filter that is no RRC (P25, NXDN)
        float range = 4000.0f;         // eye and histogram: +- this (Hz)
        float filterScale = 1.0f;      // of the frequency axis of the measured filter (NXDN 4800 bit/s: 0.5)
        bool filterLimits = false;     // limits of M17 1.3 for the transmit filter
        const char* filterTitle = "";
        const char* none = "";
        const char* units = "";
        const char* foot = "";
        std::string who;
    };
    void draw4fskMod(float w, const fsk4::EyeData& e, const fsk4::MeasResult& m, const Fsk4Look& look) {
        TetraConstellationView::Palette p;
        {
            ImVec4 c;
            auto take = [&](const char* key, ImU32& dst) { if (gui::themeManager.getExtraColor(key, c)) { dst = ImGui::ColorConvertFloat4ToU32(c); } };
            take("ConstellationBg", p.bg);
            take("ConstellationBorder", p.border);
            take("ConstellationGrid", p.grid);
            take("ConstellationMarker", p.marker);
            take("ConstellationText", p.text);
            take("ConstellationDotGood", p.dotGood);
        }
        const float fs = ImGui::GetFontSize();
        // upper row eye + histogram, lower row transmit filter + course
        const float hAll = mainFlex(20.0f * fs, (std::min)(w * 0.8f, 48.0f * fs), 2.0f);
        float h = 0.56f * hAll;
        ImVec2 o = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(w, h));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float axisW = ImGui::CalcTextSize("+2400 Hz").x + 0.6f * fs;
        const float gap = 0.8f * fs;
        const float plotW = w - axisW;
        const float eyeW = (plotW - gap) * 0.68f, histW = plotW - gap - eyeW;
        const float top = o.y + 0.3f * fs, bot = o.y + h - 1.6f * fs;
        const float YR = look.range;
        auto yOf = [&](float hz) { return top + (bot - top) * (0.5f - 0.5f * hz / YR); };
        ImVec2 e0(o.x + axisW, top), e1(e0.x + eyeW, bot);
        ImVec2 h0(e1.x + gap, top), h1(h0.x + histW, bot);
        dl->AddRectFilled(e0, e1, p.bg);
        dl->AddRectFilled(h0, h1, p.bg);
        // nominal levels and their tolerance band, axis labels
        const float lv[4] = { -look.outerHz, -look.outerHz / 3.0f, look.outerHz / 3.0f, look.outerHz };
        ImU32 band = (p.marker & 0x00FFFFFF) | (24u << 24);
        for (float l : lv) {
            float y0 = yOf(l * (1.0f + look.tol)), y1 = yOf(l * (1.0f - look.tol));
            if (look.tol > 0.0f) {
                dl->AddRectFilled(ImVec2(e0.x, (std::min)(y0, y1)), ImVec2(e1.x, (std::max)(y0, y1)), band);
                dl->AddRectFilled(ImVec2(h0.x, (std::min)(y0, y1)), ImVec2(h1.x, (std::max)(y0, y1)), band);
            }
            dl->AddLine(ImVec2(e0.x, yOf(l)), ImVec2(e1.x, yOf(l)), p.grid);
            dl->AddLine(ImVec2(h0.x, yOf(l)), ImVec2(h1.x, yOf(l)), p.grid);
            char b[16];
            snprintf(b, sizeof(b), "%+.0f Hz", l);
            ImVec2 ts = ImGui::CalcTextSize(b);
            dl->AddText(ImVec2(e0.x - ts.x - 0.3f * fs, yOf(l) - 0.5f * ts.y), p.text, b);
        }
        dl->AddLine(ImVec2(e0.x, yOf(0)), ImVec2(e1.x, yOf(0)), p.grid);
        dl->AddLine(ImVec2(0.5f * (e0.x + e1.x), top), ImVec2(0.5f * (e0.x + e1.x), bot), p.grid);
        // traces
        if (e.nTr > 0) {
            ImU32 tc = (p.marker & 0x00FFFFFF) | ((e.nTr > 200 ? 40u : 90u) << 24);
            ImVec2 pts[m17::EyeData::PTS];
            for (int i = 0; i < e.nTr; i++) {
                for (int k = 0; k < m17::EyeData::PTS; k++) {
                    float x = e0.x + eyeW * (float)k / (float)(m17::EyeData::PTS - 1);
                    float y = std::clamp(yOf(e.tr[i][k]), top, bot);
                    pts[k] = ImVec2(x, y);
                }
                dl->AddPolyline(pts, m17::EyeData::PTS, tc, 0, 1.0f);
            }
        }
        // histogram (horizontal bars, linear)
        uint32_t mx = 0;
        for (int b = 0; b < m17::EyeData::BINS; b++) { mx = (std::max)(mx, e.hist[b]); }
        if (mx > 0) {
            for (int b = 0; b < m17::EyeData::BINS; b++) {
                if (!e.hist[b]) { continue; }
                float f0 = m17::EyeData::HMIN + b * m17::EyeData::HBIN, f1 = f0 + m17::EyeData::HBIN;
                if (f0 < -YR || f1 > YR) { continue; }
                float len = histW * (float)e.hist[b] / (float)mx;
                dl->AddRectFilled(ImVec2(h0.x, yOf(f1)), ImVec2(h0.x + len, yOf(f0)), p.dotGood);
            }
        }
        // measured level means
        if (m.valid()) {
            for (int i = 0; i < 4; i++) {
                float y = yOf((float)m.level[i]);
                dl->AddLine(ImVec2(h0.x, y), ImVec2(h1.x, y), p.marker, 1.5f);
                char b[16];
                snprintf(b, sizeof(b), "%+.0f", m.level[i]);
                ImVec2 ts = ImGui::CalcTextSize(b);
                dl->AddText(ImVec2(h1.x - ts.x - 0.2f * fs, y - ts.y - 0.1f * fs), p.text, b);
            }
        }
        dl->AddRect(e0, e1, p.border);
        dl->AddRect(h0, h1, p.border);
        // x axis of the eye: -1 .. +1 symbol
        const char* xl[3] = { "-1", "0", "+1" };
        for (int k = 0; k < 3; k++) {
            ImVec2 ts = ImGui::CalcTextSize(xl[k]);
            float x = e0.x + eyeW * 0.5f * k - (k == 0 ? 0.0f : k == 2 ? ts.x : 0.5f * ts.x);
            dl->AddText(ImVec2(x, bot + 0.15f * fs), p.text, xl[k]);
        }
        {
            const char* t1 = ui_text::T("symbol");
            ImVec2 ts = ImGui::CalcTextSize(t1);
            dl->AddText(ImVec2(e0.x + eyeW * 0.75f - 0.5f * ts.x, bot + 0.15f * fs), p.text, t1);
            const char* t2 = ui_text::T("symbol centres");
            ts = ImGui::CalcTextSize(t2);
            dl->AddText(ImVec2(h0.x + 0.5f * (histW - ts.x), bot + 0.15f * fs), p.text, t2);
        }
        if (e.nTr == 0) {
            const char* t3 = ui_text::T(look.none);
            ImVec2 ts = ImGui::CalcTextSize(t3);
            dl->AddText(ImVec2(0.5f * (e0.x + e1.x - ts.x), 0.5f * (top + bot - ts.y)), p.text, t3);
        }
        draw4fskFilterCourse(m, look, p, axisW, w, hAll - h);
        ImGui::Spacing();
        if (m.valid()) {
            tw::Text("%s", look.who.c_str());
            tw::SameTextColored(tc::val(), "%s %.0f / %.0f Hz | %s %.1f %% | %d %s", ui_text::T("deviation outer / inner"), m.devOuter, m.devInner,
                                ui_text::T("FSK error"), m.fskErrPct, m.nFrames, ui_text::T(look.units));
        }
        tw::TextDisabled("%s", ui_text::T(look.foot));
    }

    // lower row of "4FSK modulation": transmit filter response against the ideal RRC with
    // the limits of 1.3, and the course of carrier and FSK error over the transmission
    void draw4fskFilterCourse(const fsk4::MeasResult& m, const Fsk4Look& look, const TetraConstellationView::Palette& p, float axisW, float w, float h) {
        const float fs = ImGui::GetFontSize();
        ImVec2 o = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(w, h));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float gap = 0.8f * fs, axisR = ImGui::CalcTextSize("10 %").x + 0.5f * fs;
        const float top = o.y + 1.5f * fs, bot = o.y + h - 1.4f * fs;
        if (bot - top < 3.0f * fs) { return; }
        const float pw = (w - axisW - gap - axisW - axisR) * 0.5f;
        ImVec2 a0(o.x + axisW, top), a1(a0.x + pw, bot);
        ImVec2 b0(a1.x + gap + axisW, top), b1(b0.x + pw, bot);
        ImU32 cBad = ImGui::ColorConvertFloat4ToU32(tc::bad()), cWarn = ImGui::ColorConvertFloat4ToU32(tc::warn());
        ImU32 cCar = ImGui::ColorConvertFloat4ToU32(tc::val()), cFsk = ImGui::ColorConvertFloat4ToU32(tc::cyan());
        ImU32 band = (p.marker & 0x00FFFFFF) | (40u << 24);
        auto label = [&](float x, float y, ImU32 c, const char* t, float align) {
            ImVec2 ts = ImGui::CalcTextSize(t);
            dl->AddText(ImVec2(x - align * ts.x, y), c, t);
        };
        // ---- transmit filter: 0 .. 12 kHz, +5 .. -70 dB ----
        {
            const float F = 12000.0f, Y0 = 5.0f, Y1 = -70.0f;
            auto xOf = [&](float f) { return a0.x + (a1.x - a0.x) * f / F; };
            auto yOf = [&](float db) { return a0.y + (a1.y - a0.y) * (Y0 - std::clamp(db, Y1, Y0)) / (Y0 - Y1); };
            dl->AddRectFilled(a0, a1, p.bg);
            label(a0.x, o.y + 0.2f * fs, p.text, ui_text::T(look.filterTitle), 0.0f);
            for (int db = 0; db >= -60; db -= 20) {
                dl->AddLine(ImVec2(a0.x, yOf((float)db)), ImVec2(a1.x, yOf((float)db)), p.grid);
                char b[16];
                snprintf(b, sizeof(b), "%d dB", db);
                ImVec2 ts = ImGui::CalcTextSize(b);
                dl->AddText(ImVec2(a0.x - ts.x - 0.3f * fs, yOf((float)db) - 0.5f * ts.y), p.text, b);
            }
            // narrow: every other frequency labelled
            const int lstep = pw < 22.0f * fs ? 2 : 1, klast = lstep == 2 ? 4 : 5;
            for (int k = 0; k <= 5; k++) {
                float f = 2400.0f * k;
                dl->AddLine(ImVec2(xOf(f), a0.y), ImVec2(xOf(f), a1.y), p.grid);
                if (k % lstep != 0 || k > klast) { continue; }
                char b[16];
                snprintf(b, sizeof(b), k == klast ? "%.1f kHz" : "%.1f", f / 1000.0f);
                label(xOf(f), bot + 0.15f * fs, p.text, b, k == 0 ? 0.0f : k == 5 ? 1.0f : 0.5f);
            }
            // limits (M17): ideal RRC +-0.5 dB up to 2.4 kHz, -40 dB from 4.8 kHz
            for (int i = 0; i < 24 && look.filterLimits; i++) {
                float f0 = 100.0f * i, f1 = f0 + 100.0f;
                float i0 = (float)(20.0 * std::log10(fsk4::rrcIdeal(f0, look.alpha))), i1 = (float)(20.0 * std::log10(fsk4::rrcIdeal(f1, look.alpha)));
                dl->AddQuadFilled(ImVec2(xOf(f0), yOf(i0 + 0.5f)), ImVec2(xOf(f1), yOf(i1 + 0.5f)), ImVec2(xOf(f1), yOf(i1 - 0.5f)), ImVec2(xOf(f0), yOf(i0 - 0.5f)), band);
            }
            {
                ImVec2 pts[121];
                int np = 0;
                for (int i = 0; i <= 36; i++) {
                    float f = 100.0f * i;
                    double v = look.ideal ? look.ideal(f) : fsk4::rrcIdeal(f, look.alpha);
                    pts[np++] = ImVec2(xOf(f), yOf(v > 0.0 ? (float)(20.0 * std::log10(v)) : Y1));
                }
                dl->AddPolyline(pts, np, p.grid, 0, 1.0f);
            }
            if (look.filterLimits) {
                dl->AddLine(ImVec2(xOf(4800.0f), yOf(-40.0f)), ImVec2(a1.x, yOf(-40.0f)), cBad, 1.5f);
                dl->AddLine(ImVec2(xOf(4800.0f), yOf(-40.0f)), ImVec2(xOf(4800.0f), a0.y), cBad, 1.5f);
            }
            const m17::FilterResp& fr = m.filt;
            if (fr.valid) {
                // noise of the estimate
                float yn = yOf((float)fr.noiseDb);
                for (float x = a0.x; x < a1.x; x += 6.0f) { dl->AddLine(ImVec2(x, yn), ImVec2((std::min)(x + 3.0f, a1.x), yn), cWarn); }
                ImVec2 pts[m17::FilterResp::PTS];
                for (int i = 0; i < m17::FilterResp::PTS; i++) { pts[i] = ImVec2(xOf((float)(i * m17::FilterResp::DF) * look.filterScale), yOf(fr.magDb[i])); }
                dl->AddPolyline(pts, m17::FilterResp::PTS, p.marker, 0, 1.8f);
            }
            else {
                const char* t = ui_text::T(look.none);
                ImVec2 ts = ImGui::CalcTextSize(t);
                dl->AddText(ImVec2(0.5f * (a0.x + a1.x - ts.x), 0.5f * (a0.y + a1.y - ts.y)), p.text, t);
            }
            dl->AddRect(a0, a1, p.border);
        }
        // ---- course over the transmission: carrier (left axis), FSK error (right axis) ----
        {
            dl->AddRectFilled(b0, b1, p.bg);
            label(b0.x, o.y + 0.2f * fs, p.text, ui_text::T("Course: carrier (Hz) and FSK error (%)"), 0.0f);
            const auto& tr = m.trace;
            float T = 1.0f;
            float cmin = 1e9f, cmax = -1e9f, emax = 0.0f;
            for (const auto& q : tr) { T = (std::max)(T, q.t); cmin = (std::min)(cmin, q.carrierHz); cmax = (std::max)(cmax, q.carrierHz); emax = (std::max)(emax, q.fskErrPct); }
            if (tr.empty()) { cmin = -100.0f; cmax = 100.0f; }
            // carrier axis: steps of 50 Hz, at least 200 Hz span
            float mid = 0.5f * (cmin + cmax), span = (std::max)(200.0f, (cmax - cmin) * 1.2f);
            float c0 = std::floor((mid - 0.5f * span) / 50.0f) * 50.0f, c1 = std::ceil((mid + 0.5f * span) / 50.0f) * 50.0f;
            float E = (std::max)(2.0f, std::ceil(emax * 1.2f));
            auto xOf = [&](float t) { return b0.x + (b1.x - b0.x) * t / T; };
            auto yC = [&](float c) { return b1.y - (b1.y - b0.y) * (c - c0) / (c1 - c0); };
            auto yE = [&](float e) { return b1.y - (b1.y - b0.y) * (std::min)(e, E) / E; };
            for (int k = 0; k <= 4; k++) {
                float c = c0 + (c1 - c0) * k / 4.0f, y = yC(c);
                dl->AddLine(ImVec2(b0.x, y), ImVec2(b1.x, y), p.grid);
                char b[16];
                snprintf(b, sizeof(b), "%+.0f", c);
                ImVec2 ts = ImGui::CalcTextSize(b);
                dl->AddText(ImVec2(b0.x - ts.x - 0.3f * fs, y - 0.5f * ts.y), cCar, b);
                snprintf(b, sizeof(b), "%.1f", E * k / 4.0f);
                dl->AddText(ImVec2(b1.x + 0.3f * fs, y - 0.5f * ts.y), cFsk, b);
            }
            {
                char b[24];
                snprintf(b, sizeof(b), "%.1f s", T);
                label(b1.x, bot + 0.15f * fs, p.text, b, 1.0f);
                label(b0.x, bot + 0.15f * fs, p.text, "0", 0.0f);
            }
            if (tr.size() >= 2) {
                std::vector<ImVec2> pc, pe;
                pc.reserve(tr.size());
                pe.reserve(tr.size());
                for (const auto& q : tr) { pc.push_back(ImVec2(xOf(q.t), yC(q.carrierHz))); pe.push_back(ImVec2(xOf(q.t), yE(q.fskErrPct))); }
                dl->AddPolyline(pe.data(), (int)pe.size(), (cFsk & 0x00FFFFFF) | (150u << 24), 0, 1.0f);
                dl->AddPolyline(pc.data(), (int)pc.size(), cCar, 0, 1.8f);
                if (m.settleValid) {
                    float x = xOf((float)fsk4::SETTLE_HEAD_S);
                    dl->AddLine(ImVec2(x, b0.y), ImVec2(x, b1.y), p.grid);
                }
            }
            dl->AddRect(b0, b1, p.border);
        }
    }

    // ---------------- FM ----------------
    // settings page "FM receiver"
    void drawFmSettings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        bool ch = false;
        instHeader(ui_text::T("Channel"), ImGui::GetContentRegionAvail().x, "EN 300 086");
        {
            static const char* tips[2] = { nullptr, nullptr };
            tips[0] = ui_text::T("12.5 kHz: deviation up to +-2.5 kHz, CTCSS / DCS 300 to 500 Hz.");
            tips[1] = ui_text::T("25 kHz: deviation up to +-5 kHz, CTCSS / DCS 400 to 800 Hz.");
            std::string items = std::string("12.5 kHz") + '\0' + "25 kHz" + '\0';
            if (tw::Segmented(CONCAT("_inst_fmraster_", name), &fmRaster, items.c_str(), tips)) { ch = true; }
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x);
        if (tw::Toggle(ui_text::L("Play speech", "_inst_fmvoice_" + name).c_str(), &fmVoice)) { ch = true; }
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, "EN 300 086 / TS 103 236");
        {
            static const char* tips[2] = { nullptr, nullptr };
            tips[0] = ui_text::T("Limits of the frequency error for mobile and hand portable stations (EN 300 086 table 2).");
            tips[1] = ui_text::T("Limits of the frequency error for base stations, e.g. repeaters (EN 300 086 table 2).");
            std::string items = std::string(ui_text::T("Radio")) + '\0' + ui_text::T("Repeater") + '\0';
            int b = fmBase ? 1 : 0;
            if (tw::Segmented(CONCAT("_inst_fmbase_", name), &b, items.c_str(), tips)) { fmBase = b == 1; ch = true; }
        }
        if (tw::Toggle(ui_text::L("Test tone as in the standard", "_inst_fmstd_" + name).c_str(), &fmStdTone)) { ch = true; }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T(fmStdToneTip)); }
        bool pw = tw::Toggle(ui_text::L("Transmit power known", "_inst_fmpk_" + name).c_str(), &fmPowerKnown);
        if (fmPowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_fmpw_", name), &fmPowerDbm, 1.0f, 3.0f, "%.1f")) { fmPowerDbm = std::clamp(fmPowerDbm, -30.0f, 60.0f); pw = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Output power of the transmitter at its antenna (e.g. 37 dBm for 5 W). EN 300 086\n"
                                               "asks no adjacent channel power below -37 dBm; over the air only this value\n"
                                               "converts that to dBc."));
        }
        if (ch || pw) { saveFmConfig(); }
        ImGui::Spacing();
        tw::TextDisabled("%s", ui_text::T("The standards are for land mobile radio; amateur radio equipment is not subject\n"
                                          "to them: reference only. The carrier is judged only with an external reference\n"
                                          "or a calibrated SDR (page Calibration & reference)."));
    }
    static constexpr const char* fmStdToneTip =
        "On: a tone is fed to the microphone input as EN 300 086 asks, 20 dB above the level\n"
        "that gives 60 % of the permissible deviation. Then deviation (7.4) and, with 1250 Hz,\n"
        "adjacent channel power (7.5) can be judged as kept. Off (speech): only a deviation\n"
        "that is exceeded is marked.";
    void saveFmConfig() {
        fmRaster = std::clamp(fmRaster, 0, 1);
        config.acquire();
        config.conf[name]["fmRaster"] = fmRaster;
        config.conf[name]["fmVoice"] = fmVoice;
        config.conf[name]["fmBase"] = fmBase;
        config.conf[name]["fmStdTone"] = fmStdTone;
        config.conf[name]["fmPowerKnown"] = fmPowerKnown;
        config.conf[name]["fmPowerDbm"] = fmPowerDbm;
        config.release(true);
        fmRx.setRaster(fmRaster);
        fmRx.setVoice(fmVoice);
    }

    // CTCSS / DCS of a transmission as text
    static std::string fmSubText(const fm::Transmission& t) {
        char b[48];
        if (t.dcsValid) { snprintf(b, sizeof(b), "DCS %03o", t.dcsCode); return b; }
        if (t.ctcssValid) {
            bool std;
            snprintf(b, sizeof(b), "CTCSS %.1f Hz", fm::ctcssNominal(t.ctcssHz, std));
            return b;
        }
        return "";
    }
    static const char* fmRasterText(int r) { return r == fm::R25 ? "25 kHz" : "12.5 kHz"; }

    // compact block (side panel of the instrument view)
    void drawFmCompact(float w, bool meas = false) {
        TetraFmReceiver::Snapshot sn = fmRx.get();
        const fm::Transmission& t = sn.cur;
        if (!ImGui::BeginTable(CONCAT("##_inst_fm_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!sn.hasCur) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (t.active) { ImGui::TextColored(tc::good(), "%s %.0f s | %s", ui_text::T("carrier"), t.endT - t.startT, fmRasterText(t.raster)); }
        else { ImGui::TextColored(tc::grey(), "%s | %s", ui_text::T("free"), fmRasterText(t.raster)); }
        if (sn.hasCur && t.blocks > 0) {
            ImVec4 c = t.active ? tc::val() : tc::grey();
            lbl("Signalling");
            std::string s = fmSubText(t);
            ImGui::TextColored(c, "%s", s.empty() ? ui_text::T("no CTCSS / DCS") : s.c_str());
            lbl("C/N");
            ImGui::TextColored(c, "%.1f dB | %.1f dBFS", t.cnrDb, t.levelDbfs);
            if (!meas) {
                lbl("Peak deviation");
                if (t.peakValid) { ImGui::TextColored(c, "+%.0f / -%.0f Hz", t.devPos(), t.devNeg()); }
                else { ImGui::TextColored(tc::grey(), "%s", ui_text::T("signal too weak")); }
                lbl("Carrier");
                ImGui::TextColored(c, "%+.0f Hz*", t.carrierRef());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Carrier against the VFO, including the SDR's own error (indicative, *).\n"
                                                       "Judged against the limits in the mode Measure."));
                }
                if (t.burst.valid) { lbl("Tone burst"); ImGui::TextColored(c, "%.0f Hz | %.1f s", t.burst.freq, t.burst.seconds); }
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // transmitter measurements of the current or last transmission
    void drawFmMeasTable(float w) {
        TetraFmReceiver::Snapshot sn = fmRx.get();
        const fm::Transmission& t = sn.cur;
        instWorst = ST_NONE;
        instHeader(ui_text::T("FM transmitter"), w, ui_text::T("Reference"));
        if (!sn.hasCur || t.blocks == 0) {
            tw::TextDisabled("%s", ui_text::T("no FM transmission measured yet"));
            return;
        }
        if (!ImGui::BeginTable(CONCAT("##_inst_fmmeas_", name), 4, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        char lim[64];
        // ---- EN 300 086 ----
        measSection("EN 300 086");
        const double mp = fm::mpfdHz(t.raster);
        snprintf(lim, sizeof(lim), "±%.1f kHz", mp / 1000.0);
        if (!t.peakValid) { measRow("Peak deviation 7.4", ST_NONE, lim, "-- (%s)", ui_text::T("signal too weak")); }
        else {
            int st = ST_NONE;
            if (t.devPeak() - t.noisePeakHz > mp) { st = ST_BAD; }
            else if (fmStdTone && t.tone.valid && t.devPeak() <= mp && t.noisePeakHz < fm::PEAK_NOISE_PCT / 100.0 * mp) { st = ST_OK; }
            measRow("Peak deviation 7.4", st, lim, "+%.0f / -%.0f Hz", t.devPos(), t.devNeg());
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Largest deviation from the carrier up and down, CTCSS / DCS and harmonics up to 6 kHz\n"
                                         "included (EN 300 086 7.4, TS 103 236 6.8). Carrier: mean over 1 s, so that its drift\n"
                                         "does not count. The first and last 0.1 s of a transmission are left out. Noise can add up to %.0f Hz here (C/N %.1f dB); marked as\n"
                                         "exceeded only beyond that. Judged as kept only with a test tone as in the standard\n"
                                         "(switch on the settings page FM receiver): speech does not reach the limiter."),
                              t.noisePeakHz, t.cnrDb);
        }
        const double fl = fm::freqLimitHz(mainVfoFreq(), t.raster, fmBase);
        if (fl > 0.0) { snprintf(lim, sizeof(lim), "±%.2g kHz", fl / 1000.0); } else { snprintf(lim, sizeof(lim), "%s", ui_text::T("no limit")); }
        if (!t.carrierValid) { measRow("Carrier 7.1", ST_NONE, ui_text::T("indicative"), "%+.0f Hz*", t.meanHz); }
        else if (freqRef == 0) { measRow("Carrier 7.1", ST_NONE, ui_text::T("indicative"), "%+.0f Hz (%.1f s)", t.carrierHz, t.carrierSec); }
        else { measRow("Carrier 7.1", fl <= 0.0 ? ST_NONE : std::fabs(t.carrierHz) <= fl ? ST_OK : ST_BAD, lim, "%+.0f Hz (%.1f s)", t.carrierHz, t.carrierSec); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Carrier against the tuned frequency, measured in pauses without any modulation as the\n"
                                               "standard asks (7.1.2; in brackets: length of the pauses). With *: no such pause, mean\n"
                                               "frequency with modulation. Judged only with an external reference or a calibrated SDR."));
        }
        {
            const bool std = fmStdTone && t.acp[1].n >= 24;
            const auto& a = t.acp[std ? 1 : 0];
            if (a.n > 0) {
                double l1 = fm::ACP_ADJ_DBC, l2 = fm::ACP_ALT_DBC;
                if (fmPowerKnown) { l1 = (std::max)(l1, fm::ACP_DBM - (double)fmPowerDbm); l2 = (std::max)(l2, fm::ACP_DBM - (double)fmPowerDbm); }
                // what the receiver and the unmodulated carrier give in the same channels
                double f1 = t.floorValid ? t.floorAdj() : -200.0, f2 = t.floorValid ? t.floorAlt() : -200.0;
                if (t.acp[2].n > 0) { f1 = (std::max)(f1, t.acp[2].adj()); f2 = (std::max)(f2, t.acp[2].alt()); }
                auto state = [](double v, double l, double f) { return v <= l ? 0 : v < f + 6.0 ? 1 : 2; };   // kept, receiver, exceeded
                const int s1 = state(a.adj(), l1, f1), s2 = state(a.alt(), l2, f2);
                int st = ST_NONE;
                if (std) { st = (s1 == 2 || s2 == 2) ? ST_BAD : (s1 == 1 || s2 == 1) ? ST_NONE : ST_OK; }
                snprintf(lim, sizeof(lim), "%.0f / %.0f", l1, l2);
                measRow("Adjacent channel 7.5", st, !std ? ui_text::T("indicative") : (st == ST_NONE) ? ui_text::T("receiver") : lim, "%.1f / %.1f dBc", a.adj(), a.alt());
                if (ImGui::IsItemHovered()) {
                    const double sp = t.raster == fm::R25 ? 25.0 : 12.5;
                    ImGui::SetTooltip(ui_text::T("Power through the filter of EN 300 086 annex B at +-%.1f kHz (adjacent) and +-%.0f kHz\n"
                                                 "(alternate) against the carrier: %.1f / %.1f and %.1f / %.1f dBc. Limits %.0f and\n"
                                                 "%.0f dBc, not below -37 dBm (7.5.3). Judged only with the test tone of the standard:\n"
                                                 "1250 Hz, 20 dB above 60 %% deviation (7.5.2; switch on the settings page).\n"
                                                 "Noise of the receiver %s dBc, unmodulated carrier (noise of transmitter and SDR) %s dBc."),
                                      sp, 2.0 * sp, a.dbc(1), a.dbc(2), a.dbc(0), a.dbc(3), l1, l2, t.floorValid ? fmtDb(t.floorAdj()).c_str() : "--",
                                      t.acp[2].n > 0 ? fmtDb(t.acp[2].adj()).c_str() : "--");
                }
            }
        }
        // ---- TS 103 236 ----
        measSection("TS 103 236");
        const double lo = fm::subLoHz(t.raster), hi = fm::subHiHz(t.raster);
        char dl[32];
        snprintf(dl, sizeof(dl), "%.0f-%.0f Hz", lo, hi);
        auto devSt = [&](double d) { return d >= lo && d <= hi ? ST_OK : ST_BAD; };
        if (t.dcsValid) {
            measRow("DCS code 4.2", ST_NONE, "", "%03o", t.dcsCode);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Code of table 2 with the polarity of 4.2.3 (1 = higher frequency). A transmitter set to\n"
                                                   "inverted polarity shows the code that belongs to the inverted word (e.g. 023 as 047)."));
            }
            const double e = 100.0 * (t.dcsRate / fm::DCS_RATE - 1.0);
            measRow("DCS rate 6.3", std::fabs(e) <= fm::DCS_TOL_PCT ? ST_OK : ST_BAD, "±2 %", "%.2f bit/s (%+.2f %%)", t.dcsRate, e);
            measRow("DCS deviation 6.2", devSt(t.dcsDev), dl, "%.0f Hz", t.dcsDev);
        }
        else if (t.ctcssValid) {
            bool std;
            const double nom = fm::ctcssNominal(t.ctcssHz, std), e = 100.0 * (t.ctcssHz / nom - 1.0);
            measRow("CTCSS 6.1", !std ? ST_NONE : std::fabs(e) <= fm::CTCSS_TOL_PCT ? ST_OK : ST_BAD, std ? "±0.75 %" : ui_text::T("not in table 1"), "%.2f Hz (%+.2f %%)", t.ctcssHz, e);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Nearest standard frequency: %.1f Hz (TS 103 236 table 1), tolerance +-0.75 %% (6.1.3)."), nom); }
            measRow("CTCSS deviation 6.2", devSt(t.ctcssDev), dl, "%.0f Hz", t.ctcssDev);
        }
        else { measRow("CTCSS / DCS", ST_NONE, "", "--"); }
        // ---- no limits ----
        measSection("Without limit");
        if (t.tone.valid) {
            measRow("Test tone", ST_NONE, "", "%.1f Hz | %.0f Hz", t.tone.freq, t.tone.dev);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Frequency and peak deviation of the last steady tone: %.0f %% of the permissible\ndeviation (normal test modulation: 1 kHz with 60 %%, EN 300 086 6.1)."), 100.0 * t.tone.dev / mp); }
            measRow("Distortion | SINAD", ST_NONE, "", "%.1f %% | %.0f dB", t.tone.thdPct, t.tone.sinadDb);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Harmonics 2 to 5 (up to 6 kHz) against the tone; SINAD 300 to 3400 Hz, not weighted,\nwithout de-emphasis.")); }
        }
        else { measRow("Test tone", ST_NONE, "", "--"); }
        if (t.burst.valid) { measRow("Tone burst", ST_NONE, "1750 Hz", "%.1f Hz | %.1f s", t.burst.freq, t.burst.seconds); }
        if (t.residValid) {
            // against the rms deviation of the normal test modulation (60 %)
            const double nrm = 0.6 * mp / std::sqrt(2.0);
            const bool own = t.residHz < 1.5 * t.residLimHz;
            measRow("Noise in pauses", ST_NONE, own ? ui_text::T("receiver") : "", "%.1f Hz (%.0f dB)", t.residHz, 20.0 * std::log10((std::max)(t.residHz, 1e-3) / nrm));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Rms deviation 300 to 3400 Hz in the quietest 0.3 s, in brackets against 60 %% deviation;\n"
                                             "room noise at the microphone included. Part of the receiver: %.1f Hz."), t.residLimHz);
            }
        }
        if (t.humValid) { measRow("Hum below 300 Hz", ST_NONE, "", "%.1f Hz", t.humHz); }
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
    }

    // main view "FM modulation": course of the deviation (range of every 20 ms) and
    // spectrum of the modulation
    void drawFmMod(float w) {
        TetraFmReceiver::Snapshot sn = fmRx.get();
        fmRx.getSpectrum(fmSpec);
        const fm::Transmission& t = sn.cur;
        const bool have = sn.hasCur && t.blocks > 0;
        TetraConstellationView::Palette p;
        {
            ImVec4 c;
            auto take = [&](const char* key, ImU32& dst) { if (gui::themeManager.getExtraColor(key, c)) { dst = ImGui::ColorConvertFloat4ToU32(c); } };
            take("ConstellationBg", p.bg);
            take("ConstellationBorder", p.border);
            take("ConstellationGrid", p.grid);
            take("ConstellationMarker", p.marker);
            take("ConstellationText", p.text);
        }
        const float fs = ImGui::GetFontSize();
        const float hAll = mainFlex(20.0f * fs, (std::min)(w * 0.8f, 48.0f * fs), 2.0f);
        ImVec2 o = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(w, hAll));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float axisW = ImGui::CalcTextSize("+5000 Hz").x + 0.6f * fs;
        const float x0 = o.x + axisW, x1 = o.x + w - 0.3f * fs;
        ImU32 cBad = ImGui::ColorConvertFloat4ToU32(tc::bad()), cVal = ImGui::ColorConvertFloat4ToU32(tc::val()), cWarn = ImGui::ColorConvertFloat4ToU32(tc::warn());
        auto text = [&](float x, float y, ImU32 c, const char* s, float ax, float ay) {
            ImVec2 ts = ImGui::CalcTextSize(s);
            dl->AddText(ImVec2(x - ax * ts.x, y - ay * ts.y), c, s);
        };
        char b[64];
        const double mp = fm::mpfdHz(have ? t.raster : fmRaster);
        // ---- deviation over the last 20 s ----
        {
            const float top = o.y + 1.5f * fs, bot = o.y + 0.5f * hAll - 1.6f * fs;
            const float T = 20.0f;
            // full scale 1.6 x limit, further when needed
            double fsHz = 1.6 * mp;
            const float tEnd = have && !t.trace.empty() ? t.trace.back().t : 0.0f;
            if (have) { for (const auto& q : t.trace) { if (q.t > tEnd - T) { fsHz = (std::max)(fsHz, 1.05 * (std::max)(q.fMax - q.car, q.car - q.fMin)); } } }
            fsHz = (std::min)(fsHz, 12000.0);
            auto yOf = [&](double hz) { return (float)(0.5 * (top + bot) - 0.5 * (bot - top) * std::clamp(hz / fsHz, -1.0, 1.0)); };
            text(x0, o.y + 0.2f * fs, p.text, ui_text::T("Deviation from the carrier (range of every 20 ms)"), 0.0f, 0.0f);
            dl->AddRectFilled(ImVec2(x0, top), ImVec2(x1, bot), p.bg);
            for (double f : { -mp, -0.5 * mp, 0.0, 0.5 * mp, mp }) {
                const bool l = std::fabs(f) == mp;
                dl->AddLine(ImVec2(x0, yOf(f)), ImVec2(x1, yOf(f)), l ? cBad : p.grid, l ? 1.5f : 1.0f);
                snprintf(b, sizeof(b), f == 0.0 ? "0 Hz" : "%+.0f Hz", f);
                text(x0 - 0.3f * fs, yOf(f), p.text, b, 1.0f, 0.5f);
            }
            for (int k = 0; k <= 4; k++) {
                const float x = x0 + (x1 - x0) * k / 4.0f;
                if (k > 0 && k < 4) { dl->AddLine(ImVec2(x, top), ImVec2(x, bot), p.grid); }
                snprintf(b, sizeof(b), k == 4 ? "0 s" : "-%d s", (int)T - 5 * k);
                text(x, bot + 0.15f * fs, p.text, b, k == 0 ? 0.0f : k == 4 ? 1.0f : 0.5f, 0.0f);
            }
            if (have) {
                dl->PushClipRect(ImVec2(x0, top), ImVec2(x1, bot), true);
                const float bw = (std::max)(1.0f, (x1 - x0) * (float)fm::BLK_S / T);
                for (const auto& q : t.trace) {
                    if (q.t <= tEnd - T) { continue; }
                    const float x = x1 - (x1 - x0) * (tEnd - q.t) / T;
                    const float c0 = q.car + (float)t.dcsOffHz;   // carrier at that time
                    const bool over = (std::max)(q.fMax - c0, c0 - q.fMin) > mp + t.noisePeakHz;
                    dl->AddRectFilled(ImVec2(x - bw, yOf(q.fMax - c0)), ImVec2(x, yOf(q.fMin - c0) + 1.0f), over ? cBad : cVal);
                }
                dl->PopClipRect();
            }
            else { text(0.5f * (x0 + x1), 0.5f * (top + bot) - 0.8f * fs, p.text, ui_text::T("no FM transmission measured yet"), 0.5f, 0.5f); }
            dl->AddRect(ImVec2(x0, top), ImVec2(x1, bot), p.border);
        }
        // ---- spectrum of the modulation, 0 .. 6 kHz, 1 Hz .. 10 kHz peak deviation ----
        {
            const float oy = o.y + 0.5f * hAll;
            const float top = oy + 1.5f * fs, bot = o.y + hAll - 1.5f * fs;
            const double F = 6000.0, L0 = 0.0, L1 = 4.0;
            auto xOf = [&](double f) { return (float)(x0 + (x1 - x0) * f / F); };
            auto yOf = [&](double hz) { return (float)(bot - (bot - top) * (std::clamp(std::log10((std::max)(hz, 1e-3)), L0, L1) - L0) / (L1 - L0)); };
            text(x0, oy + 0.2f * fs, p.text, ui_text::T("Spectrum of the modulation (peak deviation per line)"), 0.0f, 0.0f);
            dl->AddRectFilled(ImVec2(x0, top), ImVec2(x1, bot), p.bg);
            for (int k = 0; k <= 4; k++) {
                const double v = std::pow(10.0, k);
                dl->AddLine(ImVec2(x0, yOf(v)), ImVec2(x1, yOf(v)), p.grid);
                snprintf(b, sizeof(b), v >= 1000.0 ? "%.0f kHz" : "%.0f Hz", v >= 1000.0 ? v / 1000.0 : v);
                text(x0 - 0.3f * fs, yOf(v), p.text, b, 1.0f, 0.5f);
            }
            for (int k = 0; k <= 6; k++) {
                dl->AddLine(ImVec2(xOf(1000.0 * k), top), ImVec2(xOf(1000.0 * k), bot), p.grid);
                snprintf(b, sizeof(b), k == 6 ? "%d kHz" : "%d", k);
                text(xOf(1000.0 * k), bot + 0.15f * fs, p.text, b, k == 0 ? 0.0f : k == 6 ? 1.0f : 0.5f, 0.0f);
            }
            if (have && (int)fmSpec.hz.size() == fm::Spectrum::BINS) {
                // one point per pixel column: the largest line
                std::vector<ImVec2> pt;
                const int px = (std::max)(2, (int)(x1 - x0));
                pt.reserve(px);
                for (int i = 0; i < px; i++) {
                    int k0 = (int)((int64_t)i * (fm::Spectrum::BINS - 1) / px), k1 = (std::max)(k0 + 1, (int)((int64_t)(i + 1) * (fm::Spectrum::BINS - 1) / px));
                    float v = 0.0f;
                    for (int k = k0; k < k1; k++) { v = (std::max)(v, fmSpec.hz[k]); }
                    pt.push_back(ImVec2(x0 + i, yOf(v)));
                }
                dl->AddPolyline(pt.data(), (int)pt.size(), cVal, 0, 1.4f);
                if (t.ctcssValid) {
                    dl->AddLine(ImVec2(xOf(t.ctcssHz), top), ImVec2(xOf(t.ctcssHz), bot), cWarn);
                    snprintf(b, sizeof(b), "CTCSS %.1f Hz", t.ctcssHz);
                    text(xOf(t.ctcssHz) + 0.3f * fs, top + 0.2f * fs, p.text, b, 0.0f, 0.0f);
                }
            }
            dl->AddRect(ImVec2(x0, top), ImVec2(x1, bot), p.border);
        }
        ImGui::Spacing();
        if (have) {
            std::string s = fmSubText(t);
            tw::Text("%s", s.empty() ? ui_text::T("no CTCSS / DCS") : s.c_str());
            if (t.peakValid) { tw::SameTextColored(tc::val(), "%s +%.0f / -%.0f Hz | C/N %.1f dB | %.1f s", ui_text::T("peak deviation"), t.devPos(), t.devNeg(), t.cnrDb, t.endT - t.startT); }
            else { tw::SameTextColored(tc::val(), "C/N %.1f dB | %.1f s", t.cnrDb, t.endT - t.startT); }
        }
        else { tw::Text("--"); }   // the line stays: the height must not change with a new transmission
        tw::TextDisabled("%s", ui_text::T("Red lines: permissible deviation of the channel raster (EN 300 086 table 3)."));
    }

    // list of the transmissions in the main area
    void drawFmDetails(float w) {
        TetraFmReceiver::Snapshot sn = fmRx.get();
        instHeader(ui_text::T("FM transmissions"), w);
        if (ImGui::SmallButton(ui_text::L("Clear", "_fm_clear_" + name).c_str())) { fmRx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        if (!ImGui::BeginTable(CONCAT("##_fm_log_", name), 8, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        const char* hd[8] = { "Time", "Duration", "Signalling", "Peak deviation", "Carrier", "dBFS", "C/N", "Tone" };
        for (const char* h : hd) { ImGui::TableSetupColumn(ui_text::T(h)); }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const fm::Transmission& t = it->tx;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(dmoClock(it->start).c_str());
            ImGui::TableSetColumnIndex(1); ImGui::Text("%.1f s", t.endT - t.startT);
            ImGui::TableSetColumnIndex(2);
            std::string s = fmSubText(t);
            ImGui::TextUnformatted(s.empty() ? "--" : s.c_str());
            ImGui::TableSetColumnIndex(3);
            if (t.peakValid) { ImGui::TextColored(t.devPeak() - t.noisePeakHz > fm::mpfdHz(t.raster) ? tc::bad() : ImGui::GetStyleColorVec4(ImGuiCol_Text), "+%.0f / -%.0f Hz", t.devPos(), t.devNeg()); }
            else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(4); ImGui::Text("%+.0f Hz%s", t.carrierRef(), t.carrierValid ? "" : "*");
            ImGui::TableSetColumnIndex(5); ImGui::Text("%.1f", t.levelDbfs);
            ImGui::TableSetColumnIndex(6); ImGui::Text("%.1f dB", t.cnrDb);
            ImGui::TableSetColumnIndex(7);
            if (t.burst.valid) { ImGui::Text("%.0f Hz", t.burst.freq); }
            else if (t.tone.valid) { ImGui::Text("%.0f Hz", t.tone.freq); }
            else { ImGui::TextDisabled("--"); }
        }
        ImGui::EndTable();
    }

    // ---------------- DMR ----------------
    // settings page "DMR receiver"
    void drawDmrSettings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        tw::TextColored(tc::warn(), "%s", ui_text::T("DMR is experimental: the measurements are not yet checked with real DMR transmitters."));
        ImGui::Spacing();
        bool ch = false;
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x);
        if (tw::Toggle(ui_text::L("Play speech", "_inst_dmrvoice_" + name).c_str(), &dmrVoice)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Speech of unencrypted calls to the audio output.\n"
                                               "Display and measurements do not depend on it."));
        }
        if (dmrVoice) {
            static const char* tips[3] = { nullptr, nullptr, nullptr };
            tips[0] = ui_text::T("The call that came first is played to its end, whatever its time slot.");
            std::string items = std::string(ui_text::T("First call")) + '\0' + ui_text::T("Slot 1") + '\0' + ui_text::T("Slot 2") + '\0';
            if (tw::Segmented(CONCAT("_inst_dmrslot_", name), &dmrSlot, items.c_str(), tips)) { ch = true; }
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, "TS 102 361-1 / EN 300 113");
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_dmrpk_" + name).c_str(), &dmrPowerKnown)) { ch = true; }
        if (dmrPowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_dmrpw_", name), &dmrPowerDbm, 1.0f, 3.0f, "%.1f")) { dmrPowerDbm = std::clamp(dmrPowerDbm, -30.0f, 60.0f); ch = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power of the DMR transmitter during its bursts at its antenna (e.g. 37 dBm for 5 W).\n"
                                               "The limits outside the time slot (-57 dBm), in the adjacent channel (-37 dBm) and\n"
                                               "for transients (-27 dBm) are absolute: over the air only this value converts them."));
        }
        if (ch) {
            config.acquire();
            config.conf[name]["dmrVoice"] = dmrVoice;
            config.conf[name]["dmrSlot"] = dmrSlot;
            config.conf[name]["dmrPowerKnown"] = dmrPowerKnown;
            config.conf[name]["dmrPowerDbm"] = dmrPowerDbm;
            config.release(true);
            dmrRx.setVoice(dmrVoice, dmrSlot);
        }
        ImGui::Spacing();
        tw::TextDisabled("%s", ui_text::T("The standards are for land mobile radio; amateur radio equipment is not subject\n"
                                          "to them: reference only. Carrier and clock are judged only with an external reference\n"
                                          "or a calibrated SDR (page Calibration & reference)."));
    }

    // radio ID with the call sign when the name list knows it
    std::string dmrIdText(uint32_t id) {
        std::string call, info;
        describeSsi(id, TetraSubscriber::KIND_INDIVIDUAL, call, info);
        return std::to_string(id) + (call.empty() ? "" : " " + call);
    }
    std::string dmrWhoText(const dmr::Transmission& t) {
        uint32_t s = 0, d = 0;
        bool g = false;
        if (!t.addresses(s, d, g)) { return ui_text::T("address not yet known"); }
        return dmrIdText(s) + " > " + (g ? "TG " + std::to_string(d) : dmrIdText(d));
    }
    static const char* dmrKindText(const dmr::Transmission& t) {
        switch (t.kind) {
        case dmr::K_VOICE: return t.encrypted ? "speech, encrypted" : "speech";
        case dmr::K_DATA: return "data";
        default: break;
        }
        if (t.csbkFid != 0) { return "control block (manufacturer)"; }
        switch (t.csbko) {   // TS 102 361-2 table B.1
        case 0x04: return "call request";
        case 0x05: return "call answer";
        case 0x07: return "channel timing";
        case 0x26: return "negative answer";
        case 0x38: return "repeater activation";
        case 0x3D: return "data announced";
        default: return "control block";
        }
    }
    static const char* dmrSrcText(int src) {
        switch (src) {
        case dmr::SRC_BS: return "repeater";
        case dmr::SRC_MS: return "radio (simplex or uplink)";
        default: return "radio (TDMA direct mode)";
        }
    }
    static const char* dmrEndText(const dmr::Transmission& t) {
        switch (t.endReason) {
        case 1: return "terminator";
        case 2: return "signal lost";
        case 3: return "new transmission";
        default: return "";
        }
    }

    // compact block (side panel of the instrument view): what is on the channel and in
    // both time slots; meas: short, the measured values follow
    void drawDmrCompact(float w, bool meas = false) {
        TetraDmrReceiver::Snapshot sn = dmrRx.get();
        if (!ImGui::BeginTable(CONCAT("##_inst_dmr_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        lbl("Channel");
        const TetraDmrReceiver::Call* n = sn.newest();
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!n && !sn.m.valid) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (!sn.active) { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        else {
            const int src = n && n->tx.active ? n->tx.src : sn.m.src, cc = n && n->tx.active ? n->tx.cc : sn.m.cc;
            if (cc >= 0) { ImGui::TextColored(tc::good(), "%s | CC %d", ui_text::T(dmrSrcText(src)), cc); }
            else { ImGui::TextColored(tc::good(), "%s", ui_text::T(dmrSrcText(src))); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Told by the SYNC pattern of the bursts (TS 102 361-1 table 9.2). CC: colour code.")); }
        }
        // both slots of a repeater or of the direct mode, else the one transmission heard
        for (int s = 0; s < 3; s++) {
            const TetraDmrReceiver::Call& c = sn.call[s];
            if (s == 0 ? !c.valid || n != &c : n == &sn.call[0]) { continue; }
            lbl(s == 0 ? "Call" : s == 1 ? "Slot 1" : "Slot 2");
            if (!c.valid) { ImGui::TextDisabled("--"); continue; }
            const ImVec4 col = !c.tx.active ? tc::grey() : c.tx.encrypted ? tc::warn() : tc::good();
            ImGui::TextColored(col, "%s", dmrWhoText(c.tx).c_str());
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s\n%s", ui_text::T(dmrKindText(c.tx)), dmoClock(c.start).c_str()); }
        }
        if (n && !meas) {
            const dmr::Transmission& t = n->tx;
            const ImVec4 c = t.active ? tc::val() : tc::grey();
            lbl("Type");
            ImGui::TextColored(t.encrypted ? tc::warn() : c, "%s%s", ui_text::T(dmrKindText(t)), t.kind == dmr::K_VOICE && t.lcValid && t.lc.emergency() ? (std::string(" | ") + ui_text::T("EMERGENCY")).c_str() : "");
            uint32_t s = 0, d = 0;
            bool g = false;
            if (t.addresses(s, d, g) && g) {
                std::string tg;
                if (radioid.lookupGroup(d, tg)) { lbl("Talk group"); ImGui::TextColored(c, "%s", tg.c_str()); }
            }
            if (!t.alias.empty()) { lbl("Alias"); ImGui::TextColored(c, "%s", t.alias.c_str()); }
            lbl("Duration");
            ImGui::TextColored(c, "%.1f s", t.endT - t.startT + 0.03);
            if (t.bitsTotal > 0) {
                lbl("BER");
                ImGui::TextColored(c, "%.2f %%", 100.0 * t.ber());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Bit errors before the correction: SYNC, slot type, embedded signalling, control and\n"
                                                       "data blocks and the protected bits of the speech frames."));
                }
            }
            lbl("Level");
            ImGui::TextColored(c, "%.1f dBFS", t.levelDbfs());
            lbl("Carrier");
            ImGui::TextColored(c, "%+.0f Hz* | %s %.0f Hz", t.freqHz(), ui_text::T("dev."), t.devHz());
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Mean frequency of the transmitter against the VFO, including the SDR's own error\n"
                                                   "(indicative, *), and deviation of the outer symbols (nominal 1944 Hz)."));
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // transmitter measurements (TS 102 361-1 chapter 10, EN 300 113) of the transmitter
    // measured last: a repeater as a whole, a radio per transmission
    void drawDmrMeasTable(float w) {
        TetraDmrReceiver::Snapshot sn = dmrRx.get();
        const fsk4::MeasResult& m = sn.m.meas;
        const dmr::BurstRf& r = sn.m.rf;
        const bool have = sn.m.valid && m.valid();
        const bool tone = sn.toneT != 0 && sn.tone.valid && difftime(time(nullptr), sn.toneT) < 30.0;
        instHeader(ui_text::T("DMR transmitter"), w, ui_text::T("untested"));
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Measurements checked with generated signals only, not yet with real DMR transmitters.\nClause numbers: TS 102 361-1 V2.7.1 (10.x), EN 300 113 V3.1.1 (7.x).")); }
        if (!have && !tone) { tw::TextDisabled("%s", ui_text::T("no DMR bursts measured yet")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_dmrmeas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        char lim[48];
        const double fMHz = mainVfoFreq() / 1e6;
        auto carrierRow = [&](const char* label, double hz, bool bs) {
            const double tol = dmr::freqTolPpm(bs, mainVfoFreq()), tolHz = tol * fMHz;
            snprintf(lim, sizeof(lim), "±%.0f Hz", tolHz);
            measRow(label, freqRef == 0 || fMHz <= 0.0 ? ST_NONE : std::fabs(hz) <= tolHz ? ST_OK : ST_BAD, freqRef == 0 ? ui_text::T("indicative") : lim, "%+.0f Hz (%+.2f ppm)", hz, fMHz > 0.0 ? hz / fMHz : 0.0);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Mean frequency of the bursts against the tuned frequency. Limit at %.4f MHz:\n"
                                             "+-%.2f ppm = +-%.0f Hz (%s).\nJudged only with an external reference or a calibrated SDR."),
                                  fMHz, tol, tolHz, ui_text::T(bs ? "base station, table 10.1" : "mobile station, table 10.2"));
            }
        };
        if (have) {
            const bool bs = sn.m.src == dmr::SRC_BS;
            measSection(bs ? "repeater" : sn.m.srcId ? dmrIdText(sn.m.srcId).c_str() : "radio, ID not known");
            ImGui::TableSetColumnIndex(1);
            ImGui::Text("CC %d | %d %s", sn.m.cc, m.nFrames, ui_text::T("bursts"));
            carrierRow("Carrier 10.1.3", m.carrierHz, bs);
            measRow("Deviation outer", ST_NONE, "1944 Hz", "%.0f Hz (%+.1f %%)", m.devOuter, 100.0 * (m.devOuter / dmr::DEV_OUTER_HZ - 1.0));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Half the distance between the mean symbol centres of +3 and -3 after the receive\n"
                                             "RRC filter (nominal 1944 Hz, 10.2.2.1; inner symbols 648 Hz). The standard gives\n"
                                             "a tolerance only for the test signal +3 +3 -3 -3: no verdict in traffic.\n"
                                             "Levels against the carrier: -3 %.0f, -1 %.0f, +1 %.0f, +3 %.0f Hz."),
                                  m.level[0], m.level[1], m.level[2], m.level[3]);
            }
            measRow("Deviation inner", ST_NONE, "648 Hz", "%.0f Hz (%+.1f %%)", m.devInner, 100.0 * (m.devInner / dmr::DEV_INNER_HZ - 1.0));
            measRow("FSK error", ST_NONE, ui_text::T("no limit"), "%.1f %%", m.fskErrPct);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Rms deviation of the symbol centres from the ideal levels fitted per burst, in % of\n"
                                                   "the outer deviation. Not defined in the DMR standard (indicative)."));
            }
            // time base: only of mobile stations; standard error at most half the limit
            const double ct = dmr::clockTolPpm(sn.m.src);
            snprintf(lim, sizeof(lim), "±%.0f ppm", ct);
            if (!m.rateValid) { measRow(bs ? "Symbol clock" : "Time base 10.1.4", ST_NONE, bs ? "" : lim, "--"); }
            else {
                const bool judge = !bs && freqRef != 0 && m.rateSdPpm <= 0.5 * ct;
                measRow(bs ? "Symbol clock" : "Time base 10.1.4", !judge ? ST_NONE : std::fabs(m.ratePpm) <= ct ? ST_OK : ST_BAD, bs ? ui_text::T("no limit") : freqRef == 0 ? ui_text::T("indicative") : lim, "%+.2f ppm (%.0f s)", m.ratePpm, m.rateSpanS);
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Clock of the time slots against that of the SDR, from the position of the bursts;\n"
                                             "standard error %.2f ppm. Limit for radios +-2 ppm, with TDMA direct mode +-1 ppm.\n"
                                             "A radio in step with a repeater follows its clock. Judged only with an external\n"
                                             "reference or a calibrated SDR."), m.rateSdPpm);
            }
            // ---- burst (10.2.3) ----
            if (r.powerValid) {
                const bool en = r.bursts >= 10;
                measRow("Power in the slot 10.2.3", !en ? ST_NONE : r.inMin >= dmr::MASK_LO_DB && r.inMax <= dmr::MASK_HI_DB ? ST_OK : ST_BAD, "-3 / +1 dB", "%+.1f / %+.1f dB", r.inMin, r.inMax);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Smallest and largest power over the 27.5 ms of the symbols against their mean (0 dBp,\n"
                                                 "figure 10.3), averaged over %d bursts; the 0.15 ms at both ends are left out."), r.bursts);
                }
                const bool sides = r.sides[0] >= 5 || r.sides[1] >= 5;
                if (sides) {
                    measRow("Ramps 10.2.3", r.rampMax <= dmr::MASK_RAMP_DB ? ST_OK : ST_BAD, "+4 dB", "%+.1f dB", r.rampMax);
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Largest power in the 1.5 ms before and after the symbols (figure 10.3).")); }
                    const bool rxLim = !r.floorValid || r.outMax < r.floorDb + fsk4::EN113_LIMITED_DB;
                    const double ol = dmr::MASK_OUT_DBM - (double)dmrPowerDbm;
                    int st = ST_NONE;
                    if (dmrPowerKnown) { st = r.outMax <= ol ? ST_OK : rxLim ? ST_NONE : ST_BAD; }
                    if (dmrPowerKnown) { snprintf(lim, sizeof(lim), "%.0f dB", ol); }
                    measRow("Outside slot 10.2.3", st, rxLim && st == ST_NONE ? ui_text::T("receiver") : dmrPowerKnown ? lim : "-57 dBm", "%.1f dB", r.outMax);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("Largest power beyond the ramps up to 17.5 ms from the middle of the slot, while the\n"
                                                     "other slot is free. Limit -57 dBm, for a verdict enter the transmit power (page DMR).\n"
                                                     "Noise of the receiver %.1f dB: within 10 dB of it the value is that of the receiver."), r.floorValid ? r.floorDb : 0.0);
                    }
                }
                else { measRow("Outside slot 10.2.3", ST_NONE, "", "%s", en ? ui_text::T("other slot in use") : "--"); }
            }
            if (r.courseValid) {
                measRow("Freq. in burst 10.2.3", bs ? ST_NONE : std::fabs(r.courseMax) <= dmr::FREQ_COURSE_HZ ? ST_OK : ST_BAD, "±100 Hz", "%+.0f Hz", r.courseMax);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Largest offset from the mean frequency of the burst without the modulation (10.2.3.4),\n"
                                                 "at %+.1f ms from the middle of the slot: known symbols subtracted, mean over 8 symbols\n"
                                                 "and %d bursts."), r.courseAtMs, r.courseBursts);
                }
            }
            drawDmrRfRows(r);
        }
        if (tone) {
            const dmr::ToneResult& t = sn.tone;
            measSection(ui_text::T("Test signal +3 +3 -3 -3 (10.2.2.3)"));
            for (int k = 0; k < 2; k++) {
                const double v = k ? t.neg : t.pos;
                measRow(k ? "Negative peak" : "Positive peak", std::fabs(v / dmr::TONE_HZ - 1.0) <= dmr::TONE_TOL ? ST_OK : ST_BAD, "2474 - 3024 Hz", "%.0f Hz (%+.1f %%)", v, 100.0 * (v / dmr::TONE_HZ - 1.0));
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Peak deviation of the 1.2 kHz tone that the test signal gives: 2749 Hz +-10 %%\n"
                                                 "to both sides. Mean, 1.2, 2.4 and 3.6 kHz after an FM demodulator, %.1f s;\n"
                                                 "2nd harmonic %.1f %%."), t.seconds, t.h2Pct);
                }
            }
            carrierRow("Carrier (tone)", t.carrierHz, false);
        }
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
    }
    // adjacent channel power, transients and switching against EN 300 113 (reference)
    void drawDmrRfRows(const dmr::BurstRf& r) {
        const fsk4::RfResult& rf = r.rf;
        if (rf.frames < 5) { return; }
        measSection(ui_text::T("EN 300 113 (reference)"));
        double acpLim = fsk4::EN113_ACP_DBC, trLim = fsk4::EN113_TRANS_DBC;
        if (dmrPowerKnown) {
            acpLim = (std::max)(acpLim, fsk4::EN113_ACP_DBM - (double)dmrPowerDbm);
            trLim = (std::max)(trLim, fsk4::EN113_TRANS_DBM - (double)dmrPowerDbm);
        }
        char lim[48];
        const double adj = rf.acpAdj(), alt = rf.acpAlt();
        const double fAdj = (std::max)(rf.floorDbc[1], rf.floorDbc[2]), fAlt = (std::max)(rf.floorDbc[0], rf.floorDbc[3]);
        // close to the noise of the receiver neither kept nor exceeded can be told
        const bool lim1 = !rf.floorValid || adj < fAdj + fsk4::EN113_LIMITED_DB, lim2 = !rf.floorValid || alt < fAlt + fsk4::EN113_LIMITED_DB;
        const bool bad = (adj > acpLim && !lim1) || (alt > acpLim && !lim2), good = adj <= acpLim && alt <= acpLim;
        if (!rf.floorValid) { snprintf(lim, sizeof(lim), "%s", ui_text::T("no noise value")); }
        else if (!bad && !good) { snprintf(lim, sizeof(lim), "%s", ui_text::T("receiver")); }
        else { snprintf(lim, sizeof(lim), "%.0f dBc", acpLim); }
        measRow("Adjacent channel 7.4", bad ? ST_BAD : good ? ST_OK : ST_NONE, lim, "%.1f / %.1f dBc", adj, alt);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Power through the filter of EN 300 113 annex C at +-12.5 kHz (adjacent) and +-25 kHz\n"
                                         "(alternate) from the tuned frequency, during the bursts, against the same filter on\n"
                                         "the transmitter: -12.5 %.1f / +12.5 %.1f, -25 %.1f / +25 %.1f dBc over %d bursts.\n"
                                         "Limit -60 dBc, not below -37 dBm (7.4.3). Noise of the receiver %.1f dBc.\n"
                                         "Ideal DMR gives about -62 dBc; 870 Hz carrier offset alone makes it -54 dBc.\n"
                                         "Amateur radio equipment is not subject to EN 300 113: reference only."),
                              rf.acpDbc[1], rf.acpDbc[2], rf.acpDbc[0], rf.acpDbc[3], rf.frames, rf.floorValid ? fAdj : 0.0);
        }
        if (rf.transValid()) {
            const double tr = rf.trans();
            const bool limT = !rf.floorValid || tr < rf.transFloorDbc + fsk4::EN113_LIMITED_PEAK_DB;
            // the bursts are modulated while the power rises: peaks of the modulation itself
            const bool mod = tr > trLim && tr < rf.modPeakDbc + 3.0;
            const int st = tr <= trLim ? ST_OK : limT || mod ? ST_NONE : ST_BAD;
            snprintf(lim, sizeof(lim), "%.0f dBc", trLim);
            measRow("Transients 7.9", st, st != ST_NONE ? lim : limT ? ui_text::T("receiver") : ui_text::T("modulation"), "%.1f dBc", tr);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Peak through the annex C filter at +-12.5 kHz within 5 ms around switching on and off\n"
                                             "(largest of all bursts): on %s, off %s dBc. Limit -50 dBc, not below\n"
                                             "-27 dBm (7.9.4.2.1). Peaks of the modulation alone %.1f dBc: a value within 3 dB of\n"
                                             "them comes from the modulation, not from switching, and is not judged."),
                                  rf.onValid ? fmtDb((std::max)(rf.onDbc[0], rf.onDbc[1])).c_str() : "--",
                                  rf.offValid ? fmtDb((std::max)(rf.offDbc[0], rf.offDbc[1])).c_str() : "--", rf.modPeakDbc);
            }
        }
        if (r.rampValid[0] || r.rampValid[1]) {
            // the power curve must be clean down to -30 dB
            const bool clean = r.floorValid && r.floorDb < -42.0;
            bool ok = true;
            for (int k = 0; k < 2; k++) { if (r.rampValid[k] && (r.rampMs[k] < dmr::RAMP_MIN_MS || !r.monotonic[k])) { ok = false; } }
            const double f = (std::max)(r.rampFreqHz[0], r.rampFreqHz[1]);
            if (r.rampFreqValid && f > dmr::RAMP_FREQ_HZ) { ok = false; }
            char b[2][16];
            for (int k = 0; k < 2; k++) { if (r.rampValid[k]) { snprintf(b[k], sizeof(b[k]), "%.2f", r.rampMs[k]); } else { snprintf(b[k], sizeof(b[k]), "--"); } }
            measRow("Switching on/off 7.9.4", !clean ? ST_NONE : ok ? ST_OK : ST_BAD, clean ? "≥ 0.10 ms" : ui_text::T("receiver"), "%s / %s ms", b[0], b[1]);
            if (ImGui::IsItemHovered()) {
                char fb[24];
                if (r.rampFreqValid) { snprintf(fb, sizeof(fb), "%.0f Hz", f); } else { snprintf(fb, sizeof(fb), "--"); }
                ImGui::SetTooltip(ui_text::T("Time between -30 dB and -6 dB of the power, shortest of all bursts (7.9.4.1: at least\n"
                                             "0.10 ms). In between the power must not turn back: on %s, off %s.\n"
                                             "Largest offset from the carrier above -30 dB, modulation included: %s (limit 6250 Hz)."),
                                  ui_text::T(r.monotonic[0] ? "kept" : "turns back"), ui_text::T(r.monotonic[1] ? "kept" : "turns back"), fb);
            }
        }
    }

    void drawDmrMod(float w) {
        if (dmrRx.getEye(dmrEye, dmrEyeSerial)) { dmrEyeSerial = dmrEye.serial; }
        TetraDmrReceiver::Snapshot sn = dmrRx.get();
        Fsk4Look k;
        k.outerHz = (float)dmr::DEV_OUTER_HZ;
        k.alpha = 0.2;
        k.filterTitle = "Transmit filter 10.2.2.2 (against 0 Hz)";
        k.none = "no DMR bursts measured yet";
        k.units = "bursts";
        k.foot = "Eye: RRC output of the last bursts against the carrier of each burst. No limits for these values in the DMR standard.";
        k.who = sn.m.src == dmr::SRC_BS ? std::string(ui_text::T("repeater")) : sn.m.srcId ? dmrIdText(sn.m.srcId) : std::string("--");
        draw4fskMod(w, dmrEye, sn.m.meas, k);
    }

    // main view "Burst (time slot)": power against time with the mask of figure 10.3 and
    // the frequency without the modulation
    void drawDmrBurst(float w) {
        TetraDmrReceiver::Snapshot sn = dmrRx.get();
        const dmr::BurstRf& r = sn.m.rf;
        TetraConstellationView::Palette p;
        {
            ImVec4 c;
            auto take = [&](const char* key, ImU32& dst) { if (gui::themeManager.getExtraColor(key, c)) { dst = ImGui::ColorConvertFloat4ToU32(c); } };
            take("ConstellationBg", p.bg);
            take("ConstellationBorder", p.border);
            take("ConstellationGrid", p.grid);
            take("ConstellationText", p.text);
        }
        const float fs = ImGui::GetFontSize();
        const float hAll = mainFlex(20.0f * fs, (std::min)(w * 0.8f, 48.0f * fs), 2.0f);
        ImVec2 o = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(w, hAll));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float x0 = o.x + ImGui::CalcTextSize("+200 Hz").x + 0.6f * fs, x1 = o.x + w - 0.3f * fs;
        ImU32 cBad = ImGui::ColorConvertFloat4ToU32(tc::bad()), cVal = ImGui::ColorConvertFloat4ToU32(tc::val()), cWarn = ImGui::ColorConvertFloat4ToU32(tc::warn());
        auto text = [&](float x, float y, ImU32 c, const char* s, float ax, float ay) {
            ImVec2 ts = ImGui::CalcTextSize(s);
            dl->AddText(ImVec2(x - ax * ts.x, y - ay * ts.y), c, s);
        };
        char b[64];
        const double T = 17.5;
        auto xOf = [&](double ms) { return (float)(x0 + (x1 - x0) * (ms + T) / (2.0 * T)); };
        auto grid = [&](float top, float bot) {
            dl->AddRectFilled(ImVec2(x0, top), ImVec2(x1, bot), p.bg);
            for (int t = -15; t <= 15; t += 5) {
                dl->AddLine(ImVec2(xOf(t), top), ImVec2(xOf(t), bot), p.grid);
                snprintf(b, sizeof(b), t == 15 ? "%+d ms" : "%+d", t);
                text(xOf(t), bot + 0.15f * fs, p.text, t == 0 ? "0" : b, 0.5f, 0.0f);
            }
        };
        const bool bs = sn.m.valid && sn.m.src == dmr::SRC_BS;
        // ---- power, dB against the mean over the symbols ----
        {
            const float top = o.y + 1.5f * fs, bot = o.y + 0.6f * hAll - 1.6f * fs;
            const double Y0 = 10.0, Y1 = -80.0;
            auto yOf = [&](double db) { return (float)(top + (bot - top) * (Y0 - std::clamp(db, Y1, Y0)) / (Y0 - Y1)); };
            text(x0, o.y + 0.2f * fs, p.text, ui_text::T("Power in the time slot, mean over the bursts (figure 10.3)"), 0.0f, 0.0f);
            grid(top, bot);
            for (int db = 0; db >= -80; db -= 20) {
                dl->AddLine(ImVec2(x0, yOf(db)), ImVec2(x1, yOf(db)), p.grid);
                snprintf(b, sizeof(b), "%d dB", db);
                text(x0 - 0.3f * fs, yOf(db), p.text, b, 1.0f, 0.5f);
            }
            const double B = dmr::MASK_HALF_MS, C = B + dmr::MASK_RAMP_MS;
            auto line = [&](double ta, double da, double tb, double db) { dl->AddLine(ImVec2(xOf(ta), yOf(da)), ImVec2(xOf(tb), yOf(db)), cBad, 1.5f); };
            const double outLim = dmrPowerKnown ? dmr::MASK_OUT_DBM - (double)dmrPowerDbm : Y1;
            line(-B, 1.0, B, 1.0);
            line(-B, -3.0, B, -3.0);
            for (double s : { -1.0, 1.0 }) {
                line(s * B, 1.0, s * B, 4.0);
                line(s * B, -3.0, s * B, Y1);
                line(s * B, 4.0, s * C, 4.0);
                line(s * C, 4.0, s * C, outLim);
                if (dmrPowerKnown) { line(s * C, outLim, s * T, outLim); }
            }
            if (r.powerValid) {
                if (r.floorValid) {
                    const float yn = yOf(r.floorDb);
                    for (float x = x0; x < x1; x += 6.0f) { dl->AddLine(ImVec2(x, yn), ImVec2((std::min)(x + 3.0f, x1), yn), cWarn); }
                }
                std::vector<ImVec2> pt;
                auto flush = [&]() { if (pt.size() > 1) { dl->AddPolyline(pt.data(), (int)pt.size(), cVal, 0, 1.6f); } pt.clear(); };
                for (int i = 0; i < dmr::BurstRf::PTS; i++) {
                    if (r.curve[i] < -500.0f) { flush(); continue; }
                    pt.push_back(ImVec2(xOf((i - dmr::BurstRf::PTS / 2) * dmr::BurstRf::STEP_MS), yOf(r.curve[i])));
                }
                flush();
            }
            else {
                const char* t = bs ? "A repeater transmits without gaps: no burst mask" : "no DMR bursts measured yet";
                text(0.5f * (x0 + x1), 0.5f * (top + bot), p.text, ui_text::T(t), 0.5f, 0.5f);
            }
            dl->AddRect(ImVec2(x0, top), ImVec2(x1, bot), p.border);
        }
        // ---- frequency over the burst, +-200 Hz (more when needed) ----
        {
            const float oy = o.y + 0.6f * hAll, top = oy + 1.5f * fs, bot = o.y + hAll - 1.5f * fs;
            const double F = r.courseValid ? (std::max)(200.0, std::ceil(std::fabs(r.courseMax) * 1.2 / 100.0) * 100.0) : 200.0;
            auto yOf = [&](double hz) { return (float)(0.5 * (top + bot) - 0.5 * (bot - top) * std::clamp(hz / F, -1.0, 1.0)); };
            text(x0, oy + 0.2f * fs, p.text, ui_text::T("Frequency without the modulation, against its mean (10.2.3.4)"), 0.0f, 0.0f);
            grid(top, bot);
            for (double f : { -F, -100.0, 0.0, 100.0, F }) {
                const bool l = std::fabs(f) == 100.0;
                dl->AddLine(ImVec2(xOf(l ? -dmr::MASK_HALF_MS : -T), yOf(f)), ImVec2(xOf(l ? dmr::MASK_HALF_MS : T), yOf(f)), l ? cBad : p.grid, l ? 1.5f : 1.0f);
                snprintf(b, sizeof(b), f == 0.0 ? "0 Hz" : "%+.0f Hz", f);
                text(x0 - 0.3f * fs, yOf(f), p.text, b, 1.0f, f == F ? 0.2f : f == -F ? 0.8f : 0.5f);
            }
            if (r.courseValid) {
                ImVec2 pt[dmr::BurstRf::COURSE];
                int n = 0;
                for (int q = 3; q < dmr::BurstRf::COURSE - 3; q++) { pt[n++] = ImVec2(xOf((q - 65.5) / 4.8), yOf(r.course[q])); }
                dl->AddPolyline(pt, n, cVal, 0, 1.8f);
            }
            dl->AddRect(ImVec2(x0, top), ImVec2(x1, bot), p.border);
        }
        ImGui::Spacing();
        if (sn.m.valid) {
            tw::Text("%s", bs ? ui_text::T("repeater") : sn.m.srcId ? dmrIdText(sn.m.srcId).c_str() : ui_text::T("radio, ID not known"));
            if (r.powerValid) { tw::SameTextColored(tc::val(), "%s %+.1f / %+.1f dB | %d %s", ui_text::T("power in the slot"), r.inMin, r.inMax, r.bursts, ui_text::T("bursts")); }
            else { tw::SameTextColored(tc::val(), "%d %s", r.courseBursts, ui_text::T("bursts")); }
        }
        else { tw::Text("--"); }
        tw::TextDisabled("%s", ui_text::T("Red lines: TS 102 361-1 figure 10.3 and +-100 Hz. The limit outside the slot (-57 dBm) needs the transmit power (settings page DMR)."));
    }

    // list of the transmissions in the main area
    void drawDmrDetails(float w) {
        TetraDmrReceiver::Snapshot sn = dmrRx.get();
        instHeader(ui_text::T("DMR transmissions"), w, ui_text::T("untested"));
        if (ImGui::SmallButton(ui_text::L("Clear", "_dmr_clear_" + name).c_str())) { dmrRx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        // level and carrier only where there is room for them
        const bool wide = w > 46.0f * ImGui::GetFontSize();
        if (!ImGui::BeginTable(CONCAT("##_dmr_log_", name), wide ? 11 : 9, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        for (const char* h : { "Time", "Duration", "Slot", "CC", "Source", "Destination", "Type", "dBFS", "Carrier", "BER", "End" }) {
            if (wide || (strcmp(h, "dBFS") != 0 && strcmp(h, "Carrier") != 0)) { ImGui::TableSetupColumn(ui_text::T(h)); }
        }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const dmr::Transmission& t = it->tx;
            uint32_t s = 0, d = 0;
            bool g = false;
            const bool ad = t.addresses(s, d, g);
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(dmoClock(it->start).c_str());
            ImGui::TableSetColumnIndex(1); ImGui::Text("%.1f s", t.endT - t.startT + 0.03);
            ImGui::TableSetColumnIndex(2); if (t.slot) { ImGui::Text("%d", t.slot); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(3); if (t.cc >= 0) { ImGui::Text("%d", t.cc); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(4);
            if (ad) { ImGui::Text("%s%s", dmrIdText(s).c_str(), t.alias.empty() ? "" : (" (" + t.alias + ")").c_str()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(5);
            if (ad) { ImGui::TextUnformatted(g ? ("TG " + std::to_string(d)).c_str() : dmrIdText(d).c_str()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(6); ImGui::TextUnformatted(ui_text::T(dmrKindText(t)));
            if (wide) {
                ImGui::TableNextColumn(); ImGui::Text("%.1f", t.levelDbfs());
                ImGui::TableNextColumn(); ImGui::Text("%+.0f Hz*", t.freqHz());
            }
            ImGui::TableNextColumn(); if (t.bitsTotal) { ImGui::Text("%.2f %%", 100.0 * t.ber()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ui_text::T(dmrEndText(t)));
        }
        ImGui::EndTable();
    }

    // ---------------- C4FM (System Fusion) ----------------
    // settings page "C4FM receiver"
    void drawYsfSettings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        tw::TextColored(tc::warn(), "%s", ui_text::T("C4FM is experimental: the measurements are not yet checked with real C4FM transmitters."));
        ImGui::Spacing();
        bool ch = false;
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x);
        if (tw::Toggle(ui_text::L("Play speech", "_inst_ysfvoice_" + name).c_str(), &ysfVoice)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Speech of the modes DN, V/D type 1 and VW to the audio output.\n"
                                               "Display and measurements do not depend on it."));
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, "Yaesu 1.02 / EN 300 113");
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_ysfpk_" + name).c_str(), &ysfPowerKnown)) { ch = true; }
        if (ysfPowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_ysfpw_", name), &ysfPowerDbm, 1.0f, 3.0f, "%.1f")) { ysfPowerDbm = std::clamp(ysfPowerDbm, -30.0f, 60.0f); ch = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power of the C4FM transmitter at its antenna (e.g. 37 dBm for 5 W). The limits in the\n"
                                               "adjacent channel (-37 dBm) and for transients (-27 dBm) are absolute as well: over the\n"
                                               "air only this value converts them."));
        }
        if (ch) {
            config.acquire();
            config.conf[name]["ysfVoice"] = ysfVoice;
            config.conf[name]["ysfPowerKnown"] = ysfPowerKnown;
            config.conf[name]["ysfPowerDbm"] = ysfPowerDbm;
            config.release(true);
            ysfRx.setVoice(ysfVoice);
        }
        ImGui::Spacing();
        tw::TextDisabled("%s", ui_text::T("EN 300 113 is for land mobile radio; amateur radio equipment is not subject to it:\n"
                                          "reference only. Carrier and symbol rate are judged only with an external reference\n"
                                          "or a calibrated SDR (page Calibration & reference)."));
    }

    static const char* ysfTypeText(const ysf::Fich& f) {
        switch (f.dt()) {
        case ysf::DT_VD1: return "V/D 1";
        case ysf::DT_VD2: return "DN";
        case ysf::DT_VOICE: return "VW";
        default: return "data";
        }
    }
    static std::string ysfWhoText(const ysf::Transmission& t) {
        const std::string s = t.source(), d = t.destination();
        if (s.empty()) { return ui_text::T("call sign not yet known"); }
        return s + " > " + (d == "*" ? std::string(ui_text::T("all")) : d.empty() ? std::string("--") : d);
    }
    // repeater the transmission goes through, empty: direct
    static std::string ysfViaText(const ysf::Transmission& t) {
        if (t.csd.down.empty() && t.csd.up.empty()) { return ""; }
        if (t.csd.up.empty() || t.csd.up == t.csd.down) { return t.csd.down; }
        return t.csd.down.empty() ? t.csd.up : t.csd.up + " > " + t.csd.down;
    }
    static const char* ysfEndText(const ysf::Transmission& t) {
        switch (t.endReason) {
        case 1: return "terminator";
        case 2: return "signal lost";
        case 3: return "new transmission";
        default: return "";
        }
    }

    // compact block (side panel of the instrument view): the current or last transmission;
    // meas: short, the measured values follow
    void drawYsfCompact(float w, bool meas = false) {
        TetraYsfReceiver::Snapshot sn = ysfRx.get();
        if (!ImGui::BeginTable(CONCAT("##_inst_ysf_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        const ysf::Transmission& t = sn.cur;
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!sn.hasCur) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (!t.active) { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        else { ImGui::TextColored(tc::good(), "%s", ui_text::T(t.fich.downlink() ? "repeater" : "radio")); }
        if (sn.hasCur) {
            const ImVec4 c = t.active ? tc::val() : tc::grey();
            lbl("Call");
            ImGui::TextColored(t.active ? tc::good() : tc::grey(), "%s", ysfWhoText(t).c_str());
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", dmoClock(sn.curStart).c_str()); }
            lbl("Type");
            ImGui::TextColored(c, "%s | %s", ui_text::T(ysfTypeText(t.fich)), ui_text::T(t.fich.narrow() ? "narrow" : "wide"));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Told by the FICH of the frames (table 4-1). DN: speech and data (V/D mode type 2),\n"
                                                   "V/D 1: V/D mode type 1, VW: speech in the full rate, data: data in the full rate.\n"
                                                   "Deviation wide 2700 / 900 Hz, narrow 1350 / 450 Hz (table 3-1)."));
            }
            const std::string via = ysfViaText(t);
            if (!via.empty()) { lbl("Repeater"); ImGui::TextColored(c, "%s", via.c_str()); }
            if (!meas) {
                lbl("Squelch code");
                if (t.fich.sqlOff()) { ImGui::TextColored(c, "%s", ui_text::T("off")); } else { ImGui::TextColored(c, "%d", t.fich.sc()); }
                lbl("Duration");
                ImGui::TextColored(c, "%.1f s", t.endT - t.startT);
                if (t.bitsTotal > 0) {
                    lbl("BER");
                    ImGui::TextColored(c, "%.2f %%", 100.0 * t.ber());
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", ui_text::T("Bit errors before the correction: frame sync, FICH, data channels with a correct\n"
                                                           "check sum and the protected bits of the speech frames."));
                    }
                }
                lbl("Level");
                ImGui::TextColored(c, "%.1f dBFS", t.levelDbfs());
                lbl("Carrier");
                ImGui::TextColored(c, "%+.0f Hz* | %s %.0f Hz", t.freqHz(), ui_text::T("dev."), t.devHz());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Mean frequency of the transmitter against the VFO, including the SDR's own error\n"
                                                       "(indicative, *), and deviation of the outer symbols (nominal 2700 Hz, narrow 1350 Hz)."));
                }
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // transmitter measurements (Yaesu Amateur Radio Digital Standards 1.02 chapter 3,
    // EN 300 113) of the current or last transmission
    void drawYsfMeasTable(float w) {
        TetraYsfReceiver::Snapshot sn = ysfRx.get();
        const ysf::Transmission& t = sn.cur;
        const fsk4::MeasResult& m = t.meas;
        const fsk4::RfResult& rf = t.rf;
        instHeader(ui_text::T("C4FM transmitter"), w, ui_text::T("untested"));
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Measurements checked with generated signals only, not yet with real C4FM transmitters.\nClause numbers: Yaesu Amateur Radio Digital Standards 1.02 (3.x), EN 300 113 V3.1.1 (7.x).")); }
        if (!sn.hasCur || !m.valid()) { tw::TextDisabled("%s", ui_text::T("no C4FM frames measured yet")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_ysfmeas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        const bool narrow = t.fich.narrow(), base = t.fich.downlink();
        const double nom = ysf::devOuter(narrow);
        char lim[48];
        const std::string src = t.source();
        measSection(base ? "repeater" : src.empty() ? "radio" : src.c_str());
        ImGui::TableSetColumnIndex(1);
        ImGui::Text("%s | %d %s", ui_text::T(narrow ? "narrow" : "wide"), m.nFrames, ui_text::T("frames"));
        snprintf(lim, sizeof(lim), "%.0f Hz", nom);
        measRow("Deviation outer", ST_NONE, lim, "%.0f Hz (%+.1f %%)", m.devOuter, 100.0 * (m.devOuter / nom - 1.0));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Half the distance between the mean symbol centres of +3 and -3 after the receive\n"
                                         "RRC filter (table 3-1: wide 2700 Hz, inner 900 Hz; narrow 1350 Hz, inner 450 Hz;\n"
                                         "told by the FICH). The standard gives no tolerance: no verdict.\n"
                                         "Levels against the carrier: -3 %.0f, -1 %.0f, +1 %.0f, +3 %.0f Hz."),
                              m.level[0], m.level[1], m.level[2], m.level[3]);
        }
        snprintf(lim, sizeof(lim), "%.0f Hz", nom / 3.0);
        measRow("Deviation inner", ST_NONE, lim, "%.0f Hz (%+.1f %%)", m.devInner, 100.0 * (3.0 * m.devInner / nom - 1.0));
        {
            // noise adds to the peak: above 5 % of the limit the value is that of the receiver
            const bool noisy = t.peakNoise > 0.05 * ysf::DEV_MAX_HZ;
            measRow("Largest deviation 3.3", ST_NONE, noisy ? ui_text::T("receiver") : "4950 Hz", "%.0f Hz", t.peak());
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Largest frequency deviation from the carrier within 5 kHz audio bandwidth: up %.0f,\n"
                                             "down %.0f Hz; 4950 Hz or more in %d of %d frames. Noise of the receiver about %.0f Hz.\n"
                                             "3.3 (8) asks for less than +-4950 Hz. No verdict: an ideal transmitter with the filter\n"
                                             "of 3.2 reaches about %.0f Hz with random data."),
                                  t.peakPos, t.peakNeg, t.peakOver, t.peakFrames, t.peakNoise, ysf::DEV_IDEAL_PEAK * nom);
            }
        }
        {
            // noise of the receiver raises the value: exceeded only counts with a clean signal
            const bool clean = rf.floorValid && (std::max)(rf.floorDbc[1], rf.floorDbc[2]) < -20.0;
            const bool ok = m.fskErrPct <= ysf::MOD_ACC_PCT;
            measRow("Modulation acc. 3.3", ok ? ST_OK : clean ? ST_BAD : ST_NONE, ok || clean ? "10 %" : ui_text::T("receiver"), "%.1f %%", m.fskErrPct);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("3.3 (9) asks for a modulation accuracy of 10 % or less, but does not say how it is\n"
                                                   "measured. Here: rms deviation of the symbol centres from the ideal levels fitted per\n"
                                                   "frame, in % of the outer deviation (FSK error). Noise of the receiver adds to it."));
            }
        }
        const double fHz = mainVfoFreq(), tolHz = ysf::freqTolHz(base, fHz);
        snprintf(lim, sizeof(lim), "±%.0f Hz", tolHz);
        measRow("Carrier 7.1", freqRef == 0 || tolHz <= 0.0 ? ST_NONE : std::fabs(m.carrierHz) <= tolHz ? ST_OK : ST_BAD,
                freqRef == 0 ? ui_text::T("indicative") : tolHz <= 0.0 ? ui_text::T("no limit") : lim, "%+.0f Hz (±%.0f)", m.carrierHz, m.carrierSdHz);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Mean frequency of the frames against the tuned frequency; in brackets the spread of the\n"
                                         "frame means (from %+.0f to %+.0f Hz). The C4FM standard refers to the radio regulations;\n"
                                         "limit of EN 300 113 table 2 for 12.5 kHz here: +-%.0f Hz (%s), reference only.\n"
                                         "Judged only with an external reference or a calibrated SDR.\n"
                                         "Course over the transmission in the view 4FSK modulation."),
                              m.carrierMin, m.carrierMax, tolHz, ui_text::T(base ? "base station" : "mobile station"));
        }
        if (!m.rateValid) { measRow("Symbol rate 3.3", ST_NONE, "±5 ppm", "-- (%s)", ui_text::T("from 1 s")); }
        else {
            const bool judge = freqRef != 0 && m.rateSdPpm <= 0.5 * ysf::RATE_TOL_PPM;
            measRow("Symbol rate 3.3", !judge ? ST_NONE : std::fabs(m.ratePpm) <= ysf::RATE_TOL_PPM ? ST_OK : ST_BAD, freqRef == 0 ? ui_text::T("indicative") : "±5 ppm", "%+.2f ppm (%.0f s)", m.ratePpm, m.rateSpanS);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Symbol rate against 4800 symbols/s from the position of the frames (3.3 (7): +-5 ppm),\n"
                                             "measured against the clock of the SDR; standard error %.2f ppm. Judged only with an\n"
                                             "external reference or a calibrated SDR."), m.rateSdPpm);
            }
        }
        const fsk4::FilterResp& fr = m.filt;
        if (fr.valid) {
            measRow("Transmit filter 3.2", ST_NONE, ui_text::T("no limit"), "%+.2f / %.0f dB", fr.passDevDb, fr.stopDb);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Response of the transmitter from the symbols to its frequency over %d frames: largest\n"
                                             "deviation from the ideal RRC (alpha 0.2, 3.2 (3)) from 0 to 1.9 kHz %+.2f dB at\n"
                                             "%.1f kHz; highest response from 2.9 to 10 kHz %.1f dB at %.1f kHz. Noise of the\n"
                                             "estimate %.0f dB. The standard gives no tolerance. Curve in the view 4FSK modulation."),
                                  fr.frames, fr.passDevDb, fr.passAtHz / 1000.0, fr.stopDb, fr.stopAtHz / 1000.0, fr.noiseDb);
            }
        }
        if (m.settleValid) {
            measRow("Carrier settling", ST_NONE, ui_text::T("no limit"), "%+.0f Hz", m.settleHz);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Carrier in the first 200 ms after keying minus the carrier from 1 s on.\nCourse in the view 4FSK modulation.")); }
        }
        drawYsfRfRows(rf, narrow);
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
    }
    // adjacent channel power and transients against EN 300 113 (reference)
    void drawYsfRfRows(const fsk4::RfResult& rf, bool narrow) {
        if (rf.frames < 5) { return; }
        measSection(ui_text::T("EN 300 113 (reference)"));
        double acpLim = fsk4::EN113_ACP_DBC, trLim = fsk4::EN113_TRANS_DBC;
        if (ysfPowerKnown) {
            acpLim = (std::max)(acpLim, fsk4::EN113_ACP_DBM - (double)ysfPowerDbm);
            trLim = (std::max)(trLim, fsk4::EN113_TRANS_DBM - (double)ysfPowerDbm);
        }
        char lim[48];
        const double adj = rf.acpAdj(), alt = rf.acpAlt();
        const double fAdj = (std::max)(rf.floorDbc[1], rf.floorDbc[2]), fAlt = (std::max)(rf.floorDbc[0], rf.floorDbc[3]);
        // +-12.5 kHz: the mode itself does not keep the limit when wide, so no verdict
        const bool lim1 = !rf.floorValid || adj < fAdj + fsk4::EN113_LIMITED_DB;
        const double ideal = narrow ? ysf::ACP_IDEAL_NARROW : ysf::ACP_IDEAL_WIDE;
        if (lim1) { snprintf(lim, sizeof(lim), "%s", ui_text::T(rf.floorValid ? "receiver" : "no noise value")); }
        else { snprintf(lim, sizeof(lim), "ideal %.0f dBc", ideal); }
        measRow("±12.5 kHz 7.4", ST_NONE, lim, "%.1f dBc", adj);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Power through the filter of EN 300 113 annex C at +-12.5 kHz from the tuned frequency\n"
                                         "against the same filter on the transmitter, modulated: %.1f / %.1f dBc over %d frames.\n"
                                         "Noise of the receiver %.1f dBc. Limit -60 dBc, not below -37 dBm (7.4.3).\n"
                                         "No verdict: ideal C4FM itself gives about %.0f dBc with this deviation (wide -49,\n"
                                         "narrow -74 dBc); a carrier offset makes it worse."),
                              rf.acpDbc[1], rf.acpDbc[2], rf.frames, rf.floorValid ? fAdj : 0.0, ideal);
        }
        // close to the noise of the receiver neither kept nor exceeded can be told
        const bool lim2 = !rf.floorValid || alt < fAlt + fsk4::EN113_LIMITED_DB;
        const int stAlt = rf.floorValid && alt <= acpLim ? ST_OK : lim2 ? ST_NONE : ST_BAD;
        if (stAlt == ST_NONE) { snprintf(lim, sizeof(lim), "%s", ui_text::T(rf.floorValid ? "receiver" : "no noise value")); }
        else { snprintf(lim, sizeof(lim), "%.0f dBc", acpLim); }
        measRow("±25 kHz 7.4", stAlt, lim, "%.1f dBc", alt);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Power through the filter of EN 300 113 annex C at +-25 kHz from the tuned frequency\n"
                                         "against the same filter on the transmitter, modulated: %.1f / %.1f dBc over %d frames.\n"
                                         "Noise of the receiver %.1f dBc. Limit -60 dBc, not below -37 dBm (7.4.3).\n"
                                         "Amateur radio equipment is not subject to EN 300 113: reference only."),
                              rf.acpDbc[0], rf.acpDbc[3], rf.frames, rf.floorValid ? fAlt : 0.0);
        }
        if (rf.transValid()) {
            const double tr = rf.trans();
            const bool limT = !rf.floorValid || tr < rf.transFloorDbc + fsk4::EN113_LIMITED_PEAK_DB;
            // the transmitter is modulated while the power rises: peaks of the modulation itself
            const bool mod = tr > trLim && tr < rf.modPeakDbc + 3.0;
            const int st = tr <= trLim ? ST_OK : limT || mod ? ST_NONE : ST_BAD;
            snprintf(lim, sizeof(lim), "%.0f dBc", trLim);
            measRow("Transients 7.9", st, st != ST_NONE ? lim : limT ? ui_text::T("receiver") : ui_text::T("modulation"), "%.1f dBc", tr);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Peak through the annex C filter at +-12.5 kHz over 50 ms around switching on and off:\n"
                                             "on %s, off %s dBc. Limit -50 dBc, not below -27 dBm (7.9.4.2.1).\n"
                                             "Peaks of the modulation alone %.1f dBc: a value within 3 dB of them comes from the\n"
                                             "modulation, not from switching, and is not judged."),
                                  rf.onValid ? fmtDb((std::max)(rf.onDbc[0], rf.onDbc[1])).c_str() : "--",
                                  rf.offValid ? fmtDb((std::max)(rf.offDbc[0], rf.offDbc[1])).c_str() : "--", rf.modPeakDbc);
            }
        }
    }

    void drawYsfMod(float w) {
        if (ysfRx.getEye(ysfEye, ysfEyeSerial)) { ysfEyeSerial = ysfEye.serial; }
        TetraYsfReceiver::Snapshot sn = ysfRx.get();
        const std::string src = sn.cur.source();
        Fsk4Look k;
        k.outerHz = (float)ysf::devOuter(sn.hasCur && sn.cur.fich.narrow());
        k.alpha = 0.2;
        k.filterTitle = "Transmit filter 3.2 (against 0 Hz)";
        k.none = "no C4FM frames measured yet";
        k.units = "frames";
        k.foot = "Eye: RRC output of the last frames against the carrier of each frame. No tolerance for the levels in the C4FM standard.";
        k.who = src.empty() ? std::string("--") : src;
        draw4fskMod(w, ysfEye, sn.cur.meas, k);
    }

    // list of the transmissions in the main area
    void drawYsfDetails(float w) {
        TetraYsfReceiver::Snapshot sn = ysfRx.get();
        instHeader(ui_text::T("C4FM transmissions"), w, ui_text::T("untested"));
        if (ImGui::SmallButton(ui_text::L("Clear", "_ysf_clear_" + name).c_str())) { ysfRx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        // level and carrier only where there is room for them
        const bool wide = w > 46.0f * ImGui::GetFontSize();
        if (!ImGui::BeginTable(CONCAT("##_ysf_log_", name), wide ? 11 : 9, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        for (const char* h : { "Time", "Duration", "Source", "Destination", "Repeater", "Type", "SQL", "dBFS", "Carrier", "BER", "End" }) {
            if (wide || (strcmp(h, "dBFS") != 0 && strcmp(h, "Carrier") != 0)) { ImGui::TableSetupColumn(ui_text::T(h)); }
        }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const ysf::Transmission& t = it->tx;
            const std::string s = t.source(), d = t.destination(), via = ysfViaText(t);
            auto cell = [&](const std::string& v) { ImGui::TableNextColumn(); if (v.empty()) { ImGui::TextDisabled("--"); } else { ImGui::TextUnformatted(v.c_str()); } };
            ImGui::TableNextRow();
            cell(dmoClock(it->start));
            ImGui::TableNextColumn(); ImGui::Text("%.1f s", t.endT - t.startT);
            cell(s);
            cell(d == "*" ? std::string(ui_text::T("all")) : d);
            cell(via);
            ImGui::TableNextColumn(); ImGui::Text("%s, %s", ui_text::T(ysfTypeText(t.fich)), ui_text::T(t.fich.narrow() ? "narrow" : "wide"));
            cell(t.fich.sqlOff() ? std::string() : std::to_string(t.fich.sc()));
            if (wide) {
                ImGui::TableNextColumn(); ImGui::Text("%.1f", t.levelDbfs());
                ImGui::TableNextColumn(); ImGui::Text("%+.0f Hz*", t.freqHz());
            }
            ImGui::TableNextColumn(); if (t.bitsTotal) { ImGui::Text("%.2f %%", 100.0 * t.ber()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ui_text::T(ysfEndText(t)));
        }
        ImGui::EndTable();
    }

    // ---------------- P25 phase 1 ----------------
    // settings page "P25 receiver"
    void drawP25Settings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        tw::TextColored(tc::warn(), "%s", ui_text::T("P25 is experimental: the measurements are not yet checked with real P25 transmitters."));
        ImGui::Spacing();
        bool ch = false;
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x);
        if (tw::Toggle(ui_text::L("Play speech", "_inst_p25voice_" + name).c_str(), &p25Voice)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Unencrypted speech to the audio output, once the transmission has told that it is not\n"
                                               "encrypted (up to 0.4 s). Display and measurements do not depend on it."));
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, "TIA-102.CAAB-D (2013)");
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_p25pk_" + name).c_str(), &p25PowerKnown)) { ch = true; }
        if (p25PowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_p25pw_", name), &p25PowerDbm, 1.0f, 3.0f, "%.1f")) { p25PowerDbm = std::clamp(p25PowerDbm, -30.0f, 60.0f); ch = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power of the P25 transmitter (e.g. 37 dBm for 5 W). Transmitters of 6 W or less (37.8 dBm)\n"
                                               "may exceed the limit of 12.5 kHz right after switching on and before switching off (3.2.18):\n"
                                               "exceeding it is judged only with a known power above 6 W."));
        }
        if (ch) {
            config.acquire();
            config.conf[name]["p25Voice"] = p25Voice;
            config.conf[name]["p25PowerKnown"] = p25PowerKnown;
            config.conf[name]["p25PowerDbm"] = p25PowerDbm;
            config.release(true);
            p25Rx.setVoice(p25Voice);
        }
        ImGui::Spacing();
        tw::TextDisabled("%s", ui_text::T("Limits of the 2013 edition (CAAB-D); a later one exists and may differ. Amateur radio\n"
                                          "equipment is not subject to them: reference only. Carrier and symbol rate are judged\n"
                                          "only with an external reference or a calibrated SDR (page Calibration & reference)."));
    }

    static const char* p25KindText(const p25::Transmission& t) {
        switch (t.kind) {
        case p25::K_DATA: return "data";
        case p25::K_TRUNK: return "control channel";
        default: return "speech";
        }
    }
    // destination: talk group or unit, empty: not known yet
    static std::string p25DestText(const p25::Transmission& t) {
        if (t.lc.known() && !t.lc.group()) { return std::to_string(t.lc.dest); }
        const long g = t.group();
        return g < 0 ? std::string() : std::string(ui_text::T("TG")) + " " + std::to_string(g);
    }
    static std::string p25WhoText(const p25::Transmission& t) {
        if (t.kind != p25::K_VOICE) { return ui_text::T(p25KindText(t)); }
        const std::string d = p25DestText(t);
        if (!t.lc.known() && d.empty()) { return ui_text::T("address not yet known"); }
        return (t.lc.known() && t.lc.src ? std::to_string(t.lc.src) : std::string("--")) + " > " + (d.empty() ? std::string("--") : d);
    }
    static const char* p25EndText(const p25::Transmission& t) {
        switch (t.endReason) {
        case 1: return "terminator";
        case 2: return "signal lost";
        case 3: return "new transmission";
        default: return "";
        }
    }

    // compact block (side panel of the instrument view): the current or last transmission;
    // meas: short, the measured values follow
    void drawP25Compact(float w, bool meas = false) {
        TetraP25Receiver::Snapshot sn = p25Rx.get();
        if (!ImGui::BeginTable(CONCAT("##_inst_p25_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        const p25::Transmission& t = sn.cur;
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!sn.hasCur) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (!t.active) { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        else { ImGui::TextColored(tc::good(), "%s", ui_text::T(t.repeater() ? "repeater" : "radio")); }
        if (sn.hasCur) {
            const ImVec4 c = t.active ? tc::val() : tc::grey();
            lbl("Call");
            ImGui::TextColored(t.active ? tc::good() : tc::grey(), "%s", p25WhoText(t).c_str());
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", dmoClock(sn.curStart).c_str()); }
            if (t.lc.known() && t.lc.emergency) { lbl("Emergency"); ImGui::TextColored(tc::bad(), "%s", ui_text::T("yes")); }
            lbl("NAC");
            ImGui::TextColored(c, "%03X", t.nac & 0xfff);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Network access code (hexadecimal), in every data unit.")); }
            if (t.kind == p25::K_VOICE) {
                lbl("Modulation");
                ImGui::TextColored(t.cqpsk() ? tc::warn() : c, "%s", t.cqpsk() ? "CQPSK" : "C4FM");
                if (t.cqpsk() && ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("The power varies as with CQPSK (simulcast repeaters). Speech and addresses are decoded,\nthe transmitter measurements are made for C4FM only."));
                }
                if (t.encrypted()) {
                    lbl("Encryption");
                    ImGui::TextColored(tc::warn(), "%s (ALGID %02X, KID %04X)", ui_text::T("encrypted"), t.algid, t.kid);
                }
            }
            if (!meas) {
                lbl("Duration");
                ImGui::TextColored(c, "%.1f s", t.endT - t.startT);
                if (t.bitsTotal > 0) {
                    lbl("BER");
                    ImGui::TextColored(c, "%.2f %%", 100.0 * t.ber());
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", ui_text::T("Bit errors before the correction: frame sync, network identifier, link control and\n"
                                                           "encryption sync words and the protected bits of the speech frames."));
                    }
                }
                lbl("Level");
                ImGui::TextColored(c, "%.1f dBFS", t.levelDbfs());
                lbl("Carrier");
                ImGui::TextColored(c, "%+.0f Hz* | %s %.0f Hz", t.freqHz(), ui_text::T("dev."), t.devHz());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Mean frequency of the transmitter against the VFO, including the SDR's own error\n"
                                                       "(indicative, *), and deviation of the outer symbols (nominal 1800 Hz)."));
                }
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // transmitter measurements (TIA-102.CAAB-D, CAAA-E) of the current or last transmission
    void drawP25MeasTable(float w) {
        TetraP25Receiver::Snapshot sn = p25Rx.get();
        const p25::Transmission& t = sn.cur;
        const fsk4::MeasResult& m = t.meas;
        const p25::RfResult& rf = t.rf;
        const time_t now = time(nullptr);
        bool tone[2];
        for (int k = 0; k < 2; k++) { tone[k] = sn.toneT[k] != 0 && sn.tone[k].valid && difftime(now, sn.toneT[k]) < 60.0; }
        const bool have = sn.hasCur && m.valid();
        instHeader(ui_text::T("P25 transmitter"), w, ui_text::T("untested"));
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Measurements checked with generated signals only, not yet with real P25 transmitters.\nLimits and clause numbers: TIA-102.CAAB-D (2013), methods of measurement: TIA-102.CAAA-E.\nMeasured on speech instead of the test pattern of the standard. A later edition of the\nlimits (CAAB-E) was not at hand.")); }
        if (!have && !tone[0] && !tone[1]) {
            tw::TextDisabled("%s", ui_text::T(sn.hasCur && t.cqpsk() ? "CQPSK: not measured (C4FM only)" : "no P25 speech measured yet"));
            return;
        }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_p25meas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        char lim[48];
        if (have) {
            const bool base = t.repeater();
            measSection(base ? "repeater" : "radio");
            ImGui::TableSetColumnIndex(1);
            ImGui::Text("NAC %03X | %d %s", t.nac & 0xfff, m.nFrames, ui_text::T("data units"));
            const bool devOk = m.devOuter >= p25::DEV_MIN_HZ && m.devOuter <= p25::DEV_MAX_HZ;
            measRow("Deviation 3.2.16", devOk ? ST_OK : ST_BAD, "±180 Hz", "%.0f Hz (%+.1f %%)", m.devOuter, 100.0 * (m.devOuter / 1800.0 - 1.0));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Half the distance between the mean symbol centres of +3 and -3 behind the receive filter\n"
                                             "of the air interface (integrate and dump). Limit 1620 to 1980 Hz; inner %.0f Hz (600).\n"
                                             "Levels against the carrier: -3 %.0f, -1 %.0f, +1 %.0f, +3 %.0f Hz."),
                                  m.devInner, m.level[0], m.level[1], m.level[2], m.level[3]);
            }
            {
                // noise of the receiver raises the value: exceeded only counts with a clean signal
                const bool clean = rf.floorValid && rf.floor() > 40.0;
                const bool a = m.fskErrPct <= p25::FID_A_PCT, b = m.fskErrPct <= p25::FID_B_PCT;
                measRow("Mod. fidelity 3.2.16", b ? ST_OK : clean ? ST_BAD : ST_NONE, a ? "A: 5 %" : b || clean ? "B: 10 %" : ui_text::T("receiver"), "%.1f %%", m.fskErrPct);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Rms deviation of the symbol centres from the ideal levels fitted per data unit, in % of\n"
                                                       "the outer deviation. Limit 5 % for class A, 10 % for class B; the class of the\n"
                                                       "transmitter is not known here. Noise of the receiver adds to it."));
                }
            }
            const double fHz = mainVfoFreq(), tolPpm = p25::freqTolPpm(base, fHz), tolHz = tolPpm * fHz / 1e6;
            snprintf(lim, sizeof(lim), "±%.0f Hz", tolHz);
            measRow("Carrier 3.2.2", freqRef == 0 || tolHz <= 0.0 ? ST_NONE : std::fabs(m.carrierHz) <= tolHz ? ST_OK : ST_BAD,
                    freqRef == 0 ? ui_text::T("indicative") : tolHz <= 0.0 ? ui_text::T("no limit") : lim, "%+.0f Hz (±%.0f)", m.carrierHz, m.carrierSdHz);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Mean frequency of the data units against the tuned frequency; in brackets the spread of\n"
                                             "the means (from %+.0f to %+.0f Hz). Limit of table 15 for this frequency: %.2f ppm\n"
                                             "(%s; 0: no value there). Judged only with an external reference or a calibrated SDR.\n"
                                             "Course over the transmission in the view 4FSK modulation."),
                                  m.carrierMin, m.carrierMax, tolPpm, ui_text::T(base ? "base station" : "mobile station"));
            }
            if (!m.rateValid) { measRow("Symbol rate 3.2.17", ST_NONE, "±10 ppm", "-- (%s)", ui_text::T("from 1.5 s")); }
            else {
                const bool judge = freqRef != 0 && m.rateSdPpm <= 0.5 * p25::RATE_TOL_PPM;
                measRow("Symbol rate 3.2.17", !judge ? ST_NONE : std::fabs(m.ratePpm) <= p25::RATE_TOL_PPM ? ST_OK : ST_BAD, freqRef == 0 ? ui_text::T("indicative") : "±10 ppm", "%+.2f ppm (%.0f s)", m.ratePpm, m.rateSpanS);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Symbol rate against 4800 symbols/s from the position of the data units, measured against\n"
                                                 "the clock of the SDR; standard error %.2f ppm. Judged only with an external reference\n"
                                                 "or a calibrated SDR."), m.rateSdPpm);
                }
            }
            const fsk4::FilterResp& fr = m.filt;
            if (fr.valid) {
                measRow("Transmit filter", ST_NONE, ui_text::T("no limit"), "%+.2f / %.0f dB", fr.passDevDb, fr.stopDb);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Response of the transmitter from the symbols to its frequency over %d data units: largest\n"
                                                 "deviation from the ideal filter (TIA-102.BAAA: raised cosine and shaping filter) from 0\n"
                                                 "to 1.9 kHz %+.2f dB at %.1f kHz; highest response from 2.9 to 10 kHz %.1f dB at %.1f kHz.\n"
                                                 "Noise of the estimate %.0f dB. No tolerance given. Curve in the view 4FSK modulation."),
                                      fr.frames, fr.passDevDb, fr.passAtHz / 1000.0, fr.stopDb, fr.stopAtHz / 1000.0, fr.noiseDb);
                }
            }
            if (m.settleValid) {
                measRow("Carrier settling", ST_NONE, ui_text::T("no limit"), "%+.0f Hz", m.settleHz);
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Carrier in the first 200 ms after keying minus the carrier from 1 s on.\nCourse in the view 4FSK modulation.")); }
            }
            drawP25RfRows(rf, m.carrierHz);
        }
        if (tone[0] || tone[1]) {
            measSection(ui_text::T("Test patterns 3.2.15"));
            for (int k = 1; k >= 0; k--) {
                if (!tone[k]) { continue; }
                const p25::ToneResult& r = sn.tone[k];
                const double lo = k ? p25::TONE_HIGH_MIN : p25::TONE_LOW_MIN, hi = k ? p25::TONE_HIGH_MAX : p25::TONE_LOW_MAX;
                const bool ok = r.pos >= lo && r.pos <= hi && r.neg >= lo && r.neg <= hi;
                snprintf(lim, sizeof(lim), "%.0f-%.0f", lo, hi);
                measRow(k ? "High deviation" : "Low deviation", ok ? ST_OK : ST_BAD, lim, "+%.0f / -%.0f Hz", r.pos, r.neg);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Peak deviation of the 1.2 kHz tone that the pattern gives (high: +3 +3 -3 -3, ideal\n"
                                                 "2827 Hz; low: +1 +1 -1 -1, ideal 942 Hz), over %.1f s; carrier %+.0f Hz against the VFO.\n"
                                                 "Shown for one minute."), r.seconds, r.carrierHz);
                }
            }
        }
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
    }
    // adjacent channel power ratio and frequency while switching
    void drawP25RfRows(const p25::RfResult& rf, double carrierHz) {
        const bool trans = rf.onValid || rf.offValid;
        if (rf.frames < 5 && !trans) { return; }
        measSection(ui_text::T("ACPR, switching"));
        char lim[48];
        if (rf.frames >= 5) {
            // below the limit no verdict: noise, phase noise and overload of the SDR look the same
            const double a = rf.acpr();
            const bool lim67 = p25::acprLimit(mainVfoFreq()), ok = lim67 && a >= p25::ACPR_DB, rx = !ok && rf.floorValid && a > rf.floor() - p25::ACPR_LIMITED_DB;
            measRow("ACPR ±12.5 kHz 3.2.8", ok ? ST_OK : ST_NONE, rx ? ui_text::T("receiver") : lim67 ? "67 dB" : ui_text::T("no limit"), "%.1f dB", a);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Power in the authorized bandwidth (11.25 kHz) against that within 6 kHz at -12.5 / +12.5 kHz\n"
                                             "from the carrier (CAAA-E 2.2.8): %.1f / %.1f dB over %d data units; the smaller value counts.\n"
                                             "Ideal C4FM %.1f dB. Limit 67 dB or more, not in the 700 MHz band. The noise of the receiver\n"
                                             "alone gives %.1f dB. Below the limit there is no verdict: phase noise and overload of the SDR\n"
                                             "look the same as a poor transmitter."),
                                  rf.acprDb[0], rf.acprDb[1], rf.frames, p25::ACPR_IDEAL_DB, rf.floorValid ? rf.floor() : 0.0);
            }
        }
        if (!trans) { return; }
        p25::TransTimes tt;
        if (!p25::transTimes(mainVfoFreq(), tt)) { return; }
        const bool big = p25PowerKnown && p25PowerDbm > p25::TRANS_EXEMPT_DBM;
        // the assigned frequency is known only with a reference
        const double off = freqRef != 0 ? carrierHz : 0.0;
        auto row = [&](const char* label, double hz, double maxHz, double ms, bool exempt) {
            const bool ok = std::fabs(hz) <= maxHz, exc = exempt && !big;
            const bool mod = !ok && !exc && std::fabs(hz) <= maxHz + p25::TRANS_MOD_HZ;
            snprintf(lim, sizeof(lim), "±%.2f kHz", maxHz / 1000.0);
            measRow(label, ok ? ST_OK : exc || mod ? ST_NONE : ST_BAD, ok ? lim : exc ? ui_text::T("only above 6 W") : mod ? ui_text::T("modulation") : lim, "%+.2f kHz (%.0f ms)", hz / 1000.0, ms);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Largest offset of the middle between the positive and negative peak (CAAA-E 2.2.18): t1 after\n"
                                                   "switching on, t2 after that, t3 before switching off (table 25), from and to 30 dB below full\n"
                                                   "power. Against the carrier of the transmission, with an external reference or a calibrated SDR\n"
                                                   "against the tuned frequency. Speech instead of the test pattern shifts the middle by up to\n"
                                                   "2.4 kHz: no verdict that close above the limit. Transmitters of 6 W or less may exceed it in t1\n"
                                                   "and t3: judged only with a known power above 6 W (settings, page P25 receiver)."));
            }
        };
        if (rf.onValid) {
            row("Switching on t1 3.2.18", rf.t1.worst(off), p25::TRANS_T13_HZ, tt.t1, true);
            row("Switching on t2 3.2.18", rf.t2.worst(off), p25::TRANS_T2_HZ, tt.t2, false);
        }
        if (rf.offValid) { row("Switching off t3 3.2.18", rf.t3.worst(off), p25::TRANS_T13_HZ, tt.t3, true); }
    }

    void drawP25Mod(float w) {
        if (p25Rx.getEye(p25Eye, p25EyeSerial)) { p25EyeSerial = p25Eye.serial; }
        TetraP25Receiver::Snapshot sn = p25Rx.get();
        Fsk4Look k;
        k.outerHz = 1800.0f;
        k.tol = 0.1f;                  // 1620 .. 1980 Hz
        k.ideal = p25::txFilter;
        k.filterTitle = "Transmit filter (against 0 Hz)";
        k.none = sn.hasCur && sn.cur.cqpsk() ? "CQPSK: not measured (C4FM only)" : "no P25 speech measured yet";
        k.units = "data units";
        k.foot = "Eye: output of the receive filter (integrate and dump) against the carrier of each data unit; bands: +-10 % (3.2.16).";
        k.who = sn.hasCur ? p25WhoText(sn.cur) : std::string("--");
        draw4fskMod(w, p25Eye, sn.cur.meas, k);
    }

    // list of the transmissions in the main area
    void drawP25Details(float w) {
        TetraP25Receiver::Snapshot sn = p25Rx.get();
        instHeader(ui_text::T("P25 transmissions"), w, ui_text::T("untested"));
        if (ImGui::SmallButton(ui_text::L("Clear", "_p25_clear_" + name).c_str())) { p25Rx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        // level and carrier only where there is room for them
        const bool wide = w > 46.0f * ImGui::GetFontSize();
        if (!ImGui::BeginTable(CONCAT("##_p25_log_", name), wide ? 11 : 9, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        for (const char* h : { "Time", "Duration", "Source", "Destination", "NAC", "Type", "Encryption", "dBFS", "Carrier", "BER", "End" }) {
            if (wide || (strcmp(h, "dBFS") != 0 && strcmp(h, "Carrier") != 0)) { ImGui::TableSetupColumn(ui_text::T(h)); }
        }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const p25::Transmission& t = it->tx;
            auto cell = [&](const std::string& v) { ImGui::TableNextColumn(); if (v.empty()) { ImGui::TextDisabled("--"); } else { ImGui::TextUnformatted(v.c_str()); } };
            ImGui::TableNextRow();
            cell(dmoClock(it->start));
            ImGui::TableNextColumn(); ImGui::Text("%.1f s", t.endT - t.startT);
            cell(t.lc.known() && t.lc.src ? std::to_string(t.lc.src) : std::string());
            cell(p25DestText(t));
            ImGui::TableNextColumn(); ImGui::Text("%03X", t.nac & 0xfff);
            cell(std::string(ui_text::T(p25KindText(t))) + (t.cqpsk() ? ", CQPSK" : "") + (t.repeater() ? std::string(", ") + ui_text::T("repeater") : std::string()));
            ImGui::TableNextColumn();
            if (t.encrypted()) { ImGui::TextColored(tc::warn(), "%02X / %04X", t.algid, t.kid); }
            else { ImGui::TextDisabled("%s", t.clear() ? ui_text::T("no") : "--"); }
            if (wide) {
                ImGui::TableNextColumn(); ImGui::Text("%.1f", t.levelDbfs());
                ImGui::TableNextColumn(); ImGui::Text("%+.0f Hz*", t.freqHz());
            }
            ImGui::TableNextColumn(); if (t.bitsTotal) { ImGui::Text("%.2f %%", 100.0 * t.ber()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ui_text::T(p25EndText(t)));
        }
        ImGui::EndTable();
    }

    // ---------------- NXDN ----------------
    // settings page "NXDN receiver"
    void drawNxdnSettings() {
        drawRadioStdSelector();
        ImGui::Spacing();
        tw::TextColored(tc::warn(), "%s", ui_text::T("NXDN is experimental: the measurements are not yet checked with real NXDN transmitters."));
        tw::TextDisabled("%s", ui_text::T("The transmission rate (4800 bit/s in 6.25 kHz, 9600 bit/s in 12.5 kHz) is found by itself."));
        ImGui::Spacing();
        bool ch = false;
        instHeader(ui_text::T("Speech"), ImGui::GetContentRegionAvail().x);
        if (tw::Toggle(ui_text::L("Play speech", "_inst_nxdnvoice_" + name).c_str(), &nxdnVoice)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Unencrypted speech to the audio output, once the call data have told that it is not\n"
                                               "encrypted (up to 0.6 s). Display and measurements do not depend on it."));
        }
        ImGui::Spacing();
        instHeader(ui_text::T("Transmitter under test"), ImGui::GetContentRegionAvail().x, "NXDN TS 2-A 1.1");
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_nxdnpk_" + name).c_str(), &nxdnPowerKnown)) { ch = true; }
        if (nxdnPowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_nxdnpw_", name), &nxdnPowerDbm, 1.0f, 3.0f, "%.1f")) { nxdnPowerDbm = std::clamp(nxdnPowerDbm, -30.0f, 60.0f); ch = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Power of the NXDN transmitter (e.g. 37 dBm for 5 W). Transmitters of 6 W or less (37.8 dBm)\n"
                                               "may exceed the limit right after switching on and before switching off (5.2.3): exceeding\n"
                                               "it is judged only with a known power above 6 W."));
        }
        if (ch) {
            config.acquire();
            config.conf[name]["nxdnVoice"] = nxdnVoice;
            config.conf[name]["nxdnPowerKnown"] = nxdnPowerKnown;
            config.conf[name]["nxdnPowerDbm"] = nxdnPowerDbm;
            config.release(true);
            nxdnRx.setVoice(nxdnVoice);
        }
        ImGui::Spacing();
        tw::TextDisabled("%s", ui_text::T("Values recommended by NXDN TS 2-A 1.1 (2012), frequency error of ETSI EN 301 166 and\n"
                                          "EN 300 113. Amateur radio equipment is not subject to them: reference only. Carrier and\n"
                                          "symbol rate are judged only with an external reference or a calibrated SDR\n"
                                          "(page Calibration & reference)."));
    }

    static const char* nxdnKindText(const nxdn::Transmission& t) {
        switch (t.kind) {
        case nxdn::K_DATA: return "data";
        case nxdn::K_CONTROL: return "control channel";
        default: return "speech";
        }
    }
    static const char* nxdnRateText(const nxdn::Transmission& t) { return t.rate ? "9600 bit/s" : "4800 bit/s"; }
    // destination: group or unit, empty: not known yet
    static std::string nxdnDestText(const nxdn::Transmission& t) {
        if (!t.call.valid) { return std::string(); }
        return (t.call.group() ? std::string(ui_text::T("TG")) + " " : std::string()) + std::to_string(t.call.dst);
    }
    static std::string nxdnWhoText(const nxdn::Transmission& t) {
        if (t.kind == nxdn::K_CONTROL) { return ui_text::T(nxdnKindText(t)); }
        if (!t.call.valid) { return ui_text::T("address not yet known"); }
        return std::to_string(t.call.src) + " > " + nxdnDestText(t);
    }
    static const char* nxdnCipherText(const nxdn::Transmission& t) {
        switch (t.call.cipher) {
        case 1: return "scrambler";
        case 2: return "DES";
        case 3: return "AES";
        default: return "";
        }
    }
    static const char* nxdnEndText(const nxdn::Transmission& t) {
        switch (t.endReason) {
        case 1: return "terminator";
        case 2: return "signal lost";
        case 3: return "new transmission";
        default: return "";
        }
    }

    // compact block (side panel of the instrument view): the current or last transmission;
    // meas: short, the measured values follow
    void drawNxdnCompact(float w, bool meas = false) {
        TetraNxdnReceiver::Snapshot sn = nxdnRx.get();
        if (!ImGui::BeginTable(CONCAT("##_inst_nxdn_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* tx) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(tx)); ImGui::TableSetColumnIndex(1); };
        const nxdn::Transmission& t = sn.cur;
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (!sn.hasCur) { ImGui::TextDisabled("%s", ui_text::T("no transmission yet")); }
        else if (!t.active) { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        else { ImGui::TextColored(tc::good(), "%s", ui_text::T(t.outbound ? "repeater" : "radio")); }
        if (sn.hasCur) {
            const ImVec4 c = t.active ? tc::val() : tc::grey();
            lbl("Call");
            ImGui::TextColored(t.active ? tc::good() : tc::grey(), "%s", nxdnWhoText(t).c_str());
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", dmoClock(sn.curStart).c_str()); }
            if (t.call.valid && t.call.emergency) { lbl("Emergency"); ImGui::TextColored(tc::bad(), "%s", ui_text::T("yes")); }
            lbl("RAN");
            if (t.ran >= 0) { ImGui::TextColored(c, "%d", t.ran); } else { ImGui::TextDisabled("--"); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Radio access number (0 to 63), in every frame.")); }
            lbl("Rate");
            ImGui::TextColored(c, "%s%s", nxdnRateText(t), t.kind == nxdn::K_VOICE && t.voiceFrames > 0 && t.modeKnown() ? (t.fullRate() ? ", EFR" : ", EHR") : "");
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("4800 bit/s in 6.25 kHz or 9600 bit/s in 12.5 kHz; speech with 3600 bit/s (EHR) or\n7200 bit/s (EFR) including its error correction.")); }
            if (t.encrypted()) {
                lbl("Encryption");
                ImGui::TextColored(tc::warn(), "%s (%s, %s %d)", ui_text::T("encrypted"), ui_text::T(nxdnCipherText(t)), ui_text::T("key"), t.call.key);
            }
            if (!meas) {
                lbl("Duration");
                ImGui::TextColored(c, "%.1f s", t.endT - t.startT);
                if (t.bitsTotal > 0) {
                    lbl("BER");
                    ImGui::TextColored(c, "%.2f %%", 100.0 * t.ber());
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", ui_text::T("Bit errors before the correction: frame sync word, link information, control channels\n"
                                                           "and the protected bits of the speech frames."));
                    }
                }
                lbl("Level");
                ImGui::TextColored(c, "%.1f dBFS", t.levelDbfs());
                lbl("Carrier");
                ImGui::TextColored(c, "%+.0f Hz* | %s %.0f Hz", t.freqHz(), ui_text::T("dev."), t.devHz());
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Mean frequency of the transmitter against the VFO, including the SDR's own error\n"
                                                       "(indicative, *), and deviation of the outer symbols (nominal 1050 Hz with 4800 bit/s,\n"
                                                       "2400 Hz with 9600 bit/s)."));
                }
            }
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // transmitter measurements (NXDN TS 2-A 1.1) of the current or last transmission
    void drawNxdnMeasTable(float w) {
        TetraNxdnReceiver::Snapshot sn = nxdnRx.get();
        const nxdn::Transmission& t = sn.cur;
        const fsk4::MeasResult& m = t.meas;
        const int q = t.rate;
        const time_t now = time(nullptr);
        bool tone[2][2], anyTone = false;
        time_t toneT = 0;
        for (int r = 0; r < 2; r++) {
            for (int k = 0; k < 2; k++) { tone[r][k] = sn.toneT[r][k] != 0 && sn.tone[r][k].valid && difftime(now, sn.toneT[r][k]) < 60.0; if (tone[r][k]) { toneT = (std::max)(toneT, sn.toneT[r][k]); } }
        }
        // the test patterns or the transmission, whichever is newer (both do not fit on a small screen)
        anyTone = toneT != 0 && (!sn.hasCur || !m.valid() || (!t.active && difftime(toneT, sn.lastFrame) >= 0.0));
        const bool have = sn.hasCur && m.valid() && !anyTone;
        instHeader(ui_text::T("NXDN transmitter"), w, ui_text::T("untested"));
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", ui_text::T("Measurements checked with generated signals only, not yet with real NXDN transmitters.\nClause numbers: NXDN TS 2-A 1.1 (2012), whose values are recommendations. Whether later\neditions differ is not known here.")); }
        if (!have && !anyTone) {
            tw::TextDisabled("%s", ui_text::T("no NXDN signal measured yet"));
            return;
        }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_nxdnmeas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        char lim[48];
        if (have) {
            const nxdn::RfResult& rf = t.rf;
            const bool base = t.outbound;
            measSection(base ? "repeater" : "radio");
            ImGui::TableSetColumnIndex(1);
            ImGui::Text("%s | %d %s", nxdnRateText(t), m.nFrames, ui_text::T("frames"));
            measRow("Symbol levels", ST_NONE, ui_text::T("no limit"), "%.0f / %.0f Hz", m.devOuter, m.devInner);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Half the distance between the mean symbol centres of +3 and -3 and of +1 and -1 behind the\n"
                                             "receive filter of the air interface; nominal %.0f / %.0f Hz. Limits exist only for the two\n"
                                             "test patterns (5.2.10, 5.2.11).\n"
                                             "Levels against the carrier: -3 %.0f, -1 %.0f, +1 %.0f, +3 %.0f Hz."),
                                  nxdn::DEV_OUTER[q], nxdn::DEV_OUTER[q] / 3.0, m.level[0], m.level[1], m.level[2], m.level[3]);
            }
            {
                // noise of the receiver raises the value: exceeded only counts with a clean signal
                const bool clean = rf.floorValid && rf.floor() > 40.0, enough = m.nSym >= nxdn::FSK_MIN_SYMS;
                const bool a = m.fskErrPct <= nxdn::FSK_A_PCT, b = m.fskErrPct <= nxdn::FSK_B_PCT;
                measRow("FSK error 5.2.12", !enough ? ST_NONE : b ? ST_OK : clean ? ST_BAD : ST_NONE, a ? "A: 5 %" : b || clean ? "B: 10 %" : ui_text::T("receiver"), "%.1f %%", m.fskErrPct);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", ui_text::T("Rms deviation of the symbol centres from the ideal levels fitted per frame, in % of the\n"
                                                       "outer deviation. Recommended 5 % for class A, 10 % for class B; the class of the\n"
                                                       "transmitter is not known here. Judged from 511 symbols on. Noise of the receiver adds to it."));
                }
            }
            const double tolHz = nxdn::freqTolHz(q, base, mainVfoFreq());
            snprintf(lim, sizeof(lim), "±%.0f Hz", tolHz);
            measRow("Carrier (ETSI)", freqRef == 0 || tolHz <= 0.0 ? ST_NONE : std::fabs(m.carrierHz) <= tolHz ? ST_OK : ST_BAD,
                    freqRef == 0 ? ui_text::T("indicative") : tolHz <= 0.0 ? ui_text::T("no limit") : lim, "%+.0f Hz (±%.0f)", m.carrierHz, m.carrierSdHz);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Mean frequency of the frames against the tuned frequency; in brackets the spread of the\n"
                                             "means (from %+.0f to %+.0f Hz). Limit for a %s ±%.0f Hz (EN 301 166 for 6.25 kHz,\n"
                                             "EN 300 113 for 12.5 kHz, 137 to 500 MHz; 0: no value there). NXDN TS 2-A refers to\n"
                                             "47 CFR 90.213 instead. Judged only with an external reference or a calibrated SDR.\n"
                                             "Course over the transmission in the view 4FSK modulation."),
                                  m.carrierMin, m.carrierMax, ui_text::T(base ? "base station" : "mobile station"), tolHz);
            }
            if (!m.rateValid) { measRow("Symbol rate 5.2.13", ST_NONE, "±10 ppm", "-- (%s)", ui_text::T(q ? "from 1 s" : "from 2 s")); }
            else {
                nxdnRateRow(m.ratePpm, m.rateSdPpm, m.rateSpanS, q);
            }
            const fsk4::FilterResp& fr = m.filt;
            if (fr.valid) {
                measRow("Transmit filter", ST_NONE, ui_text::T("no limit"), "%+.2f / %.0f dB", fr.passDevDb, fr.stopDb);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Response of the transmitter from the symbols to its frequency over %d frames: largest\n"
                                                 "deviation from the ideal filter (NXDN TS 1-A 3.4) in the pass band up to %.2f kHz\n"
                                                 "%+.2f dB at %.2f kHz; highest response in the stop band from %.2f kHz on %.1f dB at\n"
                                                 "%.1f kHz. Noise of the estimate %.0f dB. No tolerance given. Curve in the view 4FSK modulation."),
                                      fr.frames, 1.9 * t.k(), fr.passDevDb, fr.passAtHz / 1000.0, 2.9 * t.k(), fr.stopDb, fr.stopAtHz / 1000.0, fr.noiseDb);
                }
            }
            if (m.settleValid) {
                measRow("Carrier settling", ST_NONE, ui_text::T("no limit"), "%+.0f Hz", m.settleHz);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Carrier in the first %.0f ms measured minus the carrier from %.1f s on.\nCourse in the view 4FSK modulation."), 200.0 / t.k(), 1.0 / t.k());
                }
            }
            drawNxdnRfRows(t);
        }
        if (anyTone) {
            measSection(ui_text::T("Test patterns"));
            for (int r = 0; r < 2; r++) {
                for (int k = 1; k >= 0; k--) {
                    if (!tone[r][k]) { continue; }
                    const nxdn::ToneResult& v = sn.tone[r][k];
                    const double lo = k ? nxdn::TONE_HIGH_MIN[r] : nxdn::TONE_LOW_MIN[r], hi = k ? nxdn::TONE_HIGH_MAX[r] : nxdn::TONE_LOW_MAX[r];
                    const bool ok = v.pos >= lo && v.pos <= hi && v.neg >= lo && v.neg <= hi;
                    snprintf(lim, sizeof(lim), "%.0f-%.0f", lo, hi);
                    measRow(k ? "Max. deviation 5.2.10" : "1/3 deviation 5.2.11", ok ? ST_OK : ST_BAD, lim, "+%.0f / -%.0f Hz", v.pos, v.neg);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("Peak deviation of the %.0f Hz tone that the pattern %s gives at %s, ideal\n"
                                                     "%.0f Hz, over %.1f s; carrier %+.0f Hz against the VFO. Shown for one minute."),
                                          nxdn::SYM_RATE[r] / 4.0, k ? "+3 +3 -3 -3" : "+1 +1 -1 -1", r ? "9600 bit/s" : "4800 bit/s",
                                          k ? nxdn::TONE_HIGH_HZ[r] : nxdn::TONE_LOW_HZ[r], v.seconds, v.carrierHz);
                    }
                    // as 5.2.13 measures it: with the pattern of the maximum deviation
                    if (k && v.rateValid) { nxdnRateRow(v.ratePpm, v.rateSdPpm, v.seconds, r); }
                }
            }
        }
        ImGui::EndTable();
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s: %s", ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
    }
    void nxdnRateRow(double ppm, double sdPpm, double sec, int rate) {
        const bool judge = freqRef != 0 && sdPpm <= 0.5 * nxdn::RATE_TOL_PPM;
        measRow("Symbol rate 5.2.13", !judge ? ST_NONE : std::fabs(ppm) <= nxdn::RATE_TOL_PPM ? ST_OK : ST_BAD, freqRef == 0 ? ui_text::T("indicative") : "±10 ppm", "%+.2f ppm (%.0f s)", ppm, sec);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Symbol rate against %.0f symbols/s, from the position of the frames or the frequency of the\n"
                                         "test pattern, measured against the clock of the SDR; standard error %.2f ppm. Judged only\n"
                                         "with an external reference or a calibrated SDR."), nxdn::SYM_RATE[rate], sdPpm);
        }
    }
    // adjacent channel power ratio and frequency while switching
    void drawNxdnRfRows(const nxdn::Transmission& t) {
        const nxdn::RfResult& rf = t.rf;
        const int q = t.rate;
        const bool trans = rf.onValid || rf.offValid;
        if (rf.frames < 5 && !trans) { return; }
        measSection(ui_text::T("ACPR, switching"));
        char lim[48];
        if (rf.frames >= 5) {
            // below the limit no verdict: noise, phase noise and overload of the SDR look the same
            const double a = rf.acpr(), e = rf.etsi();
            const bool ok = a >= nxdn::ACPR_DB, rx = !ok && rf.floorValid && a > rf.floor() - nxdn::ACPR_LIMITED_DB;
            measRow(q ? "ACPR ±12.5 kHz 5.2.7" : "ACPR ±6.25 kHz 5.2.7", ok ? ST_OK : ST_NONE, rx ? ui_text::T("receiver") : "55 dB", "%.1f dB", a);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Power of the transmitter against that within %.1f kHz in the channel below / above:\n"
                                             "%.1f / %.1f dB over %d frames; ideal transmitter %.1f dB. Recommended 55 dB or more. The\n"
                                             "noise of the receiver alone gives %.1f dB. Below the limit there is no verdict: phase\n"
                                             "noise and overload of the SDR look the same as a poor transmitter."),
                                  q ? 8.3 : 4.0, rf.acprDb[0], rf.acprDb[1], rf.frames, nxdn::ACPR_IDEAL_DB[q], rf.floorValid ? rf.floor() : 0.0);
            }
            measRow("  ETSI", ST_NONE, "60 dB", "%.1f dB", e);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("The same as ETSI measures it (6.25 kHz: EN 301 166, 12.5 kHz: EN 300 113), adjacent channels\n"
                                             "at their nominal frequency: %.1f / %.1f dB. Limit 60 dB (or -37 dBm). For reference only,\n"
                                             "no verdict. The noise of the receiver alone gives %.1f dB."),
                                  rf.etsiDb[0], rf.etsiDb[1], rf.floorValid ? rf.etsiFloorDb : 0.0);
            }
        }
        if (!trans) { return; }
        nxdn::TransTimes tt;
        if (!nxdn::transTimes(mainVfoFreq(), tt)) { return; }
        const bool big = nxdnPowerKnown && nxdnPowerDbm > nxdn::TRANS_EXEMPT_DBM;
        auto row = [&](const char* label, double hz, double maxHz, double ms, bool exempt) {
            const bool ok = std::fabs(hz) <= maxHz;
            snprintf(lim, sizeof(lim), "±%.4g kHz", maxHz / 1000.0);
            measRow(label, ok ? ST_OK : exempt && !big ? ST_NONE : ST_BAD, !ok && exempt && !big ? ui_text::T("only above 6 W") : lim, "%+.2f kHz (%.0f ms)", hz / 1000.0, ms);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Largest difference of the mean frequency (1 ms) from the carrier of the transmission:\n"
                                                   "t1 right after switching on, t2 after that, t3 before switching off (table 5.2-1).\n"
                                                   "Transmitters of 6 W or less may exceed the limit in t1 and t3: judged only with a\n"
                                                   "known power above 6 W (settings, page NXDN receiver)."));
            }
        };
        if (rf.onValid) {
            row("Switching on t1 5.2.3", rf.t1Hz, nxdn::TRANS_T13_HZ[q], tt.t1, true);
            row("Switching on t2 5.2.3", rf.t2Hz, nxdn::TRANS_T2_HZ[q], tt.t2, false);
        }
        if (rf.offValid) { row("Switching off t3 5.2.3", rf.t3Hz, nxdn::TRANS_T13_HZ[q], tt.t3, true); }
    }

    void drawNxdnMod(float w) {
        if (nxdnRx.getEye(nxdnEye, nxdnEyeSerial)) { nxdnEyeSerial = nxdnEye.serial; }
        TetraNxdnReceiver::Snapshot sn = nxdnRx.get();
        const bool fast = !sn.hasCur || sn.cur.rate == 1;
        Fsk4Look k;
        k.outerHz = (float)nxdn::DEV_OUTER[fast];
        k.range = fast ? 4000.0f : 2000.0f;
        k.ideal = fast ? nxdn::txFilter : nxdn::txFilterHalf;
        k.filterScale = fast ? 1.0f : 0.5f;
        k.filterTitle = "Transmit filter (against 0 Hz)";
        k.none = "no NXDN signal measured yet";
        k.units = "frames";
        k.foot = "Eye: output of the receive filter (NXDN TS 1-A 3.5) against the carrier of each frame; lines: nominal levels.";
        k.who = sn.hasCur ? nxdnWhoText(sn.cur) + " | " + nxdnRateText(sn.cur) : std::string("--");
        draw4fskMod(w, nxdnEye, sn.cur.meas, k);
    }

    // list of the transmissions in the main area
    void drawNxdnDetails(float w) {
        TetraNxdnReceiver::Snapshot sn = nxdnRx.get();
        instHeader(ui_text::T("NXDN transmissions"), w, ui_text::T("untested"));
        if (ImGui::SmallButton(ui_text::L("Clear", "_nxdn_clear_" + name).c_str())) { nxdnRx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        // rate, level and carrier only where there is room for them
        const bool wide = w > 50.0f * ImGui::GetFontSize();
        if (!ImGui::BeginTable(CONCAT("##_nxdn_log_", name), wide ? 12 : 9, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        for (const char* h : { "Time", "Duration", "Source", "Destination", "RAN", "Rate", "Type", "Encryption", "dBFS", "Carrier", "BER", "End" }) {
            if (wide || (strcmp(h, "Rate") != 0 && strcmp(h, "dBFS") != 0 && strcmp(h, "Carrier") != 0)) { ImGui::TableSetupColumn(ui_text::T(h)); }
        }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const nxdn::Transmission& t = it->tx;
            auto cell = [&](const std::string& v) { ImGui::TableNextColumn(); if (v.empty()) { ImGui::TextDisabled("--"); } else { ImGui::TextUnformatted(v.c_str()); } };
            ImGui::TableNextRow();
            cell(dmoClock(it->start));
            ImGui::TableNextColumn(); ImGui::Text("%.1f s", t.endT - t.startT);
            cell(t.call.valid ? std::to_string(t.call.src) : std::string());
            cell(nxdnDestText(t));
            cell(t.ran >= 0 ? std::to_string(t.ran) : std::string());
            if (wide) { cell(t.rate ? "9600" : "4800"); }
            cell(std::string(ui_text::T(nxdnKindText(t))) + (t.outbound ? std::string(", ") + ui_text::T("repeater") : std::string()));
            ImGui::TableNextColumn();
            if (t.encrypted()) { ImGui::TextColored(tc::warn(), "%s / %d", ui_text::T(nxdnCipherText(t)), t.call.key); }
            else { ImGui::TextDisabled("%s", t.clear() ? ui_text::T("no") : "--"); }
            if (wide) {
                ImGui::TableNextColumn(); ImGui::Text("%.1f", t.levelDbfs());
                ImGui::TableNextColumn(); ImGui::Text("%+.0f Hz*", t.freqHz());
            }
            ImGui::TableNextColumn(); if (t.bitsTotal) { ImGui::Text("%.2f %%", 100.0 * t.ber()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ui_text::T(nxdnEndText(t)));
        }
        ImGui::EndTable();
    }

    // stations with a position: the newest position of each source (META GNSS of the
    // current and the logged transmissions, APRS position reports in packet mode)
    std::vector<m17map::Station> m17Stations(const TetraM17Receiver::Snapshot& sn) {
        std::vector<m17map::Station> st;
        auto take = [&](const m17::Transmission& t, time_t when, bool live) {
            if (!t.lsfValid) { return; }
            m17map::Station s;
            s.call = m17::decodeAddress(t.lsf.src);
            s.heard = when;
            s.live = live;
            if (t.gnssValid && t.gnss.posValid) {
                s.lat = t.gnss.lat;
                s.lon = t.gnss.lon;
                s.altValid = t.gnss.altValid;
                s.alt = t.gnss.alt;
            }
            else if (t.packet && t.pktCrcOk && t.pktType == 0x02 && m17::parseAprsPosition(t.pktData, s.lat, s.lon)) { s.aprs = true; }
            else { return; }
            for (auto& o : st) {
                if (o.call == s.call) {
                    if (s.heard >= o.heard) { o = s; }
                    return;
                }
            }
            st.push_back(s);
        };
        for (const auto& e : sn.log) { take(e.tx, e.end, false); }
        if (sn.hasCur && sn.active) { take(sn.cur, time(nullptr), true); }
        return st;
    }

    // main view "Station map": positions sent by M17 stations on the map of the drive test
    void drawM17Map(float w) {
        TetraM17Receiver::Snapshot sn = m17Rx.get();
        std::vector<m17map::Station> st = m17Stations(sn);
        const tiles::Provider* prov = currentMapProvider();
        tw::Text("%s", ui_text::T("Stations with position:"));
        tw::SameTextColored(tc::val(), "%d", (int)st.size());
        std::string ts = mapTiles.status();
        if (prov && ts == "offline") { ImGui::SameLine(); tw::TextColored(tc::warn(), "%s", ui_text::T("Map: offline")); }
        std::string mapBtn = std::string(ui_text::T("Map")) + ": " + (prov ? std::string(ui_text::T(prov->name.c_str())) : std::string(ui_text::T("Off")));
        ImGui::SameLine();
        float xr = ImGui::GetWindowContentRegionMax().x - tw::buttonWidth(mapBtn.c_str());
        if (xr > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(xr); }
        if (ImGui::Button((mapBtn + "##_m17_mapsel_" + name).c_str())) { ImGui::OpenPopup(CONCAT("##_m17_mappop_", name)); }
        if (ImGui::BeginPopup(CONCAT("##_m17_mappop_", name))) {
            std::string sel = mapTileKey;
            if (ImGui::Selectable(ui_text::T("Off"), sel.empty())) { sel.clear(); }
            tw::TextDisabled("%s", ui_text::T("Online (only the tiles in view, cached 30 days)"));
            for (auto& p : mapProviders) {
                if (ImGui::Selectable(ui_text::T(p.name.c_str()), sel == p.key)) { sel = p.key; }
            }
            if (!savedProviders.empty()) {
                ImGui::Separator();
                tw::TextDisabled("%s", ui_text::T("Saved maps (offline)"));
                for (size_t i = 0; i < savedProviders.size(); i++) {
                    if (ImGui::Selectable((savedProviders[i].name + "##_m17_saved_" + std::to_string(i)).c_str(), sel == savedProviders[i].key)) { sel = savedProviders[i].key; }
                }
            }
            if (sel != mapTileKey) {
                mapTileKey = sel;
                config.acquire();
                config.conf[name]["mapTiles"] = mapTileKey;
                config.release(true);
            }
            ImGui::EndPopup();
        }
        prov = currentMapProvider();
        mapTiles.setProvider(prov);
        m17Map.tiles = &mapTiles;
        m17Map.attribution = prov ? prov->attribution : std::string();
        GpsFix g = posFix();
        // the list of stations below the map: newest first, as many as fit in a third of the view
        const float rowH = ImGui::GetTextLineHeightWithSpacing();
        int nList = (int)(std::min)(st.size(), (size_t)(std::max)(1.0f, ImGui::GetContentRegionAvail().y / 3.0f / rowH));
        float mapH = ImGui::GetContentRegionAvail().y - (st.empty() ? 0.0f : (nList + 0.5f) * rowH);
        m17Map.draw(CONCAT("##_m17_map_", name), ImVec2(w, mapH), st, g.valid, g.lat, g.lon);
        std::vector<m17map::Station> so = st;
        std::sort(so.begin(), so.end(), [](const m17map::Station& a, const m17map::Station& b) { return a.heard > b.heard; });
        for (int i = 0; i < nList; i++) {
            const m17map::Station& s = so[i];
            std::string l = dmoClock(s.heard) + "  " + s.call + "  " + M17StationMap::fmtPos(s.lat, s.lon);
            if (g.valid) { l += "  |  " + M17StationMap::distText(g.lat, g.lon, s.lat, s.lon); }
            l += std::string("  |  ") + ui_text::T(s.aprs ? "APRS" : "GNSS (META)");
            tw::TextColored(s.live ? tc::good() : tc::val(), "%s", l.c_str());
        }
    }

    // transmissions (newest first)
    void drawM17Details(float w) {
        TetraM17Receiver::Snapshot sn = m17Rx.get();
        instHeader(ui_text::T("M17 transmissions"), w);
        if (ImGui::SmallButton(ui_text::L("Clear", "_m17_clear_" + name).c_str())) { m17Rx.clear(); }
        if (sn.log.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission received yet.")); return; }
        // packet mode messages (SMS, APRS, ...), newest first; at most a third of the page
        {
            int np = 0;
            for (const auto& e : sn.log) { if (e.tx.packet) { np++; } }
            if (np > 0) {
                ImGui::Spacing();
                tw::Text("%s", ui_text::T("Packets and SMS:"));
                const float lim = ImGui::GetCursorPosY() + ImGui::GetContentRegionAvail().y / 3.0f;
                int n = 0;
                for (auto it = sn.log.rbegin(); it != sn.log.rend() && ImGui::GetCursorPosY() < lim; ++it) {
                    const m17::Transmission& t = it->tx;
                    if (!t.packet) { continue; }
                    n++;
                    std::string l = dmoClock(it->start) + "  " + (t.lsfValid ? m17::decodeAddress(t.lsf.src) : std::string("--")) + " > " +
                                    (t.lsfValid ? m17::decodeAddress(t.lsf.dst) : std::string("--")) + ":  " + m17PacketText(t);
                    ImGui::PushTextWrapPos(0.0f);
                    ImGui::TextColored(t.pktCrcOk ? tc::val() : tc::warn(), "%s", l.c_str());
                    ImGui::PopTextWrapPos();
                }
                if (n < np) { tw::TextDisabled("%s %d", ui_text::T("more packets:"), np - n); }
                ImGui::Spacing();
            }
        }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV;
        if (!ImGui::BeginTable(CONCAT("##_m17_log_", name), 9, tf, ImVec2(w, ImGui::GetContentRegionAvail().y))) { return; }
        ImGui::TableSetupScrollFreeze(0, 1);
        const char* hd[9] = { "Time", "Duration", "Source", "Destination", "Type", "Frames", "Lost", "BER", "End" };
        for (int i = 0; i < 9; i++) { ImGui::TableSetupColumn(ui_text::T(hd[i])); }
        ImGui::TableHeadersRow();
        for (auto it = sn.log.rbegin(); it != sn.log.rend(); ++it) {
            const m17::Transmission& t = it->tx;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(dmoClock(it->start).c_str());
            ImGui::TableSetColumnIndex(1); ImGui::Text("%.1f s", t.endT - t.startT + 0.04);
            ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(t.lsfValid ? m17::decodeAddress(t.lsf.src).c_str() : "--");
            ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(t.lsfValid ? m17::decodeAddress(t.lsf.dst).c_str() : "--");
            ImGui::TableSetColumnIndex(4);
            if (t.bert) { ImGui::TextUnformatted("BERT"); }
            else if (t.lsfValid) {
                std::string ty = m17TypeText(t.lsf);
                if (t.lsf.encType != 0) { ty += " | " + m17EncText(t.lsf); }
                if (t.packet && t.pktTypeValid && t.pktCrcOk) { const char* pn = m17ProtoName(t.pktType); ty += std::string(" | ") + (pn ? pn : "?"); }
                ImGui::TextUnformatted(ty.c_str());
            }
            else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(5); ImGui::Text("%d", t.frames);
            ImGui::TableSetColumnIndex(6); ImGui::Text("%d", t.lost);
            ImGui::TableSetColumnIndex(7);
            if (t.bitsTotal) { ImGui::Text("%.2f %%", 100.0 * t.ber()); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(8); ImGui::TextUnformatted(ui_text::T(m17EndText(t)));
        }
        ImGui::EndTable();
    }

    // ---------------- Direct mode (DMO) ----------------
    // DMO view instead of the cell: operating mode "DMO", or "Auto" with DM bursts in the last 30 s
    bool dmoShown() {
        if (decoder_mode != 0 || dmoMode == 1 || radioStd != 0) { return false; }
        return dmoMode == 2 || dmoRx.recent(30.0);
    }

    static const char* dmoEncText(int enc) {
        switch (enc) {
        case 0: return "no encryption (DM-1)";
        case 1: return "air interface encryption DM-2-C";
        case 2: return "air interface encryption DM-2-A";
        default: return "air interface encryption DM-2-B";
        }
    }

    std::string dmoSsiText(uint32_t ssi, bool group) {
        std::string c, inf;
        describeSsi(ssi, group ? TetraSubscriber::KIND_GROUP : TetraSubscriber::KIND_INDIVIDUAL, c, inf);
        std::string r = std::to_string(ssi);
        if (group && !inf.empty()) { r += " " + inf; }
        else if (!group && !c.empty()) { r += " " + c; }
        return r;
    }

    static std::string dmoClock(time_t t) {
        struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &t);
#else
        localtime_r(&t, &lt);
#endif
        char b[16];
        strftime(b, sizeof(b), "%H:%M:%S", &lt);
        return b;
    }

    std::string dmoSdsText(const dmo::Event& e) {
        if (e.enc >= 2) { return ui_text::T("encrypted"); }
        switch (e.sdti) {
        case 0: case 1: { char b[32]; snprintf(b, sizeof(b), "%s %u", ui_text::T("user data"), e.userData); return b; }
        case 2: return ui_text::T("user data (64 bit)");
        case 4: { char b[40]; snprintf(b, sizeof(b), "%s %u", ui_text::T("status"), e.userData); return b; }
        case 3:
            if (e.sds.hasText) { return e.sds.text; }
            if (e.sds.what == sds::RX_REPORT) { return ui_text::T("delivery report"); }
            return std::string("PID ") + std::to_string(e.sds.pid) + " (" + std::to_string(e.sdsBits) + " bit)";
        default: return ui_text::T("not readable");
        }
    }

    // compact block (side panel of the instrument view), same layout as drawCellCompact
    void drawDmoCompact(float w) {
        TetraDmoReceiver::Snapshot sn = dmoRx.get();
        const dmo::Status& st = sn.st;
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit;
        if (!ImGui::BeginTable(CONCAT("##_inst_dmo_", name), 2, tf, ImVec2(w, 0.0f))) { return; }
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* t) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(t)); ImGui::TableSetColumnIndex(1); };
        bool live = sn.lastBurst != 0 && difftime(time(nullptr), sn.lastBurst) <= 3.0;
        lbl("Channel");
        if (!sn.running) { ImGui::TextDisabled("%s", ui_text::T("receiver off")); }
        else if (sn.lastBurst == 0) { ImGui::TextDisabled("%s", ui_text::T("no DM bursts yet")); }
        else if (live) { ImGui::TextColored(tc::good(), "%s", ui_text::T(st.speech ? "speech" : (st.call ? "reserved" : "signalling"))); }
        else { ImGui::TextColored(tc::grey(), "%s", ui_text::T("free")); }
        if (st.call || st.src) {
            lbl("Call");
            std::string d = std::string(ui_text::T(st.group ? "group" : "individual")) + " " + dmoSsiText(st.dst, st.group);
            ImGui::TextColored(st.call ? tc::val() : tc::grey(), "%s", d.c_str());
            lbl("Talker");
            ImGui::TextColored(st.speech ? tc::good() : tc::grey(), "%s", dmoSsiText(st.src, false).c_str());
            lbl("MNI");
            ImGui::TextColored(tc::val(), "MCC %u  MNC %u", (unsigned)(st.mni >> 14), (unsigned)(st.mni & 0x3fff));
            lbl("Security");
            bool enc = st.enc != 0 || st.e2e;
            ImGui::TextColored(enc ? tc::warn() : tc::val(), "%s", ui_text::T(st.e2e && st.enc == 0 ? "end-to-end encrypted" : dmoEncText(st.enc)));
        }
        if (st.lastMsg >= 0) {
            lbl("Packet data");
            ImGui::TextColored(tc::val(), "%s", dmo::msgName(st.lastMsg));
        }
        if (sn.lastBurst != 0) {
            lbl("Carrier");
            ImGui::TextColored(tc::val(), "%+.0f Hz | %.1f dBFS", st.freqHz, st.levelDb);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Frequency offset of the last burst against the TETRA VFO (phase rotation per\n"
                                                   "symbol) and its mean power (bursts only, not between them)."));
            }
        }
        if (!sn.sds.empty()) {
            const TetraDmoReceiver::LogEntry& l = sn.sds.back();
            lbl("SDS");
            std::string t = dmoClock(l.wall) + " " + std::to_string(l.ev.src) + ": " + dmoSdsText(l.ev);
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(tc::val(), "%s", t.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // DM transmitters (EN 300 396-2 V1.4.1, limits checked against the PDF):
    //  6.6.1.2 (p.26): RMS vector error < 0.1 and peak < 0.3 in any burst, |C0| < 5 %;
    //    judged on bursts whose ideal symbols come from CRC-checked blocks (DSB, STCH,
    //    SCH/F); speech bursts (symbol decisions) are indicative, as for the uplink
    //  7.4 (p.34): carrier frequency better than +-1.0 kHz, every burst; against the
    //    channel (tuned frequency on the 6.25 kHz raster) through the SDR reference,
    //    so only judged with an external or calibrated reference
    //  bursts with an input peak above -3 dBFS (receiver overdriven) are not judged
    // DM transmitter under test: power class and transmit power (limits of EN 300 396-2 6.4.3.2 and 6.4.6)
    void drawDmoTxSettings() {
        instHeader(ui_text::T("DM transmitter under test"), ImGui::GetContentRegionAvail().x, "EN 300 396-2");
        bool ch = false;
        if (tw::Toggle(ui_text::L("Power class 4, 4L, 5 or 5L", "_inst_dmoc45_" + name).c_str(), &dmoClass45)) { ch = true; }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("DMO power class of the transmitter (EN 300 396-2 6.4.2): classes 4, 4L, 5 and 5L\n"
                                               "have other limits for the adjacent power at 25 kHz (-55 instead of -60 dBc)\n"
                                               "and for the switching transients (-45 instead of -50 dBc)."));
        }
        if (tw::Toggle(ui_text::L("Transmit power known", "_inst_dmopk_" + name).c_str(), &dmoPowerKnown)) { ch = true; }
        if (dmoPowerKnown) {
            tw::SameLineFor(90.0f * style::uiScale + tw::textWidth("dBm") + ImGui::GetStyle().ItemInnerSpacing.x);
            ImGui::SetNextItemWidth(90.0f * style::uiScale);
            if (ImGui::InputFloat(CONCAT("dBm##_inst_dmopw_", name), &dmoPowerDbm, 1.0f, 3.0f, "%.1f")) { dmoPowerDbm = std::clamp(dmoPowerDbm, -30.0f, 50.0f); ch = true; }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Output power of the DM transmitter at its antenna (e.g. 12.6 dBm for 18 mW,\n"
                                               "32.6 dBm for 1.8 W). EN 300 396-2 sets no requirement below -36 dBm for the\n"
                                               "power outside the burst, the adjacent power and the switching transients;\n"
                                               "over the air only this value converts that to dBc."));
        }
        if (ch) {
            config.acquire();
            config.conf[name]["dmoClass45"] = dmoClass45;
            config.conf[name]["dmoPowerKnown"] = dmoPowerKnown;
            config.conf[name]["dmoPowerDbm"] = dmoPowerDbm;
            config.release(true);
        }
    }
    // time mask, adjacent power and switching transients of one DM transmitter
    void drawDmoMaskRows(const TetraDmoReceiver::Sender& sd, double channelHz) {
        if (!sd.hasMask) { return; }
        const dmo_mask::Result& r = sd.mask;
        dmo_mask::Verdict v = dmo_mask::judge(r, channelHz, dmoClass45, false, dmoPowerKnown, dmoPowerDbm);
        auto state = [](int verdict, bool rxLimited) { return verdict == 1 ? ST_OK : (verdict == 0 ? ST_BAD : (rxLimited ? ST_WARN : ST_NONE)); };
        char lim[48];
        const int nMask = (std::min)(r.nUp, r.nDn);
        if (r.nUp > 0 && r.nDn > 0) {
            if (nMask < dmo_mask::TARGET) { snprintf(lim, sizeof(lim), "%d/%d", nMask, dmo_mask::TARGET); }
            else if (v.maskLimitedByRx) { snprintf(lim, sizeof(lim), "%s", ui_text::T("receiver")); }
            else { snprintf(lim, sizeof(lim), "+6 / +3 / %.0f", v.lmin); }
            measRow("Time mask 6.4.6", state(v.mask, v.maskLimitedByRx), lim, "%+.1f / %+.1f / %.0f dBc", r.t1, r.t3, (std::max)(r.before, r.after));
        }
        if (r.nAcp > 0) {
            double a25 = (std::max)(r.acp[2], r.acp[3]), a50 = (std::max)(r.acp[1], r.acp[4]), a75 = (std::max)(r.acp[0], r.acp[5]);
            if (r.nAcp < dmo_mask::TARGET) { snprintf(lim, sizeof(lim), "%d/%d", r.nAcp, dmo_mask::TARGET); }
            else if (v.acpLimitedByRx) { snprintf(lim, sizeof(lim), "%s", ui_text::T("receiver")); }
            else { snprintf(lim, sizeof(lim), "%.0f/%.0f/%.0f", v.acpLim[0], v.acpLim[1], v.acpLim[2]); }
            measRow("ACP 6.4.3.2.1", state(v.acp, v.acpLimitedByRx), lim, "%.0f / %.0f / %.0f dBc", a25, a50, a75);
        }
        if (r.nTrUp + r.nTrDn > 0) {
            const int nTr = (std::min)(r.nTrUp, r.nTrDn);
            if (nTr < dmo_mask::TARGET) { snprintf(lim, sizeof(lim), "%d/%d", nTr, dmo_mask::TARGET); }
            else { snprintf(lim, sizeof(lim), "%.0f dBc", v.trLim); }
            measRow("Transients 6.4.3.2.2", state(v.transient, false), lim, "%.1f dBc", r.transient);
        }
        if (std::isfinite(r.floorDbc)) { measRow("Receiver floor", ST_NONE, "", "%.0f dBc", r.floorDbc); }
    }
    void drawDmoMeasTable(float w) {
        TetraDmoReceiver::Snapshot sn = dmoRx.get();
        instHeader(ui_text::T("DM transmitters"), w, "EN 300 396-2");
        if (sn.senders.empty()) {
            tw::TextDisabled("%s", ui_text::T("no DM bursts measured yet"));
            return;
        }
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_dmomeas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());
        const float rowH = style::valueFont->FontSize + 2.0f * ImGui::GetStyle().CellPadding.y;
        int shown = 0;
        for (const TetraDmoReceiver::Sender& sd : sn.senders) {
            // a sender takes up to 11 rows; the others are only counted (the column never scrolls)
            if (shown > 0 && ImGui::GetContentRegionAvail().y < 12.5f * rowH) { break; }
            shown++;
            std::string head = sd.ssi ? issiText(sd.ssi) : std::string(ui_text::T("sender not known"));
            measSection(head.c_str());
            if (sd.chk.n > 0) {
                const TetraDmoReceiver::VeAgg& a = sd.chk;
                int s = (a.rmsMax < dmo_vem::RMS_LIMIT && a.peakMax < dmo_vem::PEAK_LIMIT && a.c0Max < 0.05) ? ST_OK : ST_BAD;
                measRow("Mod. accuracy 6.6.1.2", s, "10 / 30 %", "%.1f / %.0f %% (%d)", a.rmsMax * 100.0, a.peakMax * 100.0, a.n);
            }
            else { measRow("Mod. accuracy 6.6.1.2", ST_NONE, "10 / 30 %", "--"); }
            if (sd.dec.n > 0) {
                const TetraDmoReceiver::VeAgg& a = sd.dec;
                measRow("Mod. acc. (speech)", ST_NONE, ui_text::T("indicative"), "%.1f / %.0f %% (%d)", a.rmsMax * 100.0, a.peakMax * 100.0, a.n);
            }
            if (sd.nFreq > 0) {
                double mean = sd.freqSum / sd.nFreq;
                if (freqRef == 0) { measRow("Freq. error 7.4", ST_NONE, ui_text::T("indicative"), "%+.1f Hz (max %.0f)", mean, sd.freqMaxAbs); }
                else { measRow("Freq. error 7.4", sd.freqMaxAbs < dmo_vem::FREQ_LIMIT_HZ ? ST_OK : ST_BAD, "±1.0 kHz", "%+.1f Hz (max %.0f)", mean, sd.freqMaxAbs); }
                // receiver noise above about 3 % of vector error: the result includes the receiver
                bool low = sd.noiseVeMax > dmo_vem::NOISE_VE_HINT;
                if (sd.nSnr > 0) { measRow("SNR", low ? ST_WARN : ST_NONE, low ? ui_text::T("too low") : "", "%.0f dB", sd.snrSum / sd.nSnr); }
            }
            drawDmoMaskRows(sd, sn.channelHz);
            // slave or idle DM-MS against the master (EN 300 396-2 7.5): last slave burst, failures counted
            if (sd.nSync > 0) {
                measRow("Slave sync 7.5", sd.syncBad == 0 ? ST_OK : ST_BAD, sd.syncFine ? "±100 Hz / ¼" : "±250 Hz / ½", "%+.0f Hz / %+.2f (%d)", sd.syncDf, sd.syncDt, sd.nSync);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Transmission as slave or idle DM-MS (request, answer) against the master %s:\n"
                                                 "frequency in Hz and burst timing in symbols of the last such burst, number of bursts.\n"
                                                 "EN 300 396-2 7.5: +-250 Hz and 1/2 symbol in the first multiframe after the\n"
                                                 "synchronisation, +-100 Hz and 1/4 symbol afterwards. Measured with the same\n"
                                                 "receiver as the master: the reference of the SDR drops out.\n"
                                                 "Outside the limit: %d of %d, largest %.0f Hz / %.2f symbol."),
                                      issiText(sd.syncMaster).c_str(), sd.syncBad, sd.nSync, sd.syncDfMaxAbs, sd.syncDtMaxAbs);
                }
            }
            // not judged: input peak above -3 dBFS (receiver, not transmitter); not measurable:
            // decisions unlike the burst or not sure (noise, false match, gap in the I/Q stream)
            if (sd.overload > 0) { measRow("Overdriven", ST_WARN, "-3 dBFS", "%d %s", sd.overload, ui_text::T("bursts")); }
            if (sd.rejected > 0) { measRow("Not measurable", ST_NONE, "", "%d %s", sd.rejected, ui_text::T("bursts")); }
        }
        ImGui::EndTable();
        if (shown < (int)sn.senders.size()) { tw::TextDisabled("%s %d", ui_text::T("more transmitters:"), (int)sn.senders.size() - shown); }
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        tw::TextDisabled("%s %.6f MHz | %s: %s", ui_text::T("Channel"), sn.channelHz / 1e6, ui_text::T("Reference"), ui_text::T(refs[std::clamp(freqRef, 0, 2)]));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("The frequency error refers to the channel: the tuned frequency on the 6.25 kHz\n"
                                               "raster of TETRA carriers. It is measured against the reference of the SDR: only\n"
                                               "with an external 10 MHz reference or a manual calibration is it judged against\n"
                                               "the limit (Frequency reference in the settings)."));
        }
    }
    // details (Network & cell section): compact block, counters, messages and DM-SDS
    void drawDmoDetails(float w) {
        TetraDmoReceiver::Snapshot sn = dmoRx.get();
        const dmo::Status& st = sn.st;
        instHeader(ui_text::T("Direct mode (DMO)"), w, ui_text::T("EN 300 396"));
        drawDmoCompact(w);
        tw::Text("%s", ui_text::T("Bursts:"));
        tw::SameTextColored(tc::val(), "DSB %llu (%s %llu) | DNB %llu | %s %llu",
                            (unsigned long long)st.dsbOk, ui_text::T("CRC errors"), (unsigned long long)st.dsbBad,
                            (unsigned long long)(st.dnb1 + st.dnb2), ui_text::T("speech slots"), (unsigned long long)st.tch);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("DSB: synchronization bursts (DMAC-SYNC, CRC checked), DNB: normal bursts\n"
                                               "(speech, stolen and signalling slots), EN 300 396-2 9.4.3."));
        }
        if (ImGui::SmallButton(ui_text::L("Clear", "_dmo_clear_" + name).c_str())) { dmoRx.clear(); }
        if (!sn.sds.empty()) {
            ImGui::Spacing();
            tw::Text("%s", ui_text::T("DM-SDS:"));
            for (auto it = sn.sds.rbegin(); it != sn.sds.rend(); ++it) {
                const dmo::Event& e = it->ev;
                std::string t = dmoClock(it->wall) + "  " + std::to_string(e.src) + " > " + dmoSsiText(e.dst, false) + ":  " + dmoSdsText(e);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextColored(tc::val(), "%s", t.c_str());
                ImGui::PopTextWrapPos();
            }
        }
        if (!sn.log.empty()) {
            ImGui::Spacing();
            tw::Text("%s", ui_text::T("Calls and messages:"));
            int n = 0;
            for (auto it = sn.log.rbegin(); it != sn.log.rend() && n < 20; ++it, n++) {
                const dmo::Event& e = it->ev;
                std::string what;
                ImVec4 col = tc::val();
                if (e.kind == dmo::Event::CALL_START) {
                    what = std::string(ui_text::T("Call start")) + ", " + ui_text::T(e.group ? "group" : "individual");
                    col = tc::good();
                }
                else if (e.kind == dmo::Event::CALL_END) { what = ui_text::T("Call end"); col = tc::grey(); }
                else { what = dmo::msgName(e.msgType); }
                std::string t = dmoClock(it->wall) + "  " + what + "  " + std::to_string(e.src) + " > " + std::to_string(e.dst);
                if (e.kind == dmo::Event::CALL_START && (e.enc || e.e2e)) { t += std::string("  ") + ui_text::T("encrypted"); col = tc::warn(); }
                ImGui::TextColored(col, "%s", t.c_str());
            }
        }
    }

    void drawCellCompact(float w) {
        int st = osmotetradecoder.getRxState();
        if (st != 2 || osmotetradecoder.getMcc() == 0) { tw::TextDisabled("%s", ui_text::T("no cell yet")); return; }
        const tetra_display_state* d = osmotetradecoder.getDisplay();
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit;
        if (!ImGui::BeginTable(CONCAT("##_inst_cell_", name), 2, tf, ImVec2(w, 0.0f))) { return; }
        // value column limited to the column width: long values wrap instead of widening the table
        ImGui::TableSetupColumn("l", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        // values in the value font, labels in the base font
        ImGui::PushFont(style::valueFont);
        auto lbl = [&](const char* t) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(t)); ImGui::TableSetColumnIndex(1); };
        lbl("DL / UL");
        ImGui::TextColored(tc::val(), "%.4f / %.4f MHz", osmotetradecoder.getDlFreq() / 1e6, osmotetradecoder.getUlFreq() / 1e6);
        if (d && d->sysinfo_valid) {
            lbl("Carrier / LA");
            ImGui::TextColored(tc::val(), "%d  LA %d", d->main_carrier, d->la);
        }
        lbl("Timeslots");
        for (int i = 0; i < 4; i++) {
            if (i > 0) { ImGui::SameLine(); }
            switch (osmotetradecoder.getTimeslotContent(i)) {
            case 0: ImGui::TextColored(tc::lgrey(), "UL"); break;
            case 1: ImGui::TextColored(tc::magenta(), "DATA"); break;
            case 2: ImGui::TextColored(tc::val(), "NDB"); break;
            case 3: ImGui::TextColored(tc::cyan(), "SYNC"); break;
            case 4: ImGui::TextColored(tc::good(), "VOICE"); break;
            default: ImGui::TextDisabled("--"); break;
            }
        }
        lbl("Security");
        bool air = osmotetradecoder.getAirEncryption();
        ImGui::TextColored(air ? tc::warn() : tc::val(), "%s", ui_text::T(air ? "encryption offered" : "no encryption"));
        if (d && d->ext_valid) {
            bool auth = ((d->ext_services >> 12) & 0x80) != 0;
            std::string at = std::string("| ") + ui_text::T(auth ? "authentication required" : "no authentication");
            // second line when the column is too narrow (no sideways scrolling)
            ImGui::SameLine();
            if (ImGui::GetContentRegionAvail().x < ImGui::CalcTextSize(at.c_str()).x) { ImGui::NewLine(); }
            ImGui::TextColored(tc::val(), "%s", at.c_str());
        }
        if (d && d->sysinfo_valid) {
            lbl("Access");
            ImGui::TextColored(tc::val(), "min %d dBm | MS max %d dBm", -125 + 5 * d->rxlev_access_min, d->ms_txpwr_max ? 10 + 5 * d->ms_txpwr_max : 0);
        }
        lbl("Services");
        struct Sv { const char* t; bool on; };
        Sv sv[] = { { "Voice", osmotetradecoder.getVoiceService() != 0 }, { "Packet data", osmotetradecoder.getSndcpData() != 0 },
                    { "Circuit data", osmotetradecoder.getCircuitData() != 0 }, { "Registration", osmotetradecoder.getRegMandatory() != 0 },
                    { "Priority cell", osmotetradecoder.getPriorityCell() != 0 } };
        float x0 = ImGui::GetCursorPosX();
        float colW = ImGui::GetContentRegionAvail().x;
        float used = 0.0f;
        bool first = true;
        for (auto& s : sv) {
            const char* t = ui_text::T(s.t);
            float tw_ = ImGui::CalcTextSize(t).x + ImGui::GetFontSize();
            if (!first) {
                if (used + tw_ > colW) { used = 0.0f; ImGui::SetCursorPosX(x0); }
                else { ImGui::SameLine(); }
            }
            ImGui::TextColored(s.on ? tc::good() : tc::grey(), "%s", t);
            used += tw_;
            first = false;
        }
        ImGui::EndTable();
        ImGui::PopFont();
    }

    // live values of the TETRA radio beside the drive map (only when connected)
    void drawRadioLive() {
        if (rstream.isRunning()) {
            RadioStreamState r = rstream.get();
            tw::TextDisabled("%s", ui_text::T("Radio level:")); ImGui::SameLine();
            if (r.haveLevel) {
                tw::TextColored(tc::val(), "%d dBm", r.rssiDbm);
                tw::SameTextDisabled("  C1 %d dB", r.c1);
                if (r.carrierMHz() > 0) { tw::SameTextDisabled("  %.4f MHz", r.carrierMHz()); }
            }
            else { tw::TextColored(tc::warn(), "%s", ui_text::T(r.streaming ? "no level" : "no stream")); }
        }
        if (pei.isRunning()) {
            PeiState p = pei.get();
            tw::TextDisabled("%s", ui_text::T("Radio (PEI):")); ImGui::SameLine();
            if (!p.connected) { tw::TextColored(tc::warn(), "%s", ui_text::T("not answering")); }
            else {
                tw::TextColored(p.registered() ? tc::good() : tc::bad(), "%s", ui_text::T(pei::regText(p.regStat)));
                if (p.la >= 0) { tw::SameTextDisabled("  LA %d", p.la); }
            }
            if (p.pingOn) {
                tw::TextDisabled("%s", ui_text::T("SDS ping:")); ImGui::SameLine();
                drawPingResult(p, false);
            }
        }
    }

    void drawInstDriveSide(float w) {
        drawBigValues(w);
        ImGui::Spacing();
        GpsFix g = posFix();
        if (g.valid) {
            tw::TextDisabled("Position:"); ImGui::SameLine(); tw::TextColored(tc::val(), "%.5f, %.5f", g.lat, g.lon);
            if (g.hdop > 0) { tw::TextDisabled(ui_text::T("Speed / HDOP:")); ImGui::SameLine(); tw::TextColored(tc::val(), "%.0f km/h | %.1f", g.speedKmh, g.hdop); }
            else { tw::TextDisabled("Speed:"); ImGui::SameLine(); tw::TextColored(tc::val(), "%.0f km/h", g.speedKmh); }   // radio: no HDOP
        }
        TetraMeasurements::CellLock lock = meas.getCellLock();
        drawRadioLive();
        if (lock.active) {
            TetraMeasSnapshot m = meas.get();
            tw::TextDisabled("%s", ui_text::T("Cell lock:")); ImGui::SameLine();
            tw::TextColored(m.cellMatch == 1 ? tc::good() : tc::bad(), "%03d/%d CC %d %.4f MHz", lock.mcc, lock.mnc, lock.cc, lock.dlFreq / 1e6);
        }
        if (meas.isLogging()) { tw::TextDisabled("%s", meas.getLogPath().c_str()); }
    }

    // ---- measured values with limit and assessment ----
    // Limits (TS 100 394-1 V4.1.1 and TS 100 392-2 V3.10.1, checked against the PDFs):
    //  TS 100 394-1 7.3.1.2 / TS 100 392-2 6.6.1.2: vector error rms < 10 % in any burst,
    //    peak < 30 %, residual carrier |C0| < 5 % of |S(k)| in any burst (pi/4-DQPSK), BS and MS
    //  TS 100 394-1 7.3.2.2: frequency error BS +-0.2 ppm up to 520 MHz, +-0.1 ppm above; MS +-100 Hz
    //  The limits apply to the method of TS 100 394-1 10.1.3 ("Mod. accuracy 10.1.3"). The fast
    //  EVM and residual carrier of the symbol extractor (decision-directed, not per burst, behind
    //  the tracking loops) are guide values: above the limit they are marked as a warning, not
    //  as a failure. Values without a normative limit (IRR, error split, BER, CRC) are guide values.
    // rows left out when the table does not fit the column (1366 x 700 with the uplink
    // rows): values without a limit first; their state still counts for the message line
    static constexpr const char* measDropOrder[3] = { "Error phase / ampl.", "I/Q imbalance (IRR)", "Bursts/s | sync lost" };
    int measDropN = 0;
    void measRow(const char* label, int st, const char* limit, const char* fmt, ...) {
        char buf[128];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        bool skip = false;
        for (int i = 0; i < measDropN; i++) { if (strcmp(label, measDropOrder[i]) == 0) { skip = true; } }
        if (skip) {
            if (st > instWorst) {
                instWorst = st;
                if (st == ST_BAD) { instWorstText = std::string(ui_text::T(label)) + ": " + buf + "  (" + (limit ? limit : "") + ")"; }
            }
            return;
        }
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); baseTextBesideValue(true, ui_text::T(label));
        ImGui::TableSetColumnIndex(1); ImGui::PushFont(style::valueFont); ImGui::TextColored(tc::val(), "%s", buf); ImGui::PopFont();
        ImGui::TableSetColumnIndex(2); baseTextBesideValue(true, limit ? limit : "");
        ImGui::TableSetColumnIndex(3); ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 0.5f * (style::valueFont->FontSize - style::baseFont->FontSize)); instDot(st);
        if (st > instWorst) {
            instWorst = st;
            if (st == ST_BAD) { instWorstText = std::string(ui_text::T(label)) + ": " + buf + "  (" + (limit ? limit : "") + ")"; }
        }
    }
    void measSection(const char* t) {
        ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(ui_text::T(t));
    }
    void drawMeasTable(float w, bool notes = true) {
        float ty0 = ImGui::GetCursorPosY();
        {
            // full height from the last frame (rows left out added back), then as many rows out as needed
            float rowH = measTableH > 0.0f ? style::valueFont->FontSize + 2.0f * ImGui::GetStyle().CellPadding.y : 0.0f;
            float full = measTableH + measDropN * rowH, avail = ImGui::GetContentRegionAvail().y;
            measDropN = (rowH > 0.0f && full > avail) ? std::clamp((int)std::ceil((full - avail) / rowH), 0, 3) : 0;
        }
        instWorst = ST_NONE;
        instWorstText.clear();
        instHeader(ui_text::T("Measured values"), w);
        TetraMeasSnapshot m = meas.get();
        bool syn = m.valid && m.symSync;
        ImGuiTableFlags tf = ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg;
        if (!ImGui::BeginTable(CONCAT("##_inst_meas_", name), 4, tf)) { return; }
        float ca, cb, cc;
        measColWidths(ca, cb, cc);
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthFixed, ca);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, cb);
        ImGui::TableSetupColumn("c", ImGuiTableColumnFlags_WidthFixed, cc);
        ImGui::TableSetupColumn("d", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize());

        measSection("Modulation");
        if (syn) {
            float evm = compOriginOffset ? 100.0f * powf(10.0f, -m.merExclDb / 20.0f) : m.evmPct;
            float evmPk = compOriginOffset ? m.evmPeakExclPct : m.evmPeakPct;
            int s = (evm < 10.0f && evmPk < 30.0f) ? ST_OK : ST_WARN;   // guide value, see above
            measRow("EVM rms / peak", s, "10 / 30 %", "%.1f / %.0f %%", evm, evmPk);
            float ph = symbolExtractor.getPhaseErrDeg(), am = symbolExtractor.getAmpErrPct();
            measRow("Error phase / ampl.", ST_NONE, ui_text::T("guide"), "%.1f %% / %.1f %%", ph * 3.14159265f / 180.0f * 100.0f, am);
            // residual carrier: 20 lg(0.05) = -26 dB
            measRow("Residual carrier", m.iqOffsetDb < -26.0f ? ST_OK : ST_WARN, "-26 dB (5 %)", "%.1f dB", m.iqOffsetDb);   // guide value
            float irr = symbolExtractor.getImageRejectionDb();
            measRow("I/Q imbalance (IRR)", irr >= 30.0f ? ST_OK : ST_WARN, ui_text::T("guide"), "%.1f dB", irr);
        }
        else {
            measRow("EVM rms / peak", ST_NONE, "10 / 30 %", "--");
            measRow("Residual carrier", ST_NONE, "-26 dB (5 %)", "--");
        }
        if (vemRun) {
            TetraVemResult r = vemAn.get();
            if (r.n > 0 && !std::isnan(r.rmsMean)) {
                // TS 100 394-1 7.3.1.2: each limit in any burst, so the maxima over the bursts
                int s = (r.rmsMax < 0.10 && r.peakMax < 0.30 && r.c0Max < 0.05) ? ST_OK : ST_BAD;
                measRow("Mod. accuracy 10.1.3", s, "10 / 30 %", "%.1f / %.0f %% (%d)", r.rmsMax * 100.0, r.peakMax * 100.0, r.n);
            }
            if (r.nFreq > 0 && !std::isnan(r.errMaxAbs)) {
                // TS 100 394-1 7.3.2.2 / 10.2.2: every burst within the limit
                char limTxt[24];
                snprintf(limTxt, sizeof(limTxt), "±%.0f Hz", r.errLimitHz);
                if (freqRef == 0) { measRow("Freq. error 10.2.2", ST_NONE, ui_text::T("indicative"), "%+.1f Hz (max %.0f)", r.errMean, r.errMaxAbs); }
                else { measRow("Freq. error 10.2.2", r.errOut == 0 ? ST_OK : ST_BAD, limTxt, "%+.1f Hz (max %.0f)", r.errMean, r.errMaxAbs); }
            }
        }
        TetraBurstResult br = burstRun && burstAn.isRunning() ? burstAn.get() : TetraBurstResult();
        const TetraBurstResult::UlVem& uv = br.ulVem;
        if (uv.on && uv.chk.n > 0) {
            int s = (uv.chk.rmsMax < 0.10 && uv.chk.peakMax < 0.30 && uv.chk.c0Max < 0.05) ? ST_OK : ST_BAD;
            measRow("UL mod. accuracy", s, "10 / 30 %", "%.1f / %.0f %% (%d)", uv.chk.rmsMax * 100.0, uv.chk.peakMax * 100.0, uv.chk.n);
        }
        if (uv.on && uv.dec.n > 0) {
            measRow("UL mod. acc. (decisions)", ST_NONE, ui_text::T("indicative"), "%.1f / %.0f %% (%d)", uv.dec.rmsMax * 100.0, uv.dec.peakMax * 100.0, uv.dec.n);
        }

        measSection("Frequency and clock");
        if (syn) {
            bool high = m.refFreqHz > 520e6;
            double ppm = m.absErrValid ? m.absErrHz / (m.refFreqHz > 1e6 ? m.refFreqHz : 1e6) * 1e6 : m.carrierPpm;
            double hz = m.absErrValid ? m.absErrHz : m.carrierOffsetHz;
            if (freqRef == 0) { measRow("Carrier error", ST_NONE, ui_text::T("indicative"), "%+.0f Hz | %+.3f ppm", hz, ppm); }
            else { measRow("Carrier error", std::fabs(ppm) <= (high ? 0.1 : 0.2) ? ST_OK : ST_BAD, high ? "±0.1 ppm" : "±0.2 ppm", "%+.0f Hz | %+.3f ppm", hz, ppm); }
            measRow("Symbol clock", ST_NONE, "", "%+.1f ppm", m.symbolRatePpm);
        }
        else { measRow("Carrier error", ST_NONE, "", "--"); }
        if (uv.on && uv.n > 0) {
            // TS 100 392-2 7.8 a) / TS 100 394-1 10.2.1: the +-100 Hz of 7.3.2.2 are against the signals
            // received from the BS, not against the nominal frequency (that includes the BS error)
            measRow("UL frequency error", ST_NONE, ui_text::T(freqRef == 0 ? "indicative" : "guide"), "%+.1f Hz (max %.0f)", uv.freqMean, uv.freqMaxAbs);
            if (syn && m.absErrValid && m.dlFreq > 0 && m.ulFreq > 0 && burstSt.source == 0) {
                double sdr = m.absErrHz * (double)m.ulFreq / (double)m.dlFreq;
                double worst = (std::max)(std::fabs(uv.freqHi - sdr), std::fabs(uv.freqLo - sdr));   // any burst
                measRow("UL MS vs. BS", worst <= 100.0 ? ST_OK : ST_BAD, "±100 Hz", "%+.1f Hz (max %.0f)", uv.freqMean - sdr, worst);
            }
        }
        static const char* refs[3] = { "internal", "external 10 MHz", "calibrated" };
        measRow("Reference", freqRef == 0 ? ST_WARN : ST_OK, "", "%s", ui_text::T(refs[std::clamp(freqRef, 0, 2)]));

        measSection("Reception");
        if (m.valid) {
            bool cal = levelCalEff != 0.0f;
            int s = m.peakDbfs > -3.0f ? ST_BAD : ((m.levelDbfs > -15.0f || m.levelDbfs < -45.0f) ? ST_WARN : ST_OK);
            measRow("Level", s, "ADC", cal ? "%.1f dBm" : "%.1f dBFS", m.levelDbfs + (cal ? levelCalEff : 0.0f));
        }
        else { measRow("Level", ST_NONE, "", "--"); }
        if (syn) { measRow("MER", m.merDb >= 20.0f ? ST_OK : (m.merDb >= 12.0f ? ST_WARN : ST_BAD), ui_text::T("guide"), "%.1f dB", m.merDb); }
        if (decoder_mode == 0) {
            if (m.ber >= 0.0) { measRow("Raw BER", m.ber < 1e-3 ? ST_OK : (m.ber < 1e-2 ? ST_WARN : ST_BAD), ui_text::T("guide"), "%.1e", m.ber); }
            uint32_t ok = 0, fail = 0;
            for (int i = 0; i < 4; i++) { ok += m.crcOk[i]; fail += m.crcFail[i]; }
            if (ok + fail > 0) {
                double p = 100.0 * fail / (ok + fail);
                measRow("CRC errors", p < 1.0 ? ST_OK : (p < 5.0 ? ST_WARN : ST_BAD), ui_text::T("guide"), "%.1f %%", p);
            }
            measRow("Re-locks with slip", m.resyncSlip ? ST_BAD : ST_OK, "0", "%u", m.resyncSlip);
            measRow("Bursts/s | sync lost", ST_NONE, "", "%u | %u", m.bursts, m.syncLostTotal);
        }

        // receiving chain: samples and audio reach the analyzer in time
        measSection("System");
        if (m.inputRate > 0.0) {
            // same rule as the classic measurement section: deficit beyond the uncertainty = lost samples
            double tol = 3.0 * m.inputRateUncPpm + 50.0;
            bool loss = m.inputRatePpm < -tol;
            measRow("Input rate", loss ? ST_BAD : (std::fabs(m.inputRatePpm) > tol ? ST_WARN : ST_OK), "72000 S/s", "%+.0f ±%.0f ppm", m.inputRatePpm, m.inputRateUncPpm);
        }
        else { measRow("Input rate", ST_NONE, "72000 S/s", "--"); }
        {
            double droppedS = (double)audioDecoupler.getDroppedSamples() / 8000.0;
            measRow("Audio drops", droppedS > 0.0 ? ST_WARN : ST_OK, "", "%.1f s", droppedS);
        }
        ImGui::EndTable();
        measTableH = ImGui::GetCursorPosY() - ty0;
        if (!notes) { return; }
        float ny0 = ImGui::GetCursorPosY();
        ImGui::Spacing();
        tw::TextDisabled("TS 100 394-1 V4.1.1 7.3.1.2 / 7.3.2.2");
        tw::TextDisabled("%s", ui_text::T("EVM, residual carrier: guide values (standard: 10.1.3)"));
        measNotesH = ImGui::GetCursorPosY() - ny0;
    }

    // ---- alignment: big meters with tolerance band and reference ----
    void alignSetReference() {
        TetraMeasSnapshot m = meas.get();
        alignRef.set = m.valid && m.symSync;
        alignRef.t = time(nullptr);
        alignRef.hz = m.absErrValid ? m.absErrHz : m.carrierOffsetHz;
        alignRef.evm = compOriginOffset ? 100.0 * pow(10.0, -m.merExclDb / 20.0) : m.evmPct;
        alignRef.iq = m.iqOffsetDb;
        alignRef.ph = symbolExtractor.getPhaseErrDeg() * 3.14159265 / 180.0 * 100.0;
        alignRef.am = symbolExtractor.getAmpErrPct();
        alignRef.acp = NAN;
        if (txaRun) {
            TxAnalysisResult r = txa.get();
            if (r.valid) { alignRef.acp = (std::max)(r.acpDbc[2], r.acpDbc[3]); }
        }
    }

    // one meter: value, unit, scale lo..hi, green band zlo..zhi, reference marker
    // zlo..zhi is the good zone. limited: the value is set by the receiver's floor,
    // not by the transmitter (shown grey with a note)
    void alignMeter(const char* title, const char* limTxt, double v, const char* fmt, const char* unit, double lo, double hi,
                    double zlo, double zhi, double ref, bool valid, float w, float h, bool limited = false) {
        const float k = style::uiScale;
        ImGui::BeginChild((std::string("##_am_") + title + name).c_str(), ImVec2(w, h), true, ImGuiWindowFlags_NoScrollbar);
        float cw = ImGui::GetContentRegionAvail().x;
        instHeader(ui_text::T(title), cw, limTxt);
        char vb[64];
        if (valid) { snprintf(vb, sizeof(vb), fmt, v); } else { snprintf(vb, sizeof(vb), "--"); }
        // good: inside the zone, or past the end of the scale that the zone reaches
        bool inZone = valid && ((v >= zlo && v <= zhi) || (v < lo && zlo <= lo) || (v > hi && zhi >= hi));
        ImVec4 vc = !valid ? tc::grey() : limited ? tc::grey() : (inZone ? tc::good() : tc::bad());
        ImGui::PushFont(style::bigFont);
        ImGui::TextColored(vc, "%s", vb);
        ImGui::PopFont();
        ImGui::SameLine();
        ImGui::TextDisabled("%s", unit);
        if (valid && limited) {
            ImGui::SameLine();
            ImGui::TextColored(tc::warn(), "%s", ui_text::T("receiver limited"));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ui_text::T("Within 3 dB of the measurement floor: the transmitter may be better.\n"
                                                   "Raise the level (close to full scale, with an attenuator) and store the floor."));
            }
        }
        if (valid && alignDelta && alignRef.set && !std::isnan(ref)) {
            char db[48];
            snprintf(db, sizeof(db), "%+.*f %s", std::fabs(hi - lo) < 30.0 ? 1 : 0, v - ref, ui_text::T("to ref."));
            ImGui::SameLine();
            float x = ImGui::GetWindowContentRegionMax().x - ImGui::CalcTextSize(db).x;
            if (x > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(x); }
            ImGui::TextColored(tc::cyan(), "%s", db);
        }
        // bar
        ImVec2 p = ImGui::GetCursorScreenPos();
        float bh = 18.0f * k;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        auto xOf = [&](double x) { return p.x + (float)((std::clamp(x, lo, hi) - lo) / (hi - lo)) * cw; };
        ImVec4 bad = tc::bad(); bad.w = 0.25f;
        ImVec4 good = tc::good(); good.w = 0.30f;
        dl->AddRectFilled(p, ImVec2(p.x + cw, p.y + bh), ImGui::GetColorU32(bad), 3.0f);
        dl->AddRectFilled(ImVec2(xOf(zlo), p.y), ImVec2(xOf(zhi), p.y + bh), ImGui::GetColorU32(good));
        dl->AddRect(p, ImVec2(p.x + cw, p.y + bh), ImGui::GetColorU32(ImGuiCol_Border), 3.0f);
        if (alignRef.set && !std::isnan(ref)) {
            float xr = xOf(ref);
            for (float y = p.y - 3.0f * k; y < p.y + bh + 3.0f * k; y += 5.0f * k) {
                dl->AddLine(ImVec2(xr, y), ImVec2(xr, (std::min)(y + 3.0f * k, p.y + bh + 3.0f * k)), ImGui::GetColorU32(tc::cyan()), 2.0f);
            }
        }
        if (valid) {
            float xv = xOf(v);
            dl->AddRectFilled(ImVec2(xv - 2.0f * k, p.y - 5.0f * k), ImVec2(xv + 2.0f * k, p.y + bh + 5.0f * k), ImGui::GetColorU32(tc::val()), 2.0f);
            // outside the scale: an arrow at the end it went past
            if (v > hi || v < lo) {
                bool right = v > hi;
                float xa = right ? p.x + cw - 6.0f * k : p.x + 6.0f * k;
                float d = right ? -1.0f : 1.0f, my = p.y + bh * 0.5f;
                dl->AddTriangleFilled(ImVec2(xa - d * 0.0f, my), ImVec2(xa + d * 8.0f * k, my - 6.0f * k), ImVec2(xa + d * 8.0f * k, my + 6.0f * k),
                                      ImGui::GetColorU32(vc));
            }
        }
        ImGui::Dummy(ImVec2(cw, bh + 6.0f * k));
        char a[32], b[32];
        int dec = (std::fabs(hi - lo) < 30.0) ? 1 : 0;
        snprintf(a, sizeof(a), "%.*f", dec, lo);
        snprintf(b, sizeof(b), "%.*f %s", dec, hi, unit);
        ImGui::TextDisabled("%s", a);
        ImGui::SameLine();
        float x = ImGui::GetWindowContentRegionMax().x - ImGui::CalcTextSize(b).x;
        if (x > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(x); }
        ImGui::TextDisabled("%s", b);
        ImGui::EndChild();
    }

    void drawAlignMain() {
        TetraMeasSnapshot m = alignHold ? alignHoldSnap : meas.get();
        bool syn = m.valid && m.symSync;
        ImVec2 a = ImGui::GetContentRegionAvail();
        float gap = ImGui::GetStyle().ItemSpacing.x;
        float w = (a.x - gap) * 0.5f;
        float h = (std::max)(ImGui::GetFrameHeight() * 6.2f, 120.0f * style::uiScale);
        double fref = m.refFreqHz > 1e6 ? m.refFreqHz : 400e6;
        double hz = m.absErrValid ? m.absErrHz : m.carrierOffsetHz;
        // frequency: BS +-0.2 ppm (+-0.1 above 520 MHz), MS +-100 Hz (TS 100 394-1 7.3.2.2)
        double limHz = alignMs ? 100.0 : fref * (fref > 520e6 ? 0.1e-6 : 0.2e-6);
        char lt[48];
        snprintf(lt, sizeof(lt), alignMs ? "±100 Hz (MS)" : "±%.0f Hz (BS)", limHz);
        alignMeter("Freq. error", lt, hz, "%+.0f", "Hz", -2.0 * limHz, 2.0 * limHz, -limHz, limHz, alignRef.hz, syn, w, h);
        ImGui::SameLine();
        double evm = compOriginOffset ? 100.0 * pow(10.0, -m.merExclDb / 20.0) : m.evmPct;
        alignMeter("EVM rms", "10 %", evm, "%.1f", "%", 0.0, 15.0, 0.0, 10.0, alignRef.evm, syn, w, h);
        alignMeter("Residual carrier", "-26 dB (5 %)", m.iqOffsetDb, "%.1f", "dB", -60.0, -16.0, -60.0, -26.0, alignRef.iq, syn, w, h);
        ImGui::SameLine();
        double acp = NAN;
        bool acpLimited = false;
        if (txaRun) {
            TxAnalysisResult r = txa.get();
            if (r.valid) {
                int sd = r.acpDbc[2] >= r.acpDbc[3] ? 2 : 3;   // worse side
                acp = r.acpDbc[sd];
                acpLimited = acp - r.acpFloorDbc[sd] < 3.0;
            }
        }
        // ACP +-25 kHz, worse side, against the limit set under ACP limits (default -60 dBc, table 7.2)
        char acpLimTxt[32];
        snprintf(acpLimTxt, sizeof(acpLimTxt), "%.0f dBc (±25 kHz)", txaEffLimit(0));
        alignMeter("Adjacent channel", txaRun ? acpLimTxt : ui_text::T("TX spectrum off"), acp, "%.1f", "dBc", -80.0, -50.0, -80.0, (double)txaEffLimit(0), alignRef.acp, txaRun && !std::isnan(acp), w, h, acpLimited);
        if (!txaRun) {
            if (ImGui::SmallButton(ui_text::L("Start TX spectrum analysis", "_inst_txa_" + name).c_str())) { txaRun = true; saveTxaConfig(); }
        }
    }

    void drawAlignSide(float w) {
        instWorst = ST_NONE;
        TetraMeasSnapshot m = alignHold ? alignHoldSnap : meas.get();
        bool syn = m.valid && m.symSync;
        instHeader(ui_text::T("Error components"), w);
        if (ImGui::BeginTable(CONCAT("##_inst_align_", name), 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg)) {
            auto row = [&](const char* l, const char* fmt, double v, double ref) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::TextDisabled("%s", ui_text::T(l));
                ImGui::TableSetColumnIndex(1);
                if (!syn) { ImGui::TextDisabled("--"); return; }
                ImGui::TextColored(tc::val(), fmt, v);
                if (alignDelta && alignRef.set && !std::isnan(ref)) { ImGui::SameLine(); ImGui::TextColored(tc::cyan(), "%+.1f %s", v - ref, ui_text::T("to ref.")); }
            };
            row("Phase error", "%.1f %%", symbolExtractor.getPhaseErrDeg() * 3.14159265 / 180.0 * 100.0, alignRef.ph);
            row("Amplitude error", "%.1f %%", symbolExtractor.getAmpErrPct(), alignRef.am);
            row("EVM peak", "%.0f %%", m.evmPeakPct, NAN);
            row("I/Q imbalance (IRR)", "%.1f dB", symbolExtractor.getImageRejectionDb(), NAN);
            row("Symbol clock", "%+.1f ppm", m.symbolRatePpm, NAN);
            {
                bool cal = levelCalEff != 0.0f;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::TextDisabled("%s", ui_text::T("Level"));
                ImGui::TableSetColumnIndex(1);
                if (m.valid) { ImGui::TextColored(tc::val(), cal ? "%.1f dBm" : "%.1f dBFS", m.levelDbfs + (cal ? levelCalEff : 0.0f)); }
                else { ImGui::TextDisabled("--"); }
            }
            if (burstRun && burstAn.isRunning()) {
                TetraBurstResult br = burstAn.get();
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::TextDisabled("%s", ui_text::T("Uplink noise"));
                ImGui::TableSetColumnIndex(1);
                if (!std::isnan(br.gapDbfs)) { ImGui::TextColored(tc::val(), "%.1f dB", br.gapDbfs + m.levelCalDb); } else { ImGui::TextDisabled("--"); }
            }
            ImGui::EndTable();
        }
        if (syn) {
            double fref = m.refFreqHz > 1e6 ? m.refFreqHz : 400e6;
            double hz = m.absErrValid ? m.absErrHz : m.carrierOffsetHz;
            double limHz = alignMs ? 100.0 : fref * (fref > 520e6 ? 0.1e-6 : 0.2e-6);
            double evm = compOriginOffset ? 100.0 * pow(10.0, -m.merExclDb / 20.0) : m.evmPct;
            bool ok = std::fabs(hz) <= limHz && evm < 10.0 && m.evmPeakPct < 30.0 && m.iqOffsetDb < -26.0f;
            instWorst = ok ? ST_OK : ST_BAD;
        }
        ImGui::Spacing();
        instHeader(ui_text::T("SDR calibration"), w);
        drawCalibrateRow(this, meas.get());
        ImGui::Spacing();
        instHeader(ui_text::T("Procedure"), w);
        tw::TextDisabled("%s", ui_text::T("1 Set reference"));
        tw::TextDisabled("%s", ui_text::T("2 Adjust (crystal, level, I/Q, supply ...)"));
        tw::TextDisabled("%s", ui_text::T("3 Read the delta (blue = change to reference)"));
        if (freqRef == 0) {
            ImGui::Spacing();
            tw::TextColored(tc::warn(), "%s", ui_text::T("Frequency: without an external 10 MHz reference the\nSDR's own error is included (indicative)."));
        }
    }

    // ---- main view (instead of the waterfall) ----
    void drawInstMain() {
        frameWork();
        ImGui::BeginChild(CONCAT("##_inst_main_", name), ImVec2(0, 0), false);
        ImVec2 a = ImGui::GetContentRegionAvail();
        if (instPage > 0 && (instMode == IM_MONITOR || instMode == IM_MEASURE)) {
            drawInstPage(a.x);
        }
        else if (instMode == IM_MEASURE) {
            instHeader(ui_text::T(instViewName(instView)), a.x);
            a = ImGui::GetContentRegionAvail();
            float fy0 = ImGui::GetCursorPosY();
            mainFlexAvail = a.y;
            mainFlexUsed = 0.0f;
            switch (instView) {
            case IV_CONST: {
                a = ImGui::GetContentRegionAvail();
                float side = (std::max)(80.0f * style::uiScale, (std::min)(a.x, a.y));
                if (a.x > side) { ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (a.x - side) * 0.5f); }
                drawConstellation(side);
                break;
            }
            case IV_TXA: drawTxAnalysis(a.x); break;
            case IV_BURST: drawBursts(a.x); break;
            case IV_CARR: drawCarriers(a.x); break;
            case IV_TREND: drawTrends(a.x); break;
            case IV_MP: { bool was = mpRun; drawMultipath(a.x); if (was != mpRun) { saveMpConfig(); } break; }
            case IV_AUDIO: drawAudioQuality(a.x); break;
            case IV_M17MOD: if (opNxdn()) { drawNxdnMod(a.x); } else if (opP25()) { drawP25Mod(a.x); } else if (opYsf()) { drawYsfMod(a.x); } else if (opDmr()) { drawDmrMod(a.x); } else { drawM17Mod(a.x); } break;
            case IV_M17MAP: drawM17Map(a.x); break;
            case IV_FM: drawFmMod(a.x); break;
            case IV_DMR: drawDmrBurst(a.x); break;
            default: break;
            }
            if (mainFlexUsed > 0.0f) { mainFlexRest[instView] = ImGui::GetCursorPosY() - fy0 - mainFlexUsed; }
        }
        else if (instMode == IM_DRIVE) {
            drawDriveMain();
        }
        else if (instMode == IM_ALIGN) {
            drawAlignMain();
        }
        touch::dragScroll();
        ImGui::EndChild();
    }

    // ---- cell details / events in the main area (softkeys), instead of a window ----
    void drawInstPage(float w) {
        if (instPage == 2) {
            instHeader(ui_text::T("Events"), w);
            drawEventsBody(this, true);
            return;
        }
        if (opDmo()) { drawDmoDetails(w); return; }
        if (opM17()) { drawM17Details(w); return; }
        if (opFm()) { drawFmDetails(w); return; }
        if (opDmr()) { drawDmrDetails(w); return; }
        if (opYsf()) { drawYsfDetails(w); return; }
        if (opP25()) { drawP25Details(w); return; }
        if (opNxdn()) { drawNxdnDetails(w); return; }
        instHeader(ui_text::T("Cell details"), w);
        // sub pages instead of fold-out sections (a page never scrolls); a wide main
        // area shows the CRC table next to the cell data, a narrow one on a page of its own
        bool wide = w >= 640.0f * style::uiScale;
        std::string items = std::string(ui_text::T("Cell")) + '\0' + ui_text::T("Cell parameters") + '\0' + ui_text::T("Network & neighbour cells") + '\0';
        if (!wide) { items += std::string("CRC") + '\0'; }
        else if (cellSubPage == 3) { cellSubPage = 0; }
        tw::Segmented(CONCAT("_inst_cellsub_", name), &cellSubPage, items.c_str());
        ImGui::Spacing();
        if (cellSubPage == 1) { drawCellDetails(w, 1); return; }
        if (cellSubPage == 2) { drawCellDetails(w, 2); return; }
        TetraMeasSnapshot m = meas.get();
        if (cellSubPage == 3) {
            instHeader(ui_text::T("CRC of the logical channels"), w);
            drawCrcTable(this, m);
            return;
        }
        if (wide && ImGui::BeginTable(CONCAT("##_inst_cellpg_", name), 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            drawNetworkBody(ImGui::GetContentRegionAvail().x, false);
            ImGui::TableSetColumnIndex(1);
            instHeader(ui_text::T("CRC of the logical channels"), ImGui::GetContentRegionAvail().x);
            drawCrcTable(this, m);
            ImGui::EndTable();
        }
        else { drawNetworkBody(w, false); }
    }

    // ---- strip below the main view ----
    void drawInstBottom() {
        float w = ImGui::GetContentRegionAvail().x;
        ImGui::BeginChild(CONCAT("##_inst_bottom_", name), ImVec2(0, 0), false);
        if (stationsOn && decoder_mode == 0) { drawSubscribersBody(w, 0); }
        else if (decoder_mode == 0) { drawNetworkBody(w); }
        touch::dragScroll();
        ImGui::EndChild();
    }

    // ---- drive test: map of the drive ----
    void drawDriveMain() {
        // data: live track, or a drive loaded from a CSV log
        if (driveFile.pollChanged() && driveFile.pathIsValid()) { loadDrive(driveFile.expandString(driveFile.path)); }
        {
            // requests of the debug commands "inst drive" / "inst site" (tests, screenshots)
            std::string dr, sr;
            {
                std::lock_guard<std::mutex> lck(driveReqMtx);
                dr.swap(driveLoadReq);
                sr.swap(driveSiteReq);
            }
            if (!dr.empty()) { loadDrive(dr); }
            if (mapImgReq.exchange(false)) { saveMapImage(); }
            std::string tr;
            {
                std::lock_guard<std::mutex> lck(driveReqMtx);
                tr.swap(tileReq);
            }
            if (tr == "off") { mapTileKey.clear(); }
            else if (tr.rfind("file://", 0) == 0) {
                testProvider = { "test", "Test", tr, 18, "test tiles", 0, false, true };
                mapTileKey = "test";
            }
            else if (tr == "refresh") { refreshSavedMaps(); }
            else if (!tr.empty()) { mapTileKey = tr; }
            double la, lo;
            if (!sr.empty() && sscanf(sr.c_str(), "%lf %lf", &la, &lo) == 2) { setSite(true, la, lo); }
        }
        if (!driveLoaded) { driveSeq = meas.drive().copyIfChanged(driveSeq, drivePts); }
        driveMap.crcLimit = evalView.crcLimit;
        driveMap.siteValid = propView.bsValid;
        driveMap.siteLat = propView.bsLat;
        driveMap.siteLon = propView.bsLon;

        // header: value, number of points / file, fit, follow, clear or back to live
        int m = std::clamp(mapMetric, 0, 5);
        // no SDR running but the radio's stream: only the map value "Radio" has values (live track)
        if (!driveLoaded && !meas.get().sdrActive && rstream.isRunning()) { m = cov::RADIO; }
        std::string seg = std::string(ui_text::T("Level")) + '\0' + ui_text::T("MER") + '\0' + ui_text::T("BER") + '\0' + ui_text::T("Quality") + '\0' + ui_text::T("Radio") + '\0' + ui_text::T("Cell") + '\0' + '\0';
        if (tw::Segmented(CONCAT("_drv_metric_", name), &m, seg.c_str())) {
            mapMetric = m;
            config.acquire();
            config.conf[name]["mapMetric"] = mapMetric;
            config.release(true);
        }
        driveMap.metric = m;
        ImGui::SameLine();
        if (driveLoaded) {
            std::string fn = driveLoadedPath.substr(driveLoadedPath.find_last_of("/\\") == std::string::npos ? 0 : driveLoadedPath.find_last_of("/\\") + 1);
            tw::TextDisabled("%s: %d %s", fn.c_str(), (int)drivePts.size(), ui_text::T("points"));
        }
        else {
            tw::TextDisabled("%d %s", (int)drivePts.size(), ui_text::T("points"));
        }
        if (!driveLoadErr.empty()) { ImGui::SameLine(); tw::TextColored(tc::bad(), "%s", driveLoadErr.c_str()); }
        std::string ts = mapTiles.status();
        if (ts == "offline") { ImGui::SameLine(); tw::TextColored(tc::warn(), "%s", ui_text::T("Map: offline")); }
        const char* last = driveLoaded ? ui_text::T("Live") : ui_text::T("Clear");
        const tiles::Provider* prov = currentMapProvider();
        std::string mapBtn = std::string(ui_text::T("Map")) + ": " + (prov ? std::string(ui_text::T(prov->name.c_str())) : std::string(ui_text::T("Off")));
        float wr = tw::buttonWidth(mapBtn.c_str()) + tw::buttonWidth(ui_text::T("Fit")) + tw::chipWidth(ui_text::T("Follow")) + tw::buttonWidth(last) + 3 * ImGui::GetStyle().ItemSpacing.x;
        ImGui::SameLine();
        float xr = ImGui::GetWindowContentRegionMax().x - wr;
        if (xr < ImGui::GetCursorPosX()) { ImGui::NewLine(); }   // narrow: the buttons on their own line, at the right
        if (xr > ImGui::GetCursorPosX()) { ImGui::SetCursorPosX(xr); }
        if (ImGui::Button((mapBtn + "##_drv_mapsel_" + name).c_str())) { ImGui::OpenPopup(CONCAT("##_drv_mappop_", name)); }
        if (ImGui::BeginPopup(CONCAT("##_drv_mappop_", name))) {
            std::string sel = mapTileKey;
            if (ImGui::Selectable(ui_text::T("Off"), sel.empty())) { sel.clear(); }
            tw::TextDisabled("%s", ui_text::T("Online (only the tiles in view, cached 30 days)"));
            for (auto& p : mapProviders) {
                if (ImGui::Selectable(ui_text::T(p.name.c_str()), sel == p.key)) { sel = p.key; }
            }
            if (!savedProviders.empty()) {
                ImGui::Separator();
                tw::TextDisabled("%s", ui_text::T("Saved maps (offline)"));
                for (size_t i = 0; i < savedProviders.size(); i++) {
                    if (ImGui::Selectable((savedProviders[i].name + "##_drv_saved_" + std::to_string(i)).c_str(), sel == savedProviders[i].key)) {
                        sel = savedProviders[i].key;
                        auto& m = savedMaps[i];
                        driveMap.showArea(m.la0, m.lo0, m.la1, m.lo1);
                    }
                }
            }
            ImGui::Separator();
            if (ImGui::Selectable(ui_text::T("Saved maps..."))) { mapsDlgOpen = true; }
            if (sel != mapTileKey) {
                mapTileKey = sel;
                config.acquire();
                config.conf[name]["mapTiles"] = mapTileKey;
                config.release(true);
            }
            ImGui::EndPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button(ui_text::L("Fit", "_drv_fit_" + name).c_str())) { driveMap.requestFit(); driveMap.follow = false; }
        ImGui::SameLine();
        tw::Chip(ui_text::L("Follow", "_drv_follow_" + name).c_str(), &driveMap.follow, !driveLoaded || posRunning() || replayOn);
        ImGui::SameLine();
        if (ImGui::Button((std::string(last) + "##_drv_clr_" + name).c_str())) {
            if (driveLoaded) { closeDrive(); }
            else {
                meas.drive().clear();
            }
        }

        prov = currentMapProvider();
        mapTiles.setProvider(prov);
        driveMap.tiles = &mapTiles;
        driveMap.attribution = prov ? prov->attribution : std::string();
        GpsFix g = posFix();
        float course = (g.valid && g.speedKmh >= 3.0) ? (float)g.courseDeg : NAN;
        if (driveLoaded && !drivePts.empty()) { drawReplayBar(); }
        if (replayOn && driveLoaded && !drivePts.empty()) {
            // replay: the drive up to the replay time, the marker at its position
            const DrivePoint& c = replayPts.back();
            float rc = NAN;
            if (replayPts.size() >= 2) {
                const DrivePoint& b = replayPts[replayPts.size() - 2];
                double dy = c.lat - b.lat, dx = (c.lon - b.lon) * std::cos(c.lat * 3.14159265358979 / 180.0);
                if (std::hypot(dx, dy) > 1e-6) { rc = (float)std::fmod(std::atan2(dx, dy) * 180.0 / 3.14159265358979 + 360.0, 360.0); }
            }
            driveMap.draw(CONCAT("##_drv_map_", name), ImGui::GetContentRegionAvail(), replayPts, true, c.lat, c.lon, rc);
        }
        else {
            driveMap.draw(CONCAT("##_drv_map_", name), ImGui::GetContentRegionAvail(), drivePts, g.valid, g.lat, g.lon, course);
        }
        drivePtsShown = (int)drivePts.size();
        mapTexShown = mapTiles.textureCount();
        if (driveMap.siteChanged) {
            driveMap.siteChanged = false;
            setSite(true, driveMap.siteLat, driveMap.siteLon);
        }
    }

    // replay of a loaded drive: play / pause, speed, time slider, the values at the replay time
    void drawReplayBar() {
        tw::Chip(ui_text::L("Replay", "_drv_replay_" + name).c_str(), &replayOn);
        if (!replayOn) {
            replayPlay = false;
            replayPts.clear();
            return;
        }
        // time axis: seconds since the first sample (samples without time: one per second)
        auto tOf = [this](size_t i) { return (drivePts[i].t && drivePts.front().t) ? difftime(drivePts[i].t, drivePts.front().t) : (double)i; };
        double tEnd = tOf(drivePts.size() - 1);
        static const int speeds[3] = { 1, 10, 60 };
        auto now = std::chrono::steady_clock::now();
        if (replayPlay) {
            double dt = std::chrono::duration<double>(now - replayLast).count();
            replayT += (std::min)(dt, 0.5) * speeds[std::clamp(replaySpeed, 0, 2)];
            if (replayT >= tEnd) { replayT = tEnd; replayPlay = false; }
        }
        replayLast = now;
        ImGui::SameLine();
        const char* pl = replayPlay ? ui_text::T("Pause") : ui_text::T("Play");
        if (ImGui::Button((std::string(pl) + "##_drv_play_" + name).c_str())) {
            if (!replayPlay && replayT >= tEnd) { replayT = 0; }
            replayPlay = !replayPlay;
        }
        ImGui::SameLine();
        tw::Segmented(CONCAT("_drv_rspeed_", name), &replaySpeed, "1x\0" "10x\0" "60x\0\0");
        ImGui::SameLine();
        // index of the last sample at or before the replay time
        replayT = std::clamp(replayT, 0.0, tEnd);
        size_t lo = 0, hi = drivePts.size();
        while (hi - lo > 1) {
            size_t mid = (lo + hi) / 2;
            if (tOf(mid) <= replayT) { lo = mid; } else { hi = mid; }
        }
        const DrivePoint& c = drivePts[lo];
        std::string when = c.t ? isoLocalTime(c.t).substr(11, 8) : std::to_string(lo + 1);
        std::string vals = when;
        char b[96];
        if (!std::isnan(c.radioRssi)) { snprintf(b, sizeof(b), "  %s %.0f dBm, C1 %.0f dB", ui_text::T("Radio"), c.radioRssi, c.radioC1); vals += b; }
        else if (c.radioNoService) { vals += std::string("  ") + ui_text::T("Radio") + ": " + ui_text::T("no service"); }
        if (c.radioCarrier >= 0) { snprintf(b, sizeof(b), ", %s %d", ui_text::T("Carrier"), c.radioCarrier); vals += b; }
        if (c.sdr) {
            if (c.service && !std::isnan(c.level)) { snprintf(b, sizeof(b), "  %s %.1f %s", ui_text::T("Level"), c.level, c.dbm ? "dBm" : "dBFS"); vals += b; }
            else if (!c.service) { vals += std::string("  SDR: ") + ui_text::T("no service"); }
        }
        float tw0 = ImGui::CalcTextSize(vals.c_str()).x + ImGui::GetStyle().ItemSpacing.x;
        float sw = ImGui::GetContentRegionAvail().x - tw0;
        bool narrow = sw < 160.0f * style::uiScale;   // narrow: the slider to the end of the line, the values below it
        ImGui::SetNextItemWidth(narrow ? -1.0f : sw);
        float tf = (float)replayT;
        if (ImGui::SliderFloat(CONCAT("##_drv_rtime_", name), &tf, 0.0f, (float)tEnd, "")) { replayT = tf; }
        if (!narrow) { ImGui::SameLine(); }
        ImGui::TextUnformatted(vals.c_str());
        // the drive up to there (kept and extended, not copied every frame)
        size_t n = lo + 1;
        if (replayPts.size() > n) { replayPts.resize(n); }
        else if (replayPts.size() < n) { replayPts.insert(replayPts.end(), drivePts.begin() + replayPts.size(), drivePts.begin() + n); }
    }

    // the drive map as PNG (twice the screen resolution) next to the CSV logs
    // leaves a loaded drive: back to the live map
    void closeDrive() {
        driveLoaded = false;
        replayOn = replayPlay = false;
        driveLoadedPath.clear();
        driveSeq = (uint64_t)-1;
        driveMap.requestFit();
    }
    void saveMapImage() {
        CoverageMapExporter::MapImageSpec sp;
        double k = 2.0;
        sp.w = (int)std::clamp(driveMap.viewWidth() * k, 400.0, 4000.0);
        sp.h = (int)std::clamp(driveMap.viewHeight() * k, 300.0, 4000.0);
        sp.scale = (float)(k * style::uiScale);
        sp.cLat = driveMap.centerLat();
        sp.cLon = driveMap.centerLon();
        sp.mpp = driveMap.metersPerPixel() / k;
        sp.pts = drivePts;
        sp.metric = std::clamp(driveMap.metric, 0, 5);   // as shown (also the forced radio value)
        sp.siteValid = propView.bsValid;
        sp.siteLat = propView.bsLat;
        sp.siteLon = propView.bsLon;
        const tiles::Provider* prov = currentMapProvider();
        if (prov && mapTiles.isActive() && mapTiles.lastZoom >= 0) {
            sp.tileZ = mapTiles.lastZoom;
            TileLayer* tl = &mapTiles;
            sp.tileFile = [tl](int z, int x, int y) { return tl->tileFile(z, x, y); };
            sp.attribution = prov->attribution;
        }
        std::string now = isoLocalTime(time(nullptr));
        static const char* mt[6] = { "Level", "MER", "BER", "Quality", "Radio level", "Serving cell" };
        sp.siteLabel = ui_text::T("Cell site");
        sp.noServiceLabel = ui_text::T("no service");
        sp.legendTitle = ui_text::T(cov::scaleFor(sp.metric, !sp.pts.empty() && sp.pts.back().dbm, evalView.crcLimit).title.c_str());
        sp.title = std::string(ui_text::T("TETRA drive test")) + " - " + ui_text::T(mt[sp.metric]) + " - " + now.substr(0, 16).replace(10, 1, " ") +
                   (driveLoaded ? " - " + driveLoadedPath.substr(driveLoadedPath.find_last_of("/\\") == std::string::npos ? 0 : driveLoadedPath.find_last_of("/\\") + 1) : std::string());
        std::string dir = logFolder.expandString(logFolder.path);
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        char fn[64];
        snprintf(fn, sizeof(fn), "/drive_map_%s.png", now.substr(0, 19).c_str());
        std::string f = fn;
        for (auto& c : f) { if (c == ':') { c = '-'; } }
        sp.path = dir + f;
        core::configManager.acquire();
        std::string res = core::configManager.conf.contains("resourcesDirectory") ? core::configManager.conf["resourcesDirectory"].get<std::string>() : std::string();
        core::configManager.release();
        mapExport.fontPath = res.empty() ? std::string() : res + "/fonts/Roboto-Medium.ttf";
        mapExport.crcLimit = evalView.crcLimit;
        mapExport.exportImageAsync(sp);
    }

    // a drive from a CSV log (samples with GPS fix, same reading as the map export)
    void loadDrive(const std::string& path) {
        std::vector<CoverageMapExporter::Row> rows;
        bool dbm = false;
        driveLoadErr = CoverageMapExporter::readCsv(path, meas.getCellLock().active, rows, dbm);
        if (!driveLoadErr.empty()) { return; }
        drivePts.clear();
        drivePts.reserve(rows.size());
        for (auto& r : rows) {
            DrivePoint p;
            p.t = r.t;
            p.lat = r.lat;
            p.lon = r.lon;
            p.level = (float)r.level;
            p.mer = (float)r.mer;
            p.ber = (r.berS.empty() || r.ber < 0) ? NAN : (float)r.ber;
            p.crcPct = (float)r.crcPct;
            p.service = r.service;
            p.dbm = dbm;
            p.mcc = atoi(r.mcc.c_str());
            p.mnc = atoi(r.mnc.c_str());
            p.cc = atoi(r.cc.c_str());
            p.dlHz = r.dlHz;
            p.la = r.la;
            p.radioReg = r.radioReg;
            p.radioLa = r.radioLa;
            p.radioRssi = (float)r.radioRssi;
            p.radioC1 = (float)r.radioC1;
            p.radioCarrier = r.radioCarrier;
            p.radioNoService = r.radioNoService;
            p.ping = r.ping;
            p.pingMs = (float)r.pingMs;
            p.sdr = r.sdr;
            drivePts.push_back(p);
        }
        driveLoaded = true;
        driveLoadedPath = path;
        replayOn = replayPlay = false;
        driveMap.follow = false;
        driveMap.requestFit();
    }

    // cell site: shared with the propagation diagram of the classic layout
    void setSite(bool valid, double lat, double lon) {
        propView.bsValid = valid;
        propView.bsLat = lat;
        propView.bsLon = lon;
        config.acquire();
        json& pp = config.conf[name]["prop"];
        pp["bsValid"] = propView.bsValid;
        pp["bsLat"] = propView.bsLat;
        pp["bsLon"] = propView.bsLon;
        pp["metric"] = propView.metric;
        config.release(true);
    }

    // ---- map providers and saved maps ----
    const tiles::Provider* currentMapProvider() {
        if (mapTileKey.empty()) { return nullptr; }
        if (mapTileKey == "test") { return &testProvider; }
        for (auto& p : mapProviders) { if (p.key == mapTileKey) { return &p; } }
        for (auto& p : savedProviders) { if (p.key == mapTileKey) { return &p; } }
        return nullptr;
    }

    std::string mapsRoot() { return logFolder.expandString("%ROOT%") + "/maps"; }

    void refreshSavedMaps() {
        savedMaps = mapstore::list(mapsRoot());
        savedProviders.clear();
        for (auto& m : savedMaps) { savedProviders.push_back(mapstore::asProvider(m)); }
    }

    // Saved maps: create one for an area (providers whose terms allow it), list, show, delete
    void drawMapsDialog() {
        if (mapsDlgOpen) {
            ImGui::OpenPopup(CONCAT("Saved maps###_inst_maps_dlg_", name));
            mapsDlgOpen = false;
            refreshSavedMaps();
            mkDelete = -1;
            if (!mkName[0]) {
                std::string d = isoLocalTime(time(nullptr)).substr(0, 10);
                snprintf(mkName, sizeof(mkName), "%s %s", ui_text::T("Map"), d.c_str());
            }
            mkLat = driveMap.centerLat();
            mkLon = driveMap.centerLon();
        }
        if (mapBuilderWasBusy && !mapBuilder.busy()) { refreshSavedMaps(); }
        mapBuilderWasBusy = mapBuilder.busy();
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        if (!dlgBeginH(ui_text::T("Saved maps"), std::string("###_inst_maps_dlg_") + name, ImVec2((std::min)(vs.x * 0.92f, 720.0f * style::uiScale), 0))) { return; }
        float lw = 150.0f * style::uiScale, fw = 150.0f * style::uiScale;
        bool busy = mapBuilder.busy();
        instHeader(ui_text::T("Create a map"), ImGui::GetContentRegionAvail().x);
        if (busy) { style::beginDisabled(); }
        // storable providers only (OpenStreetMap does not allow saving)
        std::vector<const tiles::Provider*> src;
        std::string srcItems;
        for (auto& p : mapProviders) {
            if (!p.storable) { continue; }
            src.push_back(&p);
            srcItems += std::string(ui_text::T(p.name.c_str())) + '\0';
        }
        srcItems += '\0';
        mkSrc = std::clamp(mkSrc, 0, (int)src.size() - 1);
        tw::Text("%s", ui_text::T("Name")); ImGui::SameLine(lw);
        ImGui::SetNextItemWidth(fw * 2);
        ImGui::InputText(("##_mk_name_" + name).c_str(), mkName, sizeof(mkName));
        tw::Text("%s", ui_text::T("Map")); ImGui::SameLine(lw);
        tw::Segmented(CONCAT("_mk_src_", name), &mkSrc, srcItems.c_str());
        GpsFix g = posFix();
        tw::Text("%s", ui_text::T("Centre")); ImGui::SameLine(lw);
        std::string ci = std::string(ui_text::T("GPS position")) + '\0' + ui_text::T("Map centre") + '\0' + ui_text::T("Coordinates") + '\0' + '\0';
        int prevCentre = mkCentre;
        tw::Segmented(CONCAT("_mk_centre_", name), &mkCentre, ci.c_str());
        if (mkCentre == 0) {
            if (g.valid) { mkLat = g.lat; mkLon = g.lon; }
            else { ImGui::SameLine(); tw::TextColored(tc::warn(), "%s", ui_text::T("no GPS fix")); }
        }
        else if (mkCentre == 1) { mkLat = driveMap.centerLat(); mkLon = driveMap.centerLon(); }
        (void)prevCentre;
        if (mkCentre == 2) {
            ImGui::Dummy(ImVec2(lw - ImGui::GetStyle().ItemSpacing.x, 0)); ImGui::SameLine();
            ImGui::SetNextItemWidth(fw);
            ImGui::InputDouble(("##_mk_lat_" + name).c_str(), &mkLat, 0.0, 0.0, "%.6f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(fw);
            ImGui::InputDouble(("##_mk_lon_" + name).c_str(), &mkLon, 0.0, 0.0, "%.6f");
            mkLat = std::clamp(mkLat, -85.0, 85.0);
            mkLon = std::clamp(mkLon, -180.0, 180.0);
        }
        else {
            ImGui::Dummy(ImVec2(lw - ImGui::GetStyle().ItemSpacing.x, 0)); ImGui::SameLine();
            tw::TextDisabled("%.6f, %.6f", mkLat, mkLon);
        }
        tw::Text("%s", ui_text::T("Area")); ImGui::SameLine(lw);
        std::string ai = std::string(ui_text::T("Radius")) + '\0' + ui_text::T("Width x height") + '\0' + '\0';
        tw::Segmented(CONCAT("_mk_area_", name), &mkAreaMode, ai.c_str());
        ImGui::SameLine();
        ImGui::SetNextItemWidth(fw * 0.7f);
        if (mkAreaMode == 0) { ImGui::InputDouble(("km##_mk_r_" + name).c_str(), &mkR, 0.0, 0.0, "%.1f"); }
        else {
            ImGui::InputDouble(("x##_mk_w_" + name).c_str(), &mkW, 0.0, 0.0, "%.1f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(fw * 0.7f);
            ImGui::InputDouble(("km##_mk_h_" + name).c_str(), &mkH, 0.0, 0.0, "%.1f");
        }
        mkR = std::clamp(mkR, 0.1, 500.0);
        mkW = std::clamp(mkW, 0.2, 1000.0);
        mkH = std::clamp(mkH, 0.2, 1000.0);
        const tiles::Provider* sp = src.empty() ? nullptr : src[mkSrc];
        int zHi = sp ? sp->maxZoom : 16;
        mkZ = std::clamp(mkZ, 8, zHi);
        tw::Text("%s", ui_text::T("Detail")); ImGui::SameLine(lw);
        ImGui::SetNextItemWidth(fw * 2);
        char zl[64];
        snprintf(zl, sizeof(zl), "%d (%.1f m/pixel)", mkZ, mapstore::metersPerPixel(mkLat, mkZ));
        ImGui::SliderInt(("##_mk_z_" + name).c_str(), &mkZ, 8, zHi, zl);
        mapstore::Area area;
        area.lat = mkLat;
        area.lon = mkLon;
        area.radius = mkAreaMode == 0;
        area.rKm = mkR;
        area.wKm = mkW;
        area.hKm = mkH;
        size_t nt = mapstore::countTiles(area, mkZ);
        bool tooMany = nt > mapstore::MAX_TILES;
        ImGui::Dummy(ImVec2(lw - ImGui::GetStyle().ItemSpacing.x, 0)); ImGui::SameLine();
        if (tooMany) { tw::TextColored(tc::bad(), "%zu %s - %s", nt, ui_text::T("tiles"), ui_text::T("too many: smaller area or less detail")); }
        else { tw::TextDisabled("%zu %s, %s %.0f MB, %s %d-%d", nt, ui_text::T("tiles"), ui_text::T("about"), nt * mapstore::AVG_TILE_BYTES / 1e6, ui_text::T("zoom"), mapstore::minZoomFor(mkZ), mkZ); }
        if (busy) { style::endDisabled(); }
        tw::TextDisabled("%s", ui_text::T("OpenStreetMap may not be saved (tile usage policy)."));
        if (sp && sp->key.rfind("s2cloudless", 0) == 0) { tw::TextColored(tc::warn(), "%s", ui_text::T("Sentinel-2 cloudless: non-commercial use only (CC BY-NC-SA 4.0).")); }
        bool canCreate = !busy && sp && !tooMany && mkName[0] && !(mkCentre == 0 && !g.valid);
        if (!canCreate) { style::beginDisabled(); }
        if (ImGui::Button(ui_text::L("Create", "_mk_go_" + name).c_str())) {
            mapBuilder.start(mapsRoot(), mkName, *sp, area, mkZ, aiaUserAgent());
        }
        if (!canCreate) { style::endDisabled(); }
        if (busy) {
            ImGui::SameLine();
            if (ImGui::Button(ui_text::L("Cancel", "_mk_cancel_" + name).c_str())) { mapBuilder.cancel(); }
            ImGui::SameLine();
            ImGui::ProgressBar(mapBuilder.progress(), ImVec2(-FLT_MIN, 0));
        }
        std::string bs = mapBuilder.status();
        if (bs == "saved") {
            if (mapBuilder.failedTiles) { tw::TextColored(tc::warn(), ui_text::T("Saved: %zu tiles, %zu could not be loaded."), mapBuilder.savedTiles, mapBuilder.failedTiles); }
            else { tw::TextColored(tc::good(), ui_text::T("Saved: %zu tiles."), mapBuilder.savedTiles); }
        }
        else if (!bs.empty()) { tw::TextDisabled("%s", ui_text::T(bs.c_str())); }

        ImGui::Spacing();
        instHeader(ui_text::T("Saved maps"), ImGui::GetContentRegionAvail().x);
        if (savedMaps.empty()) { tw::TextDisabled("%s", ui_text::T("No saved maps yet.")); }
        else if (ImGui::BeginTable(CONCAT("##_mk_list_", name), 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
            for (size_t i = 0; i < savedMaps.size(); i++) {
                auto& m = savedMaps[i];
                ImGui::PushID((int)i);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(m.name.c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::TextDisabled("%s", ui_text::T(m.provider.c_str()));
                ImGui::TableSetColumnIndex(2);
                if (m.failed) { ImGui::TextDisabled("%zu %s, %.1f MB, %zu %s", m.tiles, ui_text::T("tiles"), m.bytes / 1e6, m.failed, ui_text::T("missing")); }
                else { ImGui::TextDisabled("%zu %s, %.1f MB", m.tiles, ui_text::T("tiles"), m.bytes / 1e6); }
                ImGui::TableSetColumnIndex(3);
                ImGui::TextDisabled("%s", m.created.substr(0, 10).c_str());
                ImGui::TableSetColumnIndex(4);
                if (ImGui::SmallButton(ui_text::L("Show", "_mk_show").c_str())) {
                    mapTileKey = savedProviders[i].key;
                    config.acquire();
                    config.conf[name]["mapTiles"] = mapTileKey;
                    config.release(true);
                    driveMap.showArea(m.la0, m.lo0, m.la1, m.lo1);
                    ImGui::CloseCurrentPopup();
                }
                ImGui::SameLine();
                if (mkDelete == (int)i) {
                    if (ImGui::SmallButton(ui_text::L("Really delete?", "_mk_del2").c_str())) {
                        if (mapTileKey == savedProviders[i].key) { mapTileKey.clear(); }
                        mapstore::removeMap(m);
                        mkDelete = -1;
                        ImGui::PopID();
                        refreshSavedMaps();
                        break;
                    }
                }
                else if (ImGui::SmallButton(ui_text::L("Delete", "_mk_del").c_str())) { mkDelete = (int)i; }
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        dlgEnd();
    }

    // ---- dialogs ----
    void drawGpsDialog() {
        if (gpsDlgOpen) { ImGui::OpenPopup(CONCAT("GPS receiver###_inst_gps_dlg_", name)); gpsDlgOpen = false; }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        if (dlgBeginH(ui_text::T("GPS receiver"), std::string("###_inst_gps_dlg_") + name, ImVec2((std::min)(vs.x * 0.9f, 560.0f * style::uiScale), 0))) {
            drawPositionSource(ImGui::GetContentRegionAvail().x);
            ImGui::Separator();
            drawGpsConnect(ImGui::GetContentRegionAvail().x);
            ImGui::Spacing();
            if (ImGui::Button(ui_text::L("TETRA radio...", "_gps_dlg_radio_" + name).c_str())) {
                settingsPage = 13;
                settingsOpen = true;
                ImGui::CloseCurrentPopup();
            }
            dlgEnd();
        }
    }

    void drawSiteDialog() {
        if (siteDlgOpen) {
            ImGui::OpenPopup(CONCAT("Cell site###_inst_site_dlg_", name));
            siteDlgOpen = false;
            siteEdLat = propView.bsLat;
            siteEdLon = propView.bsLon;
        }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        if (dlgBeginH(ui_text::T("Cell site"), std::string("###_inst_site_dlg_") + name, ImVec2((std::min)(vs.x * 0.9f, 520.0f * style::uiScale), 0))) {
            tw::TextDisabled("%s", ui_text::T("Position of the base station antenna, decimal degrees (north and east positive)."));
            float fw = 160.0f * style::uiScale;
            tw::Text("%s", ui_text::T("Latitude"));
            ImGui::SameLine(110.0f * style::uiScale);
            ImGui::SetNextItemWidth(fw);
            ImGui::InputDouble(("##_site_lat_" + name).c_str(), &siteEdLat, 0.0, 0.0, "%.6f");
            tw::Text("%s", ui_text::T("Longitude"));
            ImGui::SameLine(110.0f * style::uiScale);
            ImGui::SetNextItemWidth(fw);
            ImGui::InputDouble(("##_site_lon_" + name).c_str(), &siteEdLon, 0.0, 0.0, "%.6f");
            siteEdLat = std::clamp(siteEdLat, -90.0, 90.0);
            siteEdLon = std::clamp(siteEdLon, -180.0, 180.0);
            ImGui::Spacing();
            if (ImGui::Button(ui_text::L("Set", "_site_set_" + name).c_str())) {
                setSite(true, siteEdLat, siteEdLon);
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button(ui_text::L("Pick on map", "_site_pick_" + name).c_str())) {
                driveMap.picking = true;
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (!propView.bsValid) { style::beginDisabled(); }
            if (ImGui::Button(ui_text::L("Remove", "_site_rm_" + name).c_str())) {
                setSite(false, propView.bsLat, propView.bsLon);
                ImGui::CloseCurrentPopup();
            }
            if (!propView.bsValid) { style::endDisabled(); }
            dlgEnd();
        }
    }

    // stations list, name lists and the stations CSV: only for own or amateur
    // radio networks (subscriber identities)
    void drawStationsSwitch() {
        if (toggle(ui_text::L("Stations list and name lookup", "_tetra_stations_" + name).c_str(), &stationsOn)) {
            config.acquire(); config.conf[name]["stationsOn"] = stationsOn; config.release(true);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Stations and talk groups, names from the name lists, stations CSV log.\n"
                                               "Only in your own or amateur radio networks."));
        }
    }

    // a section of the former SDR menu (core or another module), drawn with its
    // original controls; entry == nullptr: heading only
    void coreSection(const char* entry, const char* title, bool heading) {
        if (heading) {
            ImGui::Spacing();
            instHeader(ui_text::T(title), ImGui::GetContentRegionAvail().x);
        }
        if (entry && !gui::menu.drawEntry(entry)) { tw::TextDisabled("not available"); }
    }

    // modules: the module manager and every other section of the former SDR menu
    void drawModulesPage() {
        coreSection("Module Manager", "Module manager", true);
        static const char* shownElsewhere[] = { "Source", "Sinks", "Display", "Theme", "Module Manager", "Recorder", "Debug" };
        ImGui::Spacing();
        instHeader(ui_text::T("Other modules"), ImGui::GetContentRegionAvail().x);
        for (const auto& opt : gui::menu.order) {
            bool skip = (opt.name == name);
            for (const char* n : shownElsewhere) { if (opt.name == n) { skip = true; } }
            if (skip) { continue; }
            ModuleManager::Instance* inst = gui::menu.entryInstance(opt.name);
            // the analogue receiver (NFM, AM, SSB ...) has no use in the analyzer: not offered here
            // (it stays in the module table above; the DMR decoder needs it later)
            auto mi = core::moduleManager.instances.find(opt.name);
            if (opt.name == "Radio" || (mi != core::moduleManager.instances.end() && std::string(mi->second.module.info->name) == "radio")) { continue; }
            if (!ImGui::CollapsingHeader((opt.name + "##_inst_mod_" + name).c_str())) { continue; }
            ImGui::PushID(opt.name.c_str());
            if (inst) {
                bool en = inst->isEnabled();
                if (toggle(ui_text::L("Enabled", "_inst_mod_en_" + opt.name).c_str(), &en)) {
                    // same as the checkbox in the menu header
                    if (!en && core::configManager.conf["moduleInstances"].contains(opt.name)) {
                        core::configManager.acquire();
                        core::configManager.conf["moduleInstances"][opt.name]["enabled"] = false;
                        core::configManager.release(true);
                        core::configManager.save(true);
                    }
                    en ? inst->enable() : inst->disable();
                }
            }
            gui::menu.drawEntry(opt.name);
            ImGui::PopID();
            ImGui::Spacing();
        }
    }

    // ---- audio recording with the drive (CSV log), see voice_recorder.h ----
    // "26267, 26200" -> GSSIs; anything that is not a number separates
    static std::vector<uint32_t> parseGroups(const std::string& txt) {
        std::vector<uint32_t> r;
        uint64_t v = 0;
        bool in = false;
        for (size_t i = 0; i <= txt.size(); i++) {
            char c = i < txt.size() ? txt[i] : ' ';
            if (c >= '0' && c <= '9') { v = v * 10 + (uint64_t)(c - '0'); in = true; if (v > 0xffffff) { v = 0xffffff + 1; } }
            else if (in) {
                // SSI: 24 bit
                if (v >= 1 && v <= 0xffffff && std::find(r.begin(), r.end(), (uint32_t)v) == r.end()) { r.push_back((uint32_t)v); }
                v = 0;
                in = false;
            }
        }
        return r;
    }
    void saveVoiceRec() {
        config.acquire();
        json& vr = config.conf[name]["voiceRec"];
        vr = json::object();
        vr["on"] = voiceRecOn;
        vr["groups"] = voiceRecGroups;
        config.release(true);
    }
    void setVoiceRecGroups(const std::string& txt) {
        voiceRecGroups = txt;
        voiceRecFilter = parseGroups(txt);
        voiceRec.setFilter(voiceRecFilter);
    }
    // every frame: runs while the switch is on and a CSV log is written; a new log starts new files
    void voiceRecLoop() {
        int lr = logReq.exchange(0);
        if (lr == 1 && !meas.isLogging()) { instStartLog(); }
        else if (lr == 2 && meas.isLogging()) { instStopLog(); }
        int req = voiceRecReq.exchange(0);
        if (req) { voiceRecOn = (req == 1); saveVoiceRec(); }
        {
            std::lock_guard<std::mutex> lk(voiceReqMtx);
            if (voiceGroupsReqSet) { setVoiceRecGroups(voiceGroupsReq); saveVoiceRec(); voiceGroupsReqSet = false; }
        }
        std::string lp = meas.isLogging() ? meas.getLogPath() : "";
        bool want = enabled && voiceRecOn && lp.size() > 4;
        if (voiceRec.active() && (!want || lp != voiceRecLog)) { voiceRecStop(); }
        if (want && !voiceRec.active() && lp != voiceRecFailedLog) {
            std::string err;
            if (voiceRec.start(lp.substr(0, lp.size() - 4), err)) {
                voiceRecLog = lp;
                voiceRecFailedLog.clear();
                std::string g;
                for (uint32_t v : voiceRecFilter) { g += (g.empty() ? " (groups " : ", ") + std::to_string(v); }
                meas.addEvent("Audio recording started" + (g.empty() ? std::string(" (all calls)") : g + ")"));
            }
            else {
                voiceRecFailedLog = lp;   // no retry every frame for the same log
                meas.addEvent("Audio recording: " + err);
            }
        }
        if (!lp.size()) { voiceRecFailedLog.clear(); }
    }
    // stops the recording (before the CSV log closes, so that the event is still in its file)
    void voiceRecStop() {
        if (!voiceRec.active()) { return; }
        voiceRec.stop();
        VoiceRecorder::Status st = voiceRec.status();
        char b[160];
        snprintf(b, sizeof(b), "Audio recording stopped: %u calls, %u transmissions, %.0f s", st.calls, st.ptts, st.seconds);
        meas.addEvent(b);
        if (st.calls) { setFileNotice("Audio recording saved:", st.file); }
        voiceRecLog.clear();
    }
    // short state for the softkey: "3 calls", "REC", ""
    std::string voiceRecText() {
        if (!voiceRec.active()) { return voiceRecOn ? std::string(ui_text::T("with log")) : std::string(); }
        VoiceRecorder::Status st = voiceRec.status();
        if (st.inCall) { return ui_text::T("REC"); }
        char b[32];
        snprintf(b, sizeof(b), ui_text::T("%u calls"), st.calls);
        return b;
    }
    void drawVoiceRecSettings() {
        coreSection(nullptr, "Audio recording with the drive", true);
        if (toggle(ui_text::L("Record audio with the CSV log", "_inst_voicerec_" + name).c_str(), &voiceRecOn)) { saveVoiceRec(); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Off by default. Starts and stops with the CSV log (drive). The decoded speech is\n"
                                               "saved exactly as the ETSI codec outputs it (WAV, 8 kHz, 16 bit, mono), one file per\n"
                                               "drive (<log>_audio.wav), pauses shortened to 0.5 s. <log>_audio.csv lists every\n"
                                               "transmission with its time in the file, talker, position and the share of speech\n"
                                               "slots with CRC error.\n"
                                               "The codec decodes one call at a time: only that call can be recorded."));
        }
        char buf[128];
        snprintf(buf, sizeof(buf), "%s", voiceRecGroups.c_str());
        ImGui::LeftLabel(ui_text::T("Only these groups (GSSI)"));
        ImGui::SetNextItemWidth(220.0f * style::uiScale);
        if (ImGui::InputTextWithHint(("##_inst_voicegroups_" + name).c_str(), ui_text::T("all calls"), buf, sizeof(buf))) {
            setVoiceRecGroups(buf);
        }
        if (ImGui::IsItemDeactivatedAfterEdit()) { saveVoiceRec(); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("One or more GSSIs, e.g. 26267, 26200. Empty: every call that is decoded.\n"
                                               "With groups, individual calls are not recorded, and while recording these groups\n"
                                               "go through the codec first (also to the loudspeaker), before \"Listen to\"."));
        }
        if (!voiceRecGroups.empty() && voiceRecFilter.empty()) { tw::TextColored(tc::warn(), "%s", ui_text::T("No valid GSSI - every call is recorded.")); }
        VoiceRecorder::Status st = voiceRec.status();
        if (st.active) {
            tw::Text(ui_text::T("Recording: %u calls, %u transmissions, %.0f s"), st.calls, st.ptts, st.seconds);
            tw::TextDisabled("%s", std::filesystem::path(st.file).filename().string().c_str());
            if (st.droppedSlots) { tw::TextColored(tc::warn(), ui_text::T("%llu speech slots lost (disk too slow)"), (unsigned long long)st.droppedSlots); }
            folderButtons(std::filesystem::path(st.file).parent_path().string(), "voicerec");
        }
        else if (voiceRecOn) { tw::TextDisabled("%s", ui_text::T("Waits for the CSV log.")); }
        if (!st.error.empty()) { tw::TextColored(tc::warn(), "%s", st.error.c_str()); }
        tw::TextDisabled("%s", ui_text::T("Recordings of other people's calls are for your own evaluation only."));
    }

    // ---- I/Q recording with the recorder module ----
    // instance of the recorder module ("" if there is none)
    static std::string recorderInstance() {
        for (auto& [n, inst] : core::moduleManager.instances) {
            if (inst.module.info && std::string(inst.module.info->name) == "recorder") { return n; }
        }
        return "";
    }
    static bool recorderOn(const std::string& n) {
        return !n.empty() && core::moduleManager.instanceEnabled(n) && core::modComManager.interfaceExists(n);
    }
    // a configuration from an older version can lack the recorder: create it ("Recorder")
    // or switch it on, and keep the instances in the configuration like the Module Manager
    bool ensureRecorder() {
        std::string n = recorderInstance();
        if (n.empty()) {
            n = "Recorder";
            if (core::moduleManager.instances.count(n) || core::moduleManager.createInstance(n, "recorder")) {
                recorderErr = "The recorder module is not installed.";
                return false;
            }
            core::moduleManager.postInit(n);
        }
        else if (!core::moduleManager.instanceEnabled(n)) { core::moduleManager.enableInstance(n); }
        core::configManager.acquire();
        json instances;
        for (auto& [nm, inst] : core::moduleManager.instances) {
            instances[nm]["module"] = inst.module.info->name;
            instances[nm]["enabled"] = inst.instance->isEnabled();
        }
        core::configManager.conf["moduleInstances"] = instances;
        core::configManager.release(true);
        recorderErr.clear();
        return true;
    }
    // softkey: start (baseband, settings of the recorder) or stop
    void iqRecToggle() {
        std::string n = recorderInstance();
        if (iqRec.recording && recorderOn(n)) {
            core::modComManager.callInterface(n, RECORDER_IFACE_CMD_STOP, nullptr, nullptr);
            meas.addEvent("I/Q recording stopped");
            return;
        }
        if (!ensureRecorder()) { meas.addEvent("I/Q recording: " + recorderErr); return; }
        n = recorderInstance();
        RecorderStatus st;
        if (!recorderOn(n)) { meas.addEvent("I/Q recording: recorder not available"); return; }
        core::modComManager.callInterface(n, RECORDER_IFACE_CMD_GET_STATUS, nullptr, &st);
        if (!st.folderValid) {
            meas.addEvent("I/Q recording: choose an existing folder (Settings > Audio & recording)");
            settingsPage = 3;
            settingsOpen = true;
            return;
        }
        int mode = RECORDER_MODE_BASEBAND;
        core::modComManager.callInterface(n, RECORDER_IFACE_CMD_SET_MODE, &mode, nullptr);
        core::modComManager.callInterface(n, RECORDER_IFACE_CMD_START, nullptr, nullptr);
        core::modComManager.callInterface(n, RECORDER_IFACE_CMD_GET_STATUS, nullptr, &st);
        if (st.recording) {
            char b[96];
            snprintf(b, sizeof(b), "I/Q recording started (%.3f MS/s)", st.samplerate / 1e6);
            meas.addEvent(b);
        }
        else { meas.addEvent("I/Q recording: could not start (folder writable? SDR running?)"); }
    }
    // every frame: state for the softkey; stops before the 4 GB limit of a WAV file
    void iqRecLoop() {
        int req = iqRecReq.exchange(0);
        auto poll = [&]() {
            iqRec = RecorderStatus();
            std::string n = recorderInstance();
            if (recorderOn(n)) { core::modComManager.callInterface(n, RECORDER_IFACE_CMD_GET_STATUS, nullptr, &iqRec); }
        };
        poll();
        if ((req == 1 && !iqRec.recording) || (req == 2 && iqRec.recording)) { iqRecToggle(); poll(); }
        // WAV: 32-bit sizes in the header (4 GiB); stop with some margin
        if (iqRec.recording && iqRec.bytes >= 4000000000ull) {
            core::modComManager.callInterface(recorderInstance(), RECORDER_IFACE_CMD_STOP, nullptr, nullptr);
            meas.addEvent("I/Q recording stopped at the 4 GB limit of a WAV file");
            iqRec.recording = false;
        }
        iqRecOn = iqRec.recording;
        iqRecAvail = recorderOn(recorderInstance());
    }
    // softkey text right of the label: running time and size
    std::string iqRecText() {
        if (!iqRec.recording && iqRec.packing) {
            char b[48];
            snprintf(b, sizeof(b), ui_text::T("packing %.0f %%"), 100.0f * iqRec.packProgress);
            return b;
        }
        if (!iqRec.recording || iqRec.samplerate <= 0.0) { return ""; }
        int sec = (int)(iqRec.samples / iqRec.samplerate);
        char b[48];
        snprintf(b, sizeof(b), "%02d:%02d  %.2f GB", sec / 60, sec % 60, iqRec.bytes / 1e9);
        return b;
    }

    // ---- storage folders: open them in the file manager ----
    // a folder that does not exist yet is created first (the file manager would fail)
    void openFolder(const std::string& dir) {
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        opener.open(dir);
    }
    // "Open folder" and "Copy path" under a folder selection (Settings)
    void folderButtons(const std::string& dir, const char* id) {
        if (ImGui::SmallButton(ui_text::L("Open folder", std::string("_fld_open_") + id + name).c_str())) { openFolder(dir); }
        if (tw::SameSmallButton(ui_text::L("Copy path", std::string("_fld_copy_") + id + name).c_str())) { ImGui::SetClipboardText(dir.c_str()); }
        if (opener.getState() == ExternalOpener::FAILED && opener.lastTarget() == dir) {
            tw::TextColored(tc::bad(), "%s %s", ui_text::T("Could not open the folder:"), opener.message().c_str());
        }
    }
    // manual (PDF, German / English) in the resources folder: res/manual on Windows,
    // usr/share/sdrpp/manual in the AppImage; opened in the language of the interface,
    // otherwise the other language; without the PDF the release page of this version
    void openManual() {
        core::configManager.acquire();
        std::string res = core::configManager.conf.contains("resourcesDirectory") ? core::configManager.conf["resourcesDirectory"].get<std::string>() : std::string();
        core::configManager.release();
        bool de = ui_text::lang() == ui_text::DE;
        std::error_code ec;
        for (const char* f : { de ? "manual_de.pdf" : "manual_en.pdf", de ? "manual_en.pdf" : "manual_de.pdf" }) {
            if (res.empty()) { break; }
            std::filesystem::path p = std::filesystem::absolute(std::filesystem::path(res) / "manual" / f, ec);
            if (!ec && std::filesystem::is_regular_file(p, ec)) { opener.open(p.string()); return; }
        }
        std::string v = TETRA_PLUGIN_VERSION;
        std::string tag = "v" + v + (v.find("-test") != std::string::npos ? "" : "-beta");
        opener.open("https://github.com/UnImAtrIXzEr0/sdrpp-air-interface-analyzer/releases/tag/" + tag);
    }

    // message line: what was just saved, with "Open folder" (30 s); after a CSV log
    // or an I/Q recording ends (however it was stopped) and after a report
    void setFileNotice(const char* what, const std::string& path) {
        std::filesystem::path p(path);
        fileNoticeText = std::string(ui_text::T(what)) + " " + p.filename().string();
        fileNoticeFolder = p.parent_path().string();
        fileNoticeT = std::chrono::steady_clock::now();
        fileNoticeOn = true;
    }
    void fileNoticeLoop() {
        bool logging = meas.isLogging();
        if (logging) { fileNoticeLog = meas.getLogPath(); }
        else if (fileNoticeLogging && !fileNoticeLog.empty()) { setFileNotice("CSV log saved:", fileNoticeLog); }
        fileNoticeLogging = logging;
        if (fileNoticeRec && !iqRec.recording && !iqRec.file.empty()) { setFileNotice("I/Q recording saved:", iqRec.file); }
        fileNoticeRec = iqRec.recording;
        // lossless packing after the stop (recorder): progress while it runs, then the result
        if (iqRec.packDone > fileNoticePackDone && !iqRec.packFile.empty()) {
            std::string fn = std::filesystem::path(iqRec.packFile).filename().string();
            if (iqRec.packError.empty()) {
                setFileNotice("I/Q recording packed:", iqRec.packFile);
                meas.addEvent("I/Q recording packed: " + fn);
            }
            else {
                setFileNotice("Packing failed, WAV kept:", iqRec.packFile);
                meas.addEvent("I/Q recording: packing failed (" + iqRec.packError + "), WAV kept: " + fn);
            }
        }
        fileNoticePackDone = iqRec.packDone;
        if (iqRec.packing && !iqRec.recording) {
            char b[96];
            snprintf(b, sizeof(b), ui_text::T("Packing I/Q recording: %.0f %%"), 100.0f * iqRec.packProgress);
            fileNoticeText = b;
            if (!iqRec.file.empty()) { fileNoticeFolder = std::filesystem::path(iqRec.file).parent_path().string(); }
            fileNoticeT = std::chrono::steady_clock::now();
            fileNoticeOn = true;
        }
        if (fileNoticeOn && std::chrono::steady_clock::now() - fileNoticeT > std::chrono::seconds(30)) { fileNoticeOn = false; }
        fileNoticeShown = fileNoticeOn;
    }

    // RF / Gain: what is needed often in operation, in a small window that stays
    // open next to the measurement: the RF gain and AFC & level with their live
    // values. The SDR itself (source, device, sample rate) is set in Settings > SDR.
    void drawRfWindow() {
        if (!rfOpen) { return; }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        // fixed width, the height follows the content (never scrolls)
        ImGui::SetNextWindowSizeConstraints(ImVec2(420.0f * style::uiScale, 0.0f), ImVec2(420.0f * style::uiScale, vs.y));
        ImGui::SetNextWindowPos(ImVec2(vs.x * 0.5f, vs.y * 0.3f), ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.0f));
        if (winBegin(ui_text::T("RF / Gain"), std::string("###_inst_rf_") + name, &rfOpen, ImGuiWindowFlags_AlwaysAutoResize)) {
            float w = ImGui::GetContentRegionAvail().x;
            instHeader(ui_text::T("RF gain"), w);
            SourceGainInterface* g = findGainInterface();
            if (g && g->gainControllable() && g->gainStepCount() > 1) {
                // the gain steps of the SDR (same control as in its own settings)
                int st = g->gainStep();
                std::string lbl;
                for (char c : g->gainLabel(st)) { lbl += c; if (c == '%') { lbl += '%'; } }   // as format string
                bool locked = autoGain;
                if (locked) { style::beginDisabled(); }
                ImGui::SetNextItemWidth(w);
                if (ImGui::SliderInt(CONCAT("##_inst_rf_gain_", name), &st, 0, g->gainStepCount() - 1, lbl.c_str())) { g->setGainStep(st); }
                if (locked) { style::endDisabled(); }
                if (locked) { tw::TextDisabled("%s", ui_text::T("Set by the auto RF gain")); }
            }
            else if (g) { tw::TextDisabled(ui_text::T("(hardware AGC on / not running)")); }
            else {
                // sources without gain interface: their own settings (gain controls there)
                sigpath::sourceManager.showSelectedMenu();
            }
            ImGui::Spacing();
            instHeader(ui_text::T("AFC & level"), w);
            drawAfcGain(w, meas.get());
            winEnd();
        }
    }

    // ---- dialogs in the style of the measuring surface ----
    // No window title bar: a header strip like the section headers with the
    // title (and where in it the user is) and softkeys on the right; window,
    // fields and keys in the colours of the measuring surface. Also applied to
    // the SDR++ sections shown inside (colours and frames only).
    int dlgColors = 0, dlgVars = 0;
    void dlgPushStyle() {
        ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
        ImVec4 key = ImGui::GetStyleColorVec4(ImGuiCol_Button);
        ImVec4 fr = ImVec4(bg.x * 0.6f + key.x * 0.4f, bg.y * 0.6f + key.y * 0.4f, bg.z * 0.6f + key.z * 0.4f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_PopupBg, bg);
        ImGui::PushStyleColor(ImGuiCol_ChildBg, bg);
        ImGui::PushStyleColor(ImGuiCol_FrameBg, fr);
        ImGui::PushStyleColor(ImGuiCol_ModalWindowDimBg, ImVec4(0.0f, 0.0f, 0.0f, 0.55f));
        ImGui::PushStyleColor(ImGuiCol_ResizeGrip, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
        // collapsible sections like the keys, not in the accent colour
        ImGui::PushStyleColor(ImGuiCol_Header, key);
        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImGui::GetStyleColorVec4(ImGuiCol_ButtonHovered));
        ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        dlgColors = 8;
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        dlgVars = 5;
    }
    void dlgPopStyle() {
        ImGui::PopStyleColor(dlgColors);
        ImGui::PopStyleVar(dlgVars);
        dlgColors = dlgVars = 0;
    }
    // header strip; returns 1 when "Close" was pressed, 2 for "Manual"
    int dlgHeader(const char* title, const char* where, bool manual) {
        float w = ImGui::GetContentRegionAvail().x;
        float h = ImGui::GetFrameHeight() + 6.0f * style::uiScale;   // low: the pages must fit at 1366 x 700
        ImVec2 p = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(ImGuiCol_TableHeaderBg));
        float ty = p.y + (h - ImGui::GetTextLineHeight()) * 0.5f;
        float x = p.x + ImGui::GetStyle().FramePadding.x;
        dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(ImGuiCol_Text), title);
        if (where && *where) {
            x += ImGui::CalcTextSize(title).x + ImGui::GetFontSize();
            dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(ImGuiCol_TextDisabled), where);
        }
        const char* tClose = ui_text::T("Close");
        const char* tMan = ui_text::T("Manual");
        float pad = ImGui::GetStyle().FramePadding.x * 2.0f;
        float bwC = ImGui::CalcTextSize(tClose).x + 2.0f * pad;
        float bwM = manual ? ImGui::CalcTextSize(tMan).x + 2.0f * pad : 0.0f;
        float sp = ImGui::GetStyle().ItemSpacing.x;
        float bh = h - 4.0f * style::uiScale;
        int r = 0;
        ImGui::SetCursorScreenPos(ImVec2(p.x + w - bwC - (manual ? bwM + sp : 0.0f) - 2.0f * style::uiScale, p.y + 2.0f * style::uiScale));
        if (manual) {
            if (ImGui::Button((std::string(tMan) + "##_dlg_man_" + name).c_str(), ImVec2(bwM, bh))) { r = 2; }
            ImGui::SameLine();
        }
        if (ImGui::Button((std::string(tClose) + "##_dlg_close_" + name).c_str(), ImVec2(bwC, bh))) { r = 1; }
        if (ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { r = 1; }
        ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + h + ImGui::GetStyle().ItemSpacing.y));
        return r;
    }
    // modal dialog; false: not open (nothing to end)
    bool dlgBegin(const char* id, ImVec2 size) {
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        ImGui::SetNextWindowSize(size, ImGuiCond_Appearing);
        ImGui::SetNextWindowPos(ImVec2(vs.x * 0.5f, vs.y * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        dlgPushStyle();
        if (!ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_NoTitleBar)) { dlgPopStyle(); return false; }
        return true;
    }
    void dlgEnd() {
        ImGui::EndPopup();
        dlgPopStyle();
    }
    // modal dialog with header strip (no window title bar); false: not open
    bool dlgBeginH(const char* title, const std::string& id, ImVec2 size) {
        if (!dlgBegin(id.c_str(), size)) { return false; }
        if (dlgHeader(title, nullptr, false) == 1) { ImGui::CloseCurrentPopup(); }
        return true;
    }
    // free window (not modal) with header strip; false: not shown (nothing to end)
    bool winBegin(const char* title, const std::string& id, bool* openFlag, ImGuiWindowFlags extra = 0) {
        dlgPushStyle();
        if (!ImGui::Begin(id.c_str(), openFlag, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | extra)) {
            ImGui::End();
            dlgPopStyle();
            return false;
        }
        if (dlgHeader(title, nullptr, false) == 1) { *openFlag = false; }
        return true;
    }
    void winEnd() {
        ImGui::End();
        dlgPopStyle();
    }
    // on/off switch of the dialogs (instead of a checkbox)
    static bool toggle(const char* label, bool* v) { return tw::Toggle(label, v); }
    // label column for the rows of one block (in em); restored at the end of the scope
    struct FormScope {
        float prev;
        explicit FormScope(float em) : prev(tw::formLabelW()) { if (prev <= 0.0f) { tw::formLabelW() = ImGui::GetFontSize() * em; } }   // the settings dialog sets one column for all pages
        ~FormScope() { tw::formLabelW() = prev; }
    };
    // note at the right end of a dialog row (norm, file name)
    void dlgNote(const char* txt) {
        float tw_ = ImGui::CalcTextSize(txt).x;
        ImGui::SameLine((std::max)(ImGui::GetCursorPosX(), ImGui::GetWindowContentRegionMax().x - tw_ - ImGui::GetStyle().FramePadding.x));
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", txt);
    }
    // left page list as softkeys with group headings in capitals
    bool dlgNavKey(const char* label, const std::string& id, bool on, float h = 0.0f) {
        ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
        if (on) { ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive)); }
        bool r = ImGui::Button((std::string(label) + "###" + id).c_str(), ImVec2(-1.0f, h > 0.0f ? h : ImGui::GetFrameHeight() * 1.3f));
        if (on) { ImGui::PopStyleColor(); }
        ImGui::PopStyleVar();
        return r;
    }

    void drawSettingsDialog() {
        if (settingsOpen) { ImGui::OpenPopup(CONCAT("###_inst_settings_", name)); settingsOpen = false; }
        ImVec2 vs = ImGui::GetMainViewport()->Size;
        // nearly the full window height: the pages fit without scrolling also on small screens
        ImVec2 size((std::min)(vs.x * 0.9f, 1000.0f * style::uiScale), vs.y * 0.97f);
        if (!dlgBegin(CONCAT("###_inst_settings_", name), size)) { return; }
        // pages short enough for the dialog without scrolling (also at 1366 x 768)
        // in groups: the device, the measurement, the application (TETRA), the other operating modes, rarely needed
        static const char* pages[] = { "Display & operation", "Spectrum & waterfall", "SDR", "Audio & recording", "Station & time",
                                       "Calibration & reference", "Limits & alarms", "Logging & report",
                                       "Duplex tables", "Name lists", "Decoder / NETSYMS",
                                       "Modules", "GPS receiver", "TETRA radio", "Audio quality", "M17 receiver", "FM receiver", "DMR receiver", "C4FM receiver", "P25 receiver", "NXDN receiver" };
        // order in the list (GPS and radio beside the SDR); the numbers stay those of the remote control
        static const int order[] = { 0, 1, 2, 12, 13, 3, 4, 5, 6, 14, 7, 8, 9, 10, 15, 16, 17, 18, 19, 20, 11 };
        static const struct { int first; const char* title; const char* caps; } groups[] = { { 0, "Device", "DEVICE" }, { 5, "Measurement", "MEASUREMENT" },
                                                                             { 8, "Application TETRA", "APPLICATION TETRA" }, { 15, "Other operating modes", "OTHER OPERATING MODES" },
                                                                             { 11, "Advanced", "ADVANCED" } };
        const int nPages = (int)(sizeof(order) / sizeof(order[0]));
        // where in the dialog: group and page
        int curOi = 0;
        while (curOi < nPages && order[curOi] != settingsPage) { curOi++; }
        const char* curGroup = "";
        for (int oi = 0; oi <= curOi && oi < nPages; oi++) {
            for (const auto& g : groups) { if (g.first == order[oi]) { curGroup = g.title; } }
        }
        std::string where = std::string(ui_text::T(curGroup)) + "  >  " + ui_text::T(pages[(std::max)(0, (std::min)(settingsPage, 20))]);
        int hr = dlgHeader(ui_text::T("Settings"), where.c_str(), true);
        if (hr == 2) { openManual(); }
        if (hr == 1 || settingsCloseReq.exchange(false)) { ImGui::CloseCurrentPopup(); }
        float navW = (std::max)(190.0f * style::uiScale, ImGui::GetFontSize() * 14.0f);
        ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
        ImGui::BeginChild(CONCAT("##_inst_set_nav_", name), ImVec2(navW, 0), true);
        ImGui::PopStyleColor();
        // spacing of the list: as much air as the height allows (21 keys, 5 headings,
        // 4 gaps between the groups), closer on small screens; there the keys get lower too
        const int nGroups = (int)(sizeof(groups) / sizeof(groups[0]));
        int navGaps = nPages + nGroups - 1 + 3 * (nGroups - 1);
        float navKeyH = ImGui::GetFrameHeight() * 1.3f;
        {
            float room = ImGui::GetContentRegionAvail().y - nGroups * ImGui::GetTextLineHeight() - navGaps * 1.0f * style::uiScale;
            navKeyH = (std::clamp)((std::floor)(room / nPages), ImGui::GetTextLineHeight() + 2.0f * style::uiScale, navKeyH);
        }
        float navFix = nPages * navKeyH + nGroups * ImGui::GetTextLineHeight();
        float navSp = (std::clamp)((std::floor)((ImGui::GetContentRegionAvail().y - navFix) / navGaps), 1.0f * style::uiScale, 5.0f * style::uiScale);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, navSp));
        for (int oi = 0; oi < nPages; oi++) {
            int i = order[oi];
            for (const auto& g : groups) {
                if (g.first != i) { continue; }
                if (oi > 0) { ImGui::Dummy(ImVec2(0.0f, 2.0f * navSp)); }
                ImGui::TextDisabled("%s", ui_text::T(g.caps));
            }
            if (dlgNavKey(ui_text::T(pages[i]), std::string("_inst_setp_") + std::to_string(i) + name, settingsPage == i, navKeyH)) { settingsPage = i; }
        }
        ImGui::PopStyleVar();
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild(CONCAT("##_inst_set_body_", name), ImVec2(0, 0), true);
        // line spacing per page: generous where the page has room, closer where it
        // would not fit (small screens); measured on the previous frame.
        // The estimate below depends on the spacing it was measured with (not every
        // row grows with it), so taking it as it is can alternate between two values
        // every frame and the page flickers. Hence: start with the widest spacing for
        // this page and height and only ever close it up until the page fits; start
        // again when the height changes or the content got shorter.
        const int spPage = (std::max)(0, (std::min)(settingsPage, 20));
        const float spMax = 8.0f * style::uiScale, spMin = 1.0f * style::uiScale;
        const float spAvail = ImGui::GetContentRegionAvail().y;
        if ((std::fabs)(setSpacingAvail[spPage] - spAvail) > 0.5f) {
            setSpacingAvail[spPage] = spAvail;
            setSpacing[spPage] = 0.0f;
            setSpacingUsed[spPage] = 0.0f;
            setSpacingUsedSp[spPage] = 0.0f;
        }
        float spY = setSpacing[spPage] > 0.0f ? (std::min)(setSpacing[spPage], spMax) : spMax;
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, spY));
        // one label column for the core and module rows (lists and sliders flush)
        const float prevLabelCol = ImGui::GetLeftLabelColumn();
        // and the switches: label left in the same column, switch right of it
        const float labelCol = ImGui::GetFontSize() * 16.0f;
        ImGui::SetLeftLabelColumn(labelCol);
        const float prevFormCol = tw::formLabelW();
        tw::formLabelW() = ImGui::GetCursorPosX() + labelCol;
        const float spTop = ImGui::GetCursorPosY();
        float w = ImGui::GetContentRegionAvail().x;
        TetraMeasSnapshot m = meas.get();
        switch (settingsPage) {
        case 0: {
            tw::TextDisabled("%s", ui_text::T("Rarely needed settings - not needed in operation"));
            ImGui::Spacing();
            int lang = ui_text::lang();
            ImGui::LeftLabel(ui_text::T("Language"));
            ImGui::SetNextItemWidth(200.0f * style::uiScale);
            if (ImGui::Combo(("##_inst_lang_" + name).c_str(), &lang, "English\0Deutsch\0")) {
                ui_text::lang() = lang;
                saveInstConfig();
            }
            coreSection("Theme", "Theme", true);
            break;
        }
        case 1:
            coreSection("Display", "Spectrum & waterfall", true);
            break;
        case 2:
            // the SDR itself: source, its own settings, IQ correction, offset,
            // decimation; gain, AFC and level are in the RF / Gain window
            coreSection(nullptr, "SDR source", true);
            sourcemenu::drawSelect();
            sigpath::sourceManager.showSelectedMenu();
            sourcemenu::drawFrontEnd();
            break;
        case 3: {
            coreSection("Sinks", "Audio output", true);
            // the recording section is always there; without a (switched on) recorder a button
            std::string rn = recorderInstance();
            if (recorderOn(rn)) {
                coreSection(rn.c_str(), "Recording", true);
                if (!iqRec.folder.empty()) { folderButtons(iqRec.folder, "rec"); }
            }
            else {
                coreSection(nullptr, "Recording", true);
                tw::TextDisabled("%s", ui_text::T("The recorder module is off."));
                if (ImGui::Button(ui_text::L("Switch the recorder on", "_inst_recon_" + name).c_str())) { ensureRecorder(); }
                if (!recorderErr.empty()) { tw::TextColored(tc::warn(), "%s", recorderErr.c_str()); }
            }
            drawVoiceRecSettings();
            break;
        }
        case 4:
            coreSection(nullptr, "Operator and time correction", true);
            sourcemenu::drawStation();
            break;
        case 5:
            // settings only; the live values are in Measure, "Calibrate SDR" in Alignment
            coreSection(nullptr, "Calibration & reference", true);
            drawLevelCal(this, w);
            drawFreqRefRow(this, w);
            break;
        case 6:
            drawAlarms(w);
            ImGui::Separator();
            tw::TextDisabled("%s", ui_text::T("ACP limits and the burst time mask are set in their views (Measure)."));
            break;
        case 7:
            tw::Text("Log folder:");
            if (logFolder.render("##_inst_logdir_" + name) && logFolder.pathIsValid()) {
                config.acquire();
                config.conf[name]["logPath"] = logFolder.path;
                config.release(true);
            }
            folderButtons(logFolder.expandString(logFolder.path), "log");
            ImGui::Separator();
            drawReport(w);
            break;
        case 8:
            {
                // the only difference between ETSI and amateur radio operation
                int hm = hamMode ? 1 : 0;
                tw::Text("%s", ui_text::T("Duplex table:")); tw::SameNext();
                if (tw::Segmented(CONCAT("_inst_netmode_", name), &hm, "ETSI\0Amateur radio\0")) {
                    hamMode = (hm == 1); applyDuplexMode();
                    config.acquire(); config.conf[name]["hamMode"] = hamMode; config.release(true);
                }
                ImGui::Spacing();
            }
            drawDuplexEditor(w);
            break;
        case 12:
            drawPositionSource(w);
            ImGui::Separator();
            ImGui::Spacing(); instHeader(ui_text::T("GPS mouse (NMEA)"), ImGui::GetContentRegionAvail().x);
            drawGpsConnect(w);
            break;
        case 13: drawRadioPage(w); break;
        case 14: drawAqSettings(w); break;
        case 9:
            drawStationsSwitch();
            ImGui::Spacing();
            // settings only; the stations themselves are in the Monitor strip
            if (stationsOn) { drawNameListButtons(w); }
            else { tw::TextDisabled("%s", ui_text::T("Stations list is off.")); }
            break;
        case 10:
            {
                // standard on the VFO frequency: TETRA, M17, FM, DMR, C4FM, P25 or NXDN; also the key of the status bar
                drawRadioStdSelector();
                ImGui::Spacing();
                // trunked mode (TMO) and / or direct mode (DMO, EN 300 396); also the TETRA key of the status bar
                instHeader(ui_text::T("Operating mode"), ImGui::GetContentRegionAvail().x);
                static const char* tips[3] = { nullptr, nullptr, nullptr };
                tips[0] = ui_text::T("TMO and DMO: the direct mode receiver runs while the decoder is not locked to a cell;\nthe DMO view appears with DM bursts on the TETRA VFO frequency.");
                tips[1] = ui_text::T("Only trunked mode (cell): the direct mode receiver is off.");
                tips[2] = ui_text::T("Direct mode: the DMO view is always shown and the direct mode receiver always runs.");
                std::string items = std::string(ui_text::T("Auto")) + '\0' + ui_text::T("TMO only") + '\0' + "DMO" + '\0';
                if (tw::Segmented(CONCAT("_inst_dmomode_", name), &dmoMode, items.c_str(), tips)) {
                    config.acquire(); config.conf[name]["dmoMode"] = dmoMode; config.release(true);
                }
                ImGui::Spacing();
                drawDmoTxSettings();
            }
            instHeader(ui_text::T("Decoder"), ImGui::GetContentRegionAvail().x);
            tw::TextDisabled(ui_text::T("Streams the demodulated symbols over UDP to an external decoder.\nWhile active, the built-in decoder and all measurements that need it are off."));
            drawNetsyms(w);
            break;
        case 11: drawModulesPage(); break;
        case 15: drawM17Settings(); break;
        case 16: drawFmSettings(); break;
        case 17: drawDmrSettings(); break;
        case 18: drawYsfSettings(); break;
        case 19: drawP25Settings(); break;
        case 20: drawNxdnSettings(); break;
        default: break;
        }
        {
            // rows on this page (about one frame height each) -> spacing that fills the height
            float used = ImGui::GetCursorPosY() - spTop;
            float rowH = ImGui::GetFrameHeight();
            float rows = used / (rowH + spY);
            if (setSpacing[spPage] > 0.0f && setSpacingUsedSp[spPage] == spY && used < setSpacingUsed[spPage] - rowH) {
                // same spacing as last frame, but the page is shorter (e.g. a section
                // collapsed): measure again from the widest spacing
                setSpacing[spPage] = 0.0f;
            }
            else if (rows >= 1.0f && spAvail > 0.0f) {
                float fit = (std::clamp)((std::floor)((spAvail * 0.98f) / rows - rowH), spMin, spMax);
                setSpacing[spPage] = (std::min)(fit, spY);
            }
            setSpacingUsed[spPage] = used;
            setSpacingUsedSp[spPage] = spY;
        }
        ImGui::SetLeftLabelColumn(prevLabelCol);
        tw::formLabelW() = prevFormCol;
        ImGui::PopStyleVar();
        ImGui::EndChild();
        dlgEnd();
    }

    void drawConstellation(float width) {
        TetraMeasSnapshot m = meas.get();
        // with the offset removed from the display, judge the colour by the
        // offset-free EVM as well (EVM = 10^(-MER/20))
        float evm = compOriginOffset ? 100.0f * powf(10.0f, -m.merExclDb / 20.0f) : m.evmPct;
        bool good = m.valid && m.symSync && evm <= TetraConstellationView::RMS_LIMIT * 100.0f;
        float evmPk = compOriginOffset ? m.evmPeakExclPct : m.evmPeakPct;
        constView.peakWarn = good && evmPk >= TetraConstellationView::PEAK_LIMIT * 100.0f;
        constView.legendEvm = m.valid ? evm : NAN;
        constView.legendWhat = compOriginOffset ? "EVM w/o I/Q offset" : "EVM";
        // Colours follow the theme if it defines "Constellation*" keys (e.g. "RoSc light", "RoSc dark")
        {
            TetraConstellationView::Palette p;
            ImVec4 c;
            auto take = [&](const char* key, ImU32& dst) {
                if (gui::themeManager.getExtraColor(key, c)) { dst = ImGui::ColorConvertFloat4ToU32(c); }
            };
            take("ConstellationBg", p.bg);
            take("ConstellationBorder", p.border);
            take("ConstellationGrid", p.grid);
            take("ConstellationPeakZone", p.peakZone);
            take("ConstellationRmsZone", p.rmsZone);
            take("ConstellationRmsRing", p.rmsRing);
            take("ConstellationMarker", p.marker);
            take("ConstellationDotGood", p.dotGood);
            take("ConstellationDotWarn", p.dotWarn);
            take("ConstellationDotBad", p.dotBad);
            take("ConstellationText", p.text);
            take("ConstellationIdeal", p.ideal);
            take("ConstellationLegendGood", p.legendGood);
            take("ConstellationLegendBad", p.legendBad);
            constView.pal = p;
        }
        constView.draw(CONCAT("##_tetra_cview_", name), ImVec2(width, width), constellation8, good, m.symSync);
    }

    void drawOffsetCompCheckbox(const char* suffix = "") {
        if (toggle(CONCAT(std::string("Remove I/Q offset##_tetra_ccomp_") + suffix, name), &compOriginOffset)) {
            config.acquire();
            config.conf[name]["compOriginOffset"] = compOriginOffset;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Display only: centers the point clouds by removing the constant\n"
                              "I/Q (origin) offset, like 'compensate origin offset' on a VSA.\n"
                              "MER/EVM and the I/Q offset value are still measured without it."));
        }
    }


    // ---------------- Network & cell (SYNC, SYSINFO, MLE broadcast) ----------------

    static const char* cellLoadName(int l) {
        switch (l & 3) { case 1: return "low"; case 2: return "medium"; case 3: return "high"; default: return "not given"; }
    }

    // days since 1970-01-01 for a civil date (proleptic Gregorian)
    static int64_t daysFromCivil(int64_t y, unsigned m, unsigned d) {
        y -= m <= 2;
        const int64_t era = (y >= 0 ? y : y - 399) / 400;
        const unsigned yoe = (unsigned)(y - era * 400);
        const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
        const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        return era * 146097 + (int64_t)doe - 719468;
    }

    static std::string fmtUtc(int64_t t) {
        int64_t days = t >= 0 ? t / 86400 : (t - 86399) / 86400;
        int64_t sod = t - days * 86400;
        // civil from days
        int64_t z = days + 719468;
        int64_t era = (z >= 0 ? z : z - 146096) / 146097;
        unsigned doe = (unsigned)(z - era * 146097);
        unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
        int64_t y = (int64_t)yoe + era * 400;
        unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        unsigned mp = (5 * doy + 2) / 153;
        unsigned d = doy - (153 * mp + 2) / 5 + 1;
        unsigned m = mp < 10 ? mp + 3 : mp - 9;
        y += (m <= 2);
        char buf[48];
        snprintf(buf, sizeof(buf), "%04lld-%02u-%02u %02d:%02d:%02d", (long long)y, m, d,
                 (int)(sod / 3600), (int)((sod / 60) % 60), (int)(sod % 60));
        return buf;
    }

    // part 0: both sections as tree nodes (classic layout); part 1 only the cell
    // parameters, part 2 only the network broadcast (instrument view, one page
    // each, the neighbour cells paged)
    void drawCellDetails(float menuWidth, int part = 0) {
        const tetra_display_state* d = osmotetradecoder.getDisplay();
        if (!d) { return; }
        ImVec4 val = tc::val();
        auto row = [&](const char* label, const char* tip, const char* fmt, auto... args) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(label);
            if (tip && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", tip); }
            ImGui::TableSetColumnIndex(1);
            tw::TextColored(val, fmt, args...);
            if (tip && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", tip); }
        };
        ImGuiTableFlags tf = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg;

        if (part == 1 || (part == 0 && ImGui::TreeNode(CONCAT("Cell parameters (SYNC / SYSINFO)##_tetra_cellp_", name)))) {
            if (!d->sync_valid && !d->sysinfo_valid) { tw::TextDisabled(ui_text::T("no SYNC / SYSINFO received yet")); }
            else if (ImGui::BeginTable(CONCAT("##_tetra_cellt_", name), 2, tf)) {
                static const float offKHz[4] = { 0.0f, 6.25f, -6.25f, 12.5f };
                static const char* sharing[4] = { "continuous transmission", "carrier sharing", "MCCH sharing", "traffic carrier sharing" };
                static const int resFrames[8] = { 1, 2, 3, 4, 6, 9, 12, 18 };
                if (d->sysinfo_valid) {
                    row("Main carrier", "Carrier number of the main carrier (MCCH), from SYSINFO.", "%d (band %d, offset %+.2f kHz)",
                        d->main_carrier, d->freq_band, offKHz[d->freq_offset & 3]);
                    row("Location area (LA)", "Location area of this cell. Moving to a cell with another LA\nmakes the radios register again.", "%d", d->la);
                    row("Subscriber classes", "16-bit mask of subscriber classes allowed to access this cell (decimal).", "%u", (unsigned)d->subscr_class);
                    row("MS max TX power", "Maximum transmit power a radio may use in this cell.", "%d dBm", d->ms_txpwr_max ? 10 + 5 * d->ms_txpwr_max : 0);
                    row("Min RX access level", "A radio needs at least this downlink level to use the cell\n(RXLEV_ACCESS_MIN).", "%d dBm", -125 + 5 * d->rxlev_access_min);
                    row("Access parameter", "Reference for open-loop power control of the radios on access\n(ACCESS_PARAMETER).", "%d dBm", -53 + 2 * d->access_parameter);
                    if (d->radio_dl_timeout) {
                        row("Radio DL timeout", "Time without decodable downlink after which a radio gives up\nthe cell (multiples of 144 timeslots).", "%d x 144 slots (%.1f s)",
                            d->radio_dl_timeout, d->radio_dl_timeout * 144 * (85.0 / 6.0) / 1000.0);
                    } else {
                        row("Radio DL timeout", "Time without decodable downlink after which a radio gives up the cell.", "%s", "disabled");
                    }
                    row("Secondary control ch.", "Number of common secondary control channels (CSCH) in use.", "%d", d->num_csch);
                    if (d->cck_valid) { row("CCK identifier", "Common cipher key in use (air interface encryption, security class 3).", "%d", d->cck_id); }
                }
                if (d->sync_valid) {
                    row("Cell load (SYNC)", "Cell service level from D-MLE-SYNC.", "%s", cellLoadName(d->cell_load_sync));
                    row("Air interface", "System code from SYNC (TS 100 392-2 table 21.76): 0 = ETS 300 392-2 ed. 1\n"
                        "(no security), 1 = ed. 1 with EN 300 392-7 V2.1.1, 2 = EN 300 392-2 V2.3.2 to V2.6.1,\n"
                        "3 = from V3.1.1 (Release 2), 8..9 = reserved, 10..15 = direct mode (DMO).", "code %d", d->system_code);
                    row("Sharing mode", "Whether the carrier / MCCH is shared between several cells.", "%s", sharing[d->sharing_mode & 3]);
                    if (d->sharing_mode == 2) {
                        row("Reserved frames", "MCCH sharing: frames reserved for this cell per two multiframes.", "%d", resFrames[d->ts_reserved_frames & 7]);
                    }
                    row("U-plane DTX", "Discontinuous transmission allowed on the traffic channel.", "%s", d->uplane_dtx ? "yes" : "no");
                    row("Frame 18 extension", "Radios may use frame 18 for extra signalling.", "%s", d->frame18_ext ? "yes" : "no");
                    row("Late entry", "Late entry information is sent for ongoing group calls.", "%s", d->late_entry ? "supported" : "no");
                    row("Neighbour broadcast", "D-MLE-SYNC: D-NWRK-BROADCAST sent / enquiry supported.", "%s / %s",
                        (d->nb_cell_bcast & 2) ? "yes" : "no", (d->nb_cell_bcast & 1) ? "yes" : "no");
                }
                ImGui::EndTable();
            }
            if (part == 0) { ImGui::TreePop(); }
        }

        if (part == 2 || (part == 0 && ImGui::TreeNode(CONCAT("Network broadcast & neighbour cells##_tetra_nb_", name)))) {
            int64_t now = (int64_t)time(nullptr);
            if (!d->nwrk_count) {
                tw::TextDisabled(ui_text::T("no D-NWRK-BROADCAST received yet"));
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Sent by the network every few seconds to minutes, if at all\n(see 'Neighbour broadcast' in the cell parameters)."));
                }
            } else {
                tw::Text(ui_text::T("Received: %u, last %llds ago"), d->nwrk_count, (long long)(now - d->nwrk_rx_time));
                if (tw::SameSmallButton(CONCAT("Clear##_tetra_nbclr_", name))) { osmotetradecoder.clearNeighbours(); }
                if (ImGui::BeginTable(CONCAT("##_tetra_nwt_", name), 2, tf)) {
                    if (d->reselect_valid) {
                        row("Slow reselect", "Threshold / hysteresis for normal cell reselection (2 dB steps).", "%d dB / %d dB", 2 * d->slow_resel_thr, 2 * d->slow_resel_hyst);
                        row("Fast reselect", "Threshold / hysteresis for fast (urgent) cell reselection.", "%d dB / %d dB", 2 * d->fast_resel_thr, 2 * d->fast_resel_hyst);
                        row("Cell load", "Cell load from D-NWRK-BROADCAST.", "%s", cellLoadName(d->cell_load_nwrk));
                    }
                    if (d->nettime_valid) {
                        int64_t base = daysFromCivil(2000 + d->nettime_year, 1, 1) * 86400 + (int64_t)d->nettime_utc * 2;
                        int64_t netNow = base + (now - d->nettime_rx_time);
                        int offMin = (d->nettime_sign ? -1 : 1) * d->nettime_offset * 15;
                        row("Network time", "TETRA network time (UTC, 2 s resolution), advanced by the age of the message.", "%s UTC", fmtUtc(netNow).c_str());
                        row("Local offset", "Local time offset announced by the network.", "%+03d:%02d", offMin / 60, std::abs(offMin) % 60);
                        row("vs. PC clock", "Network time minus PC clock at reception (2 s resolution).", "%+lld s", (long long)(base - d->nettime_rx_time));
                    }
                    ImGui::EndTable();
                }
                if (d->n_neigh > 0) {
                    tw::Text(ui_text::T("Neighbour cells: %d"), d->n_neigh);
                    int nN = (std::min)(d->n_neigh, 16);
                    const std::string pgId = "nb" + name;
                    ListPage lp = part == 2 ? listPage(pgId, nN, listRowsFit(ImGui::GetContentRegionAvail().y, nN, false)) : ListPage{ 0, nN };
                    if (part == 2) { pageBar(pgId, lp, true); }
                    if (ImGui::BeginTable(CONCAT("##_tetra_neigh_", name), 7, tf | ImGuiTableFlags_Borders | ImGuiTableFlags_Resizable)) {
                        ImGui::TableSetupColumn("Cell");
                        ImGui::TableSetupColumn("DL MHz");
                        ImGui::TableSetupColumn("LA");
                        ImGui::TableSetupColumn("Load");
                        ImGui::TableSetupColumn("Min RX");
                        ImGui::TableSetupColumn("Age");
                        ImGui::TableSetupColumn("");
                        ImGui::TableHeadersRow();
                        for (int i = lp.first; i < lp.first + lp.count; i++) {
                            const auto& n = d->neigh[i];
                            int band = n.has_ext ? n.band : d->freq_band;
                            int off = n.has_ext ? n.offset : d->freq_offset;
                            double f = (double)tetra_dl_carrier_hz((uint8_t)band, (uint16_t)n.main_carrier, (uint8_t)off);
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            tw::Text("%d%s", n.cell_id, n.synced ? " (sync)" : "");
                            if (ImGui::IsItemHovered()) {
                                ImGui::SetTooltip(ui_text::T("Cell identifier %d, carrier %d%s\nMCC %s, MNC %s, max MS TX %s"),
                                                  n.cell_id, n.main_carrier, n.synced ? ui_text::T(", synchronised to this cell") : "",
                                                  n.mcc >= 0 ? std::to_string(n.mcc).c_str() : "-",
                                                  n.mnc >= 0 ? std::to_string(n.mnc).c_str() : "-",
                                                  n.txpwr > 0 ? (std::to_string(10 + 5 * n.txpwr) + " dBm").c_str() : "-");
                            }
                            ImGui::TableSetColumnIndex(1);
                            tw::TextColored(val, "%.4f", f / 1e6);
                            ImGui::TableSetColumnIndex(2);
                            if (n.la >= 0) { tw::Text("%d", n.la); } else { tw::TextDisabled("-"); }
                            ImGui::TableSetColumnIndex(3);
                            ImGui::TextUnformatted(cellLoadName(n.load));
                            ImGui::TableSetColumnIndex(4);
                            if (n.rxlev_min >= 0) { tw::Text("%d dBm", -125 + 5 * n.rxlev_min); } else { tw::TextDisabled("-"); }
                            ImGui::TableSetColumnIndex(5);
                            tw::Text("%llds", (long long)(now - n.rx_time));
                            ImGui::TableSetColumnIndex(6);
                            if (f > 1e6 && ImGui::SmallButton(CONCAT("Tune##_tetra_ntune_" + std::to_string(i) + "_", name))) {
                                tuner::tune(tuner::TUNER_MODE_NORMAL, name, f);
                            }
                        }
                        ImGui::EndTable();
                        if (part == 2) { pageWheel(pgId, lp); }
                    }
                }
            }
            if (part == 0) { ImGui::TreePop(); }
        }
    }

    // details: with the two sections of drawCellDetails (classic layout, strip)
    void drawNetworkBody(float menuWidth, bool details = true) {
        TetraDemodulatorModule* _this = this;
        if (dmoShown()) { drawDmoDetails(menuWidth); return; }
        if (opM17()) { drawM17Details(menuWidth); return; }
        if (opFm()) { drawFmDetails(menuWidth); return; }
        if (opDmr()) { drawDmrDetails(menuWidth); return; }
        if (opYsf()) { drawYsfDetails(menuWidth); return; }
        if (opP25()) { drawP25Details(menuWidth); return; }
        if (opNxdn()) { drawNxdnDetails(menuWidth); return; }
        ImGui::BoxIndicator(ImGui::GetFontSize()*2, _this->symbolExtractor.sync ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255));
        tw::SameText(" Sync");
        //OSMO-TETRA
        int dec_st = _this->osmotetradecoder.getRxState();
        ImGui::BoxIndicator(ImGui::GetFontSize()*2, (dec_st == 0) ? IM_COL32(230, 5, 5, 255) : ((dec_st == 2) ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 230, 5, 255)));
        tw::SameText(" Decoder:  %s", (dec_st == 0) ? "Unlocked" : ((dec_st == 2) ? "Locked" : "Know next start"));
        if(dec_st != 2) {
            style::beginDisabled();
        }
        tw::Text("Hyperframe: "); tw::SameTextColored(tc::val(), "%05d", _this->osmotetradecoder.getCurrHyperframe()); tw::SameText(" | Multiframe: "); tw::SameTextColored(tc::val(), "%02d", _this->osmotetradecoder.getCurrMultiframe()); tw::SameText("| Frame: "); tw::SameTextColored(tc::val(), "%02d", _this->osmotetradecoder.getCurrFrame());
        tw::Text("Timeslots: ");
        for(int i = 0; i < 4; i++) {
            switch(_this->osmotetradecoder.getTimeslotContent(i)) {
                case 0:
                    tw::SameTextColored(tc::lgrey(), "UL");
                    break;
                case 1:
                    tw::SameTextColored(tc::magenta(), "DATA");
                    break;
                case 2:
                    tw::SameTextColored(tc::val(), "NDB");
                    break;
                case 3:
                    tw::SameTextColored(tc::cyan(), "SYNC");
                    break;
                case 4:
                    tw::SameTextColored(tc::good(), "VOICE");
                    break;
            }
        }
        int crc_failed = _this->osmotetradecoder.getLastCrcFail();
        if(crc_failed) {
            ImGui::BoxIndicator(ImGui::GetFontSize()*2, IM_COL32(230, 5, 5, 255));
            tw::SameText(" CRC: "); tw::SameTextColored(tc::bad(), "FAIL");
            style::beginDisabled();
        } else {
            ImGui::BoxIndicator(ImGui::GetFontSize()*2, IM_COL32(5, 230, 5, 255));
            tw::SameText(" CRC: "); tw::SameTextColored(tc::good(), "PASS");
        }
        int dl_usg = _this->osmotetradecoder.getDlUsage();
        int ul_usg = _this->osmotetradecoder.getUlUsage();
        tw::Text("DL:");tw::SameTextColored(tc::val(), "%7.4f", ((float)_this->osmotetradecoder.getDlFreq()/1000000.0f));tw::SameText(" MHz ");tw::SameTextColored(tc::val(), (dl_usg == 0 ? "Unalloc" : (dl_usg == 1 ? "Assigned ctl" : (dl_usg == 2 ? "Common ctl" : (dl_usg == 3 ? "Reserved" : "Traffic")))));
        tw::Text("UL:");tw::SameTextColored(tc::val(), "%7.4f", ((float)_this->osmotetradecoder.getUlFreq()/1000000.0f));tw::SameText(" MHz ");tw::SameTextColored(tc::val(), (ul_usg == 0 ? "Unalloc" : "Traffic"));
        tw::Text("Duplex: ");tw::SameTextColored(tc::val(), ui_text::T("Table %d, Band %d%s"),
            _this->osmotetradecoder.getDuplexIdx(), _this->osmotetradecoder.getFreqBand(),
            _this->osmotetradecoder.getReverseOp() ? ui_text::T(", reverse") : "");
        tw::Text("Access1: ");tw::SameTextColored(tc::val(), "%c / %d", _this->osmotetradecoder.getAccess1Code(), _this->osmotetradecoder.getAccess1());tw::SameText("| Access2: ");tw::SameTextColored(tc::val(), "%c / %d", _this->osmotetradecoder.getAccess2Code(), _this->osmotetradecoder.getAccess2());
        tw::Text("MCC: ");tw::SameTextColored(tc::val(), "%03d", _this->osmotetradecoder.getMcc());tw::SameText("| MNC: ");tw::SameTextColored(tc::val(), "%03d", _this->osmotetradecoder.getMnc());tw::SameText("| CC: ");tw::SameTextColored(tc::val(), "%d", _this->osmotetradecoder.getCc());
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Colour code (0..63) from the SYNC PDU = %d.\nIt is part of the scrambling code: if it were wrong,\nno other channel would pass its CRC."), _this->osmotetradecoder.getCc());
        }
        ImVec4 on_color = tc::good();
        ImVec4 off_color = tc::bad();
        tw::TextColored(_this->osmotetradecoder.getAdvancedLink() ? on_color : off_color, "Adv. link  ");tw::SameTextColored(_this->osmotetradecoder.getAirEncryption() ? on_color : off_color, "Encryption  ");tw::SameTextColored(_this->osmotetradecoder.getSndcpData() ? on_color : off_color, "SNDCP");
        tw::TextColored(_this->osmotetradecoder.getCircuitData() ? on_color : off_color, "Circuit data  ");tw::SameTextColored(_this->osmotetradecoder.getVoiceService() ? on_color : off_color, "Voice  ");tw::SameTextColored(_this->osmotetradecoder.getNormalMode() ? on_color : off_color, "Normal mode");
        tw::TextColored(_this->osmotetradecoder.getMigrationSupported() ? on_color : off_color, "Migration  ");tw::SameTextColored(_this->osmotetradecoder.getNeverMinimumMode() ? on_color : off_color, "Never min mode  ");tw::SameTextColored(_this->osmotetradecoder.getPriorityCell() ? on_color : off_color, "Priority cell");
        tw::TextColored(_this->osmotetradecoder.getDeregMandatory() ? on_color : off_color, "Dereg req.  ");tw::SameTextColored(_this->osmotetradecoder.getRegMandatory() ? on_color : off_color, "Reg req.");
        {
            // encryption indicator only: nothing is decrypted in this edition
            const struct tetra_display_state* ds = _this->osmotetradecoder.getDisplay();
            bool air = _this->osmotetradecoder.getAirEncryption();
            uint64_t enc = _this->subscribers.encryptedCount();
            tw::Text(ui_text::T("Air interface encryption:"));
            if (!air) { tw::SameTextColored(tc::val(), ui_text::T("not offered by the cell")); }
            else if (ds && ds->cck_valid) { tw::SameTextColored(tc::warn(), ui_text::T("offered, CCK %d in use (security class 3)"), ds->cck_id); }
            else { tw::SameTextColored(tc::warn(), "offered"); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("From the cell broadcast (D-MLE-SYSINFO air interface encryption service,\n"
                                  "CCK identifier in SYSINFO, TS 100 392-2). This program does NOT decrypt:\n"
                                  "encrypted messages and calls are only marked as encrypted."));
            }
            // Security information in the extended services broadcast of SYSINFO
            // (TS 100 392-2 table 21.67, TS 100 392-7 V4.2.1 A.8.77 table A.104)
            // The option field of SYSINFO rotates (multiframe definitions, access code,
            // extended services), so the value is kept and the line is always there:
            // a line that comes and goes moves everything below it.
            tw::Text("Security:");
            if (!ds || !ds->ext_valid) {
                tw::SameTextDisabled("not broadcast yet");
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Sent in the extended services broadcast of D-MLE-SYSINFO,\nwhich the cell transmits only in some SYSINFO PDUs.")); }
            }
            else {
                uint32_t si = (ds->ext_services >> 12) & 0xff;
                bool auth = si & 0x80, sc1 = si & 0x40, sc3 = si & 0x20;
                tw::SameTextColored(tc::val(), "authentication %s", auth ? "required" : "not required");
                if (air) {
                    tw::SameTextColored(tc::val(), ui_text::T(", class 1 MS %s, class %d MS"), sc1 ? ui_text::T("supported") : ui_text::T("not supported"), sc3 ? 3 : 2);
                    if (!sc3) { tw::SameTextColored(tc::val(), " (SCKN %u)", si & 0x1f); }
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("Security information element of the cell (TS 100 392-7 A.8.77):\n"
                                      "authentication, security class 1 support, class 2 (static cipher key)\n"
                                      "or class 3 (dynamic / common cipher keys)%s.\nLast received %lds ago."), sc3 ? "" : ui_text::T(", SCK number"),
                                      (long)(time(nullptr) - ds->ext_rx_time));
                }
            }
            // algorithm: only sent on the downlink in D-LOCATION UPDATE COMMAND
            if (ds && ds->ksg_valid) {
                long ago = (long)(time(nullptr) - ds->ksg_rx_time);
                char alg[48];
                // TS 100 392-7 V4.2.1 A.8.41, table A.73: 0..6 TEA1..TEA7, 7 reserved,
                // 8..11 proprietary, 12..15 reserved (proprietary before V4.1.1)
                if (ds->ksg_number < 7) { snprintf(alg, sizeof(alg), "TEA%d", ds->ksg_number + 1); }
                else { snprintf(alg, sizeof(alg), "%s %d", (ds->ksg_number >= 8 && ds->ksg_number <= 11) ? "proprietary" : "reserved", ds->ksg_number); }
                tw::Text("Algorithm:");
                tw::SameTextColored(tc::warn(), ui_text::T("%s, security class %d"), alg, ds->ksg_sec_class);
                tw::SameTextDisabled("(seen %lds ago)", ago);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("KSG number from the ciphering parameters of a D-LOCATION UPDATE COMMAND\n"
                                      "(TS 100 392-7 A.8.12 / A.8.41). Indication only - nothing is decrypted."));
                }
            }
            else if (air) {
                tw::Text("Algorithm:"); tw::SameTextDisabled(ui_text::T("not seen (sent on the downlink only in D-LOCATION UPDATE COMMAND)"));
            }
            if (enc > 0) {
                tw::TextColored(tc::warn(), ui_text::T("Encrypted PDUs seen: %llu"), (unsigned long long)enc);
                tw::SameTextDisabled(ui_text::T("(not decoded - no decryption in this program)"));
            }
        }
        if(crc_failed) {
            style::endDisabled();
        }
        if(dec_st != 2) {
            style::endDisabled();
        }
        if (details) { drawCellDetails(menuWidth); }
    }

    // ---------------- TX analysis (spectrum, adjacent channel power) ----------------

    void txaLoop() {
        if (!enabled || !vfo || !txaRun) {
            if (txa.isRunning()) { txa.stop(); }
            return;
        }
        double off = vfo->getOffset();   // same value as the other users of the shared tap
        if (!txa.isRunning()) {
            txa.setFftSize(4096 << txaFftIdx);
            txa.setAverages(txaAvg);
            txa.start(off);
        } else {
            txa.setOffset(off);
        }
        TetraMeasSnapshot m = meas.get();
        txa.setCarrierOffsetHz((m.valid && m.symSync) ? m.carrierOffsetHz : 0.0);
        // TS 100 394-1 7.1.3.1: adjacent channels from the nominal frequency. Without a
        // frequency reference the SDR is further off than a base station may be
        // (+-0.2 ppm), so the received carrier is the better estimate of the nominal frequency.
        // With a reference the nominal frequency is the one SYSINFO names; the tap is centred
        // on the VFO, which the AFC may have moved away from it
        double acpRef = 0.0;
        if (m.valid && m.symSync) {
            if (freqRef == 0) { acpRef = m.carrierOffsetHz; }
            else if (m.absErrValid) { acpRef = m.carrierOffsetHz - m.absErrHz; }
        }
        txa.setAcpRefHz(acpRef);
    }

    void saveTxaConfig() {
        config.acquire();
        config.conf[name]["txaRun"] = txaRun;
        config.conf[name]["txaFft"] = txaFftIdx;
        config.conf[name]["txaAvg"] = txaAvg;
        config.conf[name]["txaLimits"] = json::array({ txaLimit[0], txaLimit[1], txaLimit[2] });
        config.conf[name]["txaPowerKnown"] = txaPowerKnown;
        config.conf[name]["txaPowerDbm"] = txaPowerDbm;
        config.release(true);
    }

    // ACP limit at 25 / 50 / 75 kHz (i = 0..2); TS 100 394-1 7.1.3.2: no requirement
    // below -36 dBm, applied to the transmit power entered under ACP limits
    float txaEffLimit(int i) const {
        float l = txaLimit[i];
        if (txaPowerKnown) { l = (std::max)(l, -36.0f - txaPowerDbm); }
        return l;
    }

    void drawTxaSpectrum(const TxAnalysisResult& r, float width, double rxDcHz) {
        const float h = instUi ? mainFlex(90.0f * style::uiScale, 230.0f * style::uiScale, 3.0f) : 230.0f * style::uiScale;
        ImGuiWindow* window = ImGui::GetCurrentWindow();
        if (window->SkipItems) { return; }
        ImVec2 p0 = window->DC.CursorPos;
        ImRect bb(p0, ImVec2(p0.x + width, p0.y + h));
        ImGui::ItemSize(ImVec2(width, h));
        if (!ImGui::ItemAdd(bb, ImGui::GetID(CONCAT("##_tetra_txaplot_", name)))) { return; }
        // colours follow the constellation palette of the theme
        TetraConstellationView::Palette pal = constView.pal;
        ImDrawList* dl = window->DrawList;
        dl->AddRectFilled(bb.Min, bb.Max, pal.bg);
        dl->AddRect(bb.Min, bb.Max, pal.border);
        const float lm = 34.0f * style::uiScale, bm = 16.0f * style::uiScale;
        ImRect pr(ImVec2(bb.Min.x + lm, bb.Min.y + 4), ImVec2(bb.Max.x - 6, bb.Max.y - bm));
        const double span = 100000.0;
        double top = std::ceil((r.inbandDensityDb + 10.0) / 10.0) * 10.0;
        double bot = top - 100.0;
        auto X = [&](double f) { return (float)(pr.Min.x + (f + span) / (2.0 * span) * pr.GetWidth()); };
        auto Y = [&](double db) {
            double t = (top - db) / (top - bot);
            t = std::clamp(t, 0.0, 1.0);
            return (float)(pr.Min.y + t * pr.GetHeight());
        };
        char buf[32];
        for (double db = top; db >= bot - 0.1; db -= 10.0) {
            dl->AddLine(ImVec2(pr.Min.x, Y(db)), ImVec2(pr.Max.x, Y(db)), pal.grid);
            snprintf(buf, sizeof(buf), "%.0f", db);
            dl->AddText(ImVec2(bb.Min.x + 3, Y(db) - ImGui::GetFontSize() * 0.5f), pal.text, buf);
        }
        for (double f = -span; f <= span + 1; f += 25000.0) {
            dl->AddLine(ImVec2(X(f), pr.Min.y), ImVec2(X(f), pr.Max.y), pal.grid);
            snprintf(buf, sizeof(buf), "%+.0f", f / 1000.0);
            dl->AddText(ImVec2(X(f) - 10, pr.Max.y + 1), pal.text, f == 0 ? "0" : buf);
        }
        // adjacent channel windows
        for (int i = 0; i < 6; i++) {
            double c = TxMath::ACP_OFF[i];
            double hw = (1.0 + TxMath::ALPHA) * TxMath::RS / 2.0;
            dl->AddRectFilled(ImVec2(X(c - hw), pr.Min.y), ImVec2(X(c + hw), pr.Max.y), (pal.rmsZone & 0x00FFFFFF) | 0x18000000);
        }
        dl->PushClipRect(pr.Min, pr.Max, true);
        const int n = (int)r.psdDb.size();
        auto curve = [&](const std::vector<float>& v, ImU32 col, float th) {
            if ((int)v.size() != n || n < 2) { return; }
            // one point per pixel column: max of the bins (keeps narrow lines visible)
            int cols = (int)pr.GetWidth();
            ImVec2 prev;
            bool have = false;
            for (int c = 0; c < cols; c++) {
                double fa = -span + 2.0 * span * c / cols, fb = -span + 2.0 * span * (c + 1) / cols;
                int ka = (int)std::floor(fa / r.binHz) + n / 2, kb = (int)std::ceil(fb / r.binHz) + n / 2;
                ka = std::clamp(ka, 0, n - 1); kb = std::clamp(kb, ka, n - 1);
                float mx = -400.0f;
                for (int k = ka; k <= kb; k++) { mx = (std::max)(mx, v[k]); }
                ImVec2 pt(pr.Min.x + c, Y(mx));
                if (have) { dl->AddLine(prev, pt, col, th); }
                prev = pt;
                have = true;
            }
        };
        curve(r.floorDb, IM_COL32(140, 140, 140, 200), 1.0f);
        // ideal TETRA spectrum, scaled to the measured in-band density
        {
            ImVec2 prev;
            bool have = false;
            for (double f = -13000; f <= 13000; f += 250) {
                double w = TxMath::rcWeight(f);
                double db = w > 1e-12 ? r.inbandDensityDb + 10.0 * std::log10(w) : bot;
                ImVec2 pt(X(f), Y(db));
                if (have) { dl->AddLine(prev, pt, pal.ideal ? pal.ideal : pal.dotGood, 1.0f); }
                prev = pt;
                have = true;
            }
        }
        curve(r.psdDb, ImGui::GetColorU32(ImGuiCol_PlotLines), 1.2f * style::uiScale);
        if (std::fabs(rxDcHz) < span) {
            dl->AddLine(ImVec2(X(rxDcHz), pr.Min.y), ImVec2(X(rxDcHz), pr.Max.y), pal.dotBad, 1.0f);
            dl->AddText(ImVec2(X(rxDcHz) + 3, pr.Min.y + 2), pal.dotBad, "RX DC");
        }
        dl->PopClipRect();
        snprintf(buf, sizeof(buf), "RBW %.0f Hz", r.rbwHz);
        dl->AddText(ImVec2(pr.Max.x - ImGui::CalcTextSize(buf).x - 4, pr.Min.y + 2), pal.text, buf);
    }

    void drawTxAnalysis(float menuWidth) {
        // instrument view: softkeys "Analysis" and "Channel raster"
        if (!instUi && toggle(CONCAT("25 kHz channel raster in the spectrum##_tetra_raster_", name), &chanRaster)) {
            config.acquire();
            config.conf[name]["chanRaster"] = chanRaster;
            config.release(true);
        }
        if (!instUi && ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Dashed lines at +-12.5 kHz and +-37.5 kHz around the TETRA channel:\n"
                              "the own channel and the adjacent channels (ACP measurement).\n"
                              "Smoothing of the spectrum: Display menu -> FFT Smoothing."));
        }
        if (!instUi && toggle(CONCAT("Run analysis (250 kHz tap)##_tetra_txarun_", name), &txaRun)) { saveTxaConfig(); }
        if (!instUi && ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("250 kHz wide tap around the TETRA channel (288 kS/s, not shown on the waterfall).\n"
                              "Shared with modulation accuracy and multipath: one tap at the full SDR\n"
                              "rate instead of one per analysis."));
        }
        if (!txaRun) {
            tw::TextDisabled(ui_text::T("Spectrum, adjacent channel power, occupied bandwidth,\nshoulders and carrier leakage of the received carrier."));
            return;
        }
        ImGui::SetNextItemWidth(menuWidth * 0.45f);
        const char* rbws = "122 Hz (4k FFT)\0" "61 Hz (8k FFT)\0" "31 Hz (16k FFT)\0";
        if (ImGui::Combo(CONCAT("RBW##_tetra_txarbw_", name), &txaFftIdx, rbws)) {
            txa.setFftSize(4096 << txaFftIdx);
            saveTxaConfig();
        }
        tw::SameLineFor(menuWidth * 0.3f + tw::textWidth("Avg") + ImGui::GetStyle().ItemInnerSpacing.x);
        ImGui::SetNextItemWidth(menuWidth * 0.3f);
        if (ImGui::SliderInt(CONCAT("Avg##_tetra_txaavg_", name), &txaAvg, 1, 100)) {
            txa.setAverages(txaAvg);
            saveTxaConfig();
        }
        if (ImGui::SmallButton(CONCAT("Reset average##_tetra_txarst_", name))) { txa.resetAverage(); }
        if (tw::SameSmallButton(CONCAT("Store floor##_tetra_txaflr_", name))) { txa.storeFloor(); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Stores the current averaged spectrum as the receiver's measurement floor.\n"
                              "Do this with the transmitter off or the SDR input terminated (50 ohm),\n"
                              "same gain and sample rate. Results close to the floor are marked.\n"
                              "Without a stored floor, the noise far from the carrier is used."));
        }
        if (txa.hasFloor()) {
            if (tw::SameSmallButton(CONCAT("Clear floor##_tetra_txaflc_", name))) { txa.clearFloor(); }
        }

        TxAnalysisResult r = txa.get();
        TetraMeasSnapshot m = meas.get();
        ImVec4 good = tc::good(), warn = tc::warn(), bad = tc::bad(), val = tc::val();

        // receiver DC position relative to the channel
        double centerOff = vfo ? vfo->wtfVFO->centerOffset : 0.0;
        double rxDcHz = -centerOff;   // the SDR's own DC, seen from the channel centre
        if (std::fabs(centerOff) < 15000.0) {
            tw::TextColored(bad, ui_text::T("Channel is on the receiver's centre frequency."));
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("The SDR's own DC offset lands on the carrier: I/Q offset and carrier\n"
                                  "leakage then include the receiver. Tune the SDR so that the channel\n"
                                  "is at least ~100 kHz away from the centre."));
            }
        } else if (std::fabs(rxDcHz) < 90000.0) {
            tw::TextColored(warn, ui_text::T("Receiver DC at %+.0f kHz falls into the analysis span."), rxDcHz / 1000.0);
        }
        if (!r.valid) {
            tw::TextDisabled(ui_text::T("collecting samples ..."));
            return;
        }
        if (r.peakDbfs > -3.0) {
            tw::TextColored(bad, ui_text::T("Tap peak %.1f dBFS: overload risk, reduce RF gain."), r.peakDbfs);
        }

        drawTxaSpectrum(r, menuWidth, rxDcHz);
        tw::TextDisabled(ui_text::T("measured spectrum, ideal TETRA spectrum (thin), stored floor (grey), ACP windows (shaded)"));

        // Adjacent channel power table
        auto acpCell = [&](double v, double floorDb, float limit) {
            bool limited = v - floorDb < 3.0;
            ImVec4 c = limited ? tc::grey() : (v <= limit ? good : bad);
            tw::TextColored(c, "%6.1f%s", v, limited ? " *" : "");
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(limited ? "Within 3 dB of the measurement floor (%.1f dBc):\nthe true value may be lower (receiver limited)."
                                          : "Measurement floor %.1f dBc", floorDb);
            }
        };
        tw::Text(ui_text::T("Channel power:")); tw::SameTextColored(val, "%.1f dBFS", r.chanPowerDbfs);
        tw::SameTextDisabled("(%d avg)", r.averages);
        if (r.acpBursts > 0) {
            tw::Text("ACP:"); tw::SameTextColored(r.acpBursts >= 200 ? good : val, "TS 100 394-1 8.3, %d/200 bursts", r.acpBursts);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Average power through the TETRA filter in the adjacent channels during the\n"
                                  "useful part (SN0 .. SNmax) of normal downlink bursts with training sequence 1,\n"
                                  "over the last 200 bursts, relative to the power of the useful part at the\n"
                                  "symbol times (8.1). Spectrum values (all bursts): %.1f / %.1f dBc at -/+25 kHz."),
                                  r.acpSpecDbc[2], r.acpSpecDbc[3]);
            }
        }
        else { tw::Text("ACP:"); tw::SameTextColored(warn, "%s", ui_text::T("from the spectrum (no normal downlink bursts found)")); }
        if (ImGui::BeginTable(CONCAT("##_tetra_acp_", name), 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("ACP");
            ImGui::TableSetupColumn("lower dBc");
            ImGui::TableSetupColumn("upper dBc");
            ImGui::TableSetupColumn("limit");
            ImGui::TableSetupColumn("floor");
            ImGui::TableHeadersRow();
            const char* lbl[3] = { "±25 kHz", "±50 kHz", "±75 kHz" };
            for (int i = 0; i < 3; i++) {
                int lo = 2 - i, hi = 3 + i;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(lbl[i]);
                ImGui::TableSetColumnIndex(1); acpCell(r.acpDbc[lo], r.acpFloorDbc[lo], txaEffLimit(i));
                ImGui::TableSetColumnIndex(2); acpCell(r.acpDbc[hi], r.acpFloorDbc[hi], txaEffLimit(i));
                ImGui::TableSetColumnIndex(3); tw::Text("%.0f", txaEffLimit(i));
                ImGui::TableSetColumnIndex(4); tw::TextDisabled("%.0f", (std::max)(r.acpFloorDbc[lo], r.acpFloorDbc[hi]));
            }
            ImGui::EndTable();
        }
        {
            // TS 100 394-1 B.1.2.3: the floor of the measuring set-up must be 10 dB below the
            // limit (-70 / -80 / -80 dBc for -60 / -70 / -70 dBc); otherwise no check per the standard
            bool floorHigh = false;
            for (int i = 0; i < 3; i++) {
                if ((std::max)(r.acpFloorDbc[2 - i], r.acpFloorDbc[3 + i]) > txaEffLimit(i) - 10.0f) { floorHigh = true; }
            }
            if (floorHigh) {
                tw::TextColored(warn, "%s", ui_text::T("Measurement floor too high: no check per the standard"));
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(ui_text::T("TS 100 394-1 B.1.2.3: the floor of the measuring set-up must be at least\n"
                                      "10 dB below the limit. Values marked * are the receiver, not the transmitter.\n"
                                      "Stronger signal at the SDR (less attenuation, more gain) without overload."));
                }
            }
        }
        if (ImGui::TreeNode(CONCAT("ACP limits##_tetra_acplim_", name))) {
            bool ch = false;
            ImGui::SetNextItemWidth(menuWidth * 0.3f); ch |= ImGui::InputFloat(CONCAT("25 kHz##_tetra_l25_", name), &txaLimit[0], 0, 0, "%.0f dBc");
            ImGui::SetNextItemWidth(menuWidth * 0.3f); ch |= ImGui::InputFloat(CONCAT("50 kHz##_tetra_l50_", name), &txaLimit[1], 0, 0, "%.0f dBc");
            ImGui::SetNextItemWidth(menuWidth * 0.3f); ch |= ImGui::InputFloat(CONCAT("75 kHz##_tetra_l75_", name), &txaLimit[2], 0, 0, "%.0f dBc");
            // presets: TS 100 394-1 7.1.3.2, tables 7.1 to 7.3 (normal test conditions)
            tw::Text("Preset:");
            if (tw::SameSmallButton(CONCAT("BS / MS class 1-3##_tetra_lp1_", name))) { txaLimit[0] = -60.0f; txaLimit[1] = -70.0f; txaLimit[2] = -70.0f; ch = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Table 7.2 (below 700 MHz): -60 / -70 / -70 dBc")); }
            if (tw::SameSmallButton(CONCAT("MS class 4/4L##_tetra_lp2_", name))) { txaLimit[0] = -55.0f; txaLimit[1] = -70.0f; txaLimit[2] = -70.0f; ch = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Table 7.1 (below 700 MHz): -55 / -70 / -70 dBc")); }
            if (tw::SameSmallButton(CONCAT("> 700 MHz##_tetra_lp3_", name))) { txaLimit[0] = -55.0f; txaLimit[1] = -65.0f; txaLimit[2] = -65.0f; ch = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Table 7.3: -55 / -65 / -65 dBc (BS classes 4 and above, MS classes 2 to 4L)")); }
            if (tw::SameSmallButton(CONCAT("> 700 MHz, BS 1-3 / MS 1, 1L##_tetra_lp4_", name))) { txaLimit[0] = -55.0f; txaLimit[1] = -65.0f; txaLimit[2] = -70.0f; ch = true; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Table 7.3 with note 1: -55 / -65 / -70 dBc")); }
            ch |= toggle(CONCAT("Transmit power known##_tetra_txapk_", name), &txaPowerKnown);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("TS 100 394-1 7.1.3.2: no requirement below -36 dBm. The limit becomes\n"
                                  "max(limit, -36 dBm - transmit power), e.g. -66 dBc for 1 W (30 dBm).\n"
                                  "Over the air the received level says nothing about the transmit power."));
            }
            if (txaPowerKnown) {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(menuWidth * 0.25f);
                if (ImGui::InputFloat(CONCAT("dBm##_tetra_txapw_", name), &txaPowerDbm, 1.0f, 3.0f, "%.1f")) { txaPowerDbm = std::clamp(txaPowerDbm, -20.0f, 60.0f); ch = true; }
            }
            if (ch) { saveTxaConfig(); }
            tw::TextDisabled(ui_text::T("TS 100 394-1 7.1.3 / 8.3: average power through the TETRA filter (RRC 0.35)\n"
                             "at +-25 / 50 / 75 kHz during the useful part of normal downlink bursts with\n"
                             "training sequence 1, 200 bursts, relative to the power of the useful part.\n"
                             "Without such bursts (e.g. uplink) the values come from the spectrum.\n"
                             "Own floor of the test system must be below -70 / -80 / -80 dBc (B.1.2.3)."));
            ImGui::TreePop();
        }

        // Bandwidth and spectral shape
        tw::Text("Occupied BW (99%%):"); tw::SameTextColored(std::fabs(r.obwHz - r.obwIdealHz) < 1500.0 ? good : warn, "%.2f kHz", r.obwHz / 1000.0);
        tw::SameTextDisabled("(ideal %.2f)", r.obwIdealHz / 1000.0);
        tw::Text("-26 dB bandwidth:"); tw::SameTextColored(std::fabs(r.bw26Hz - r.bw26IdealHz) < 2000.0 ? good : warn, "%.2f kHz", r.bw26Hz / 1000.0);
        tw::SameTextDisabled("(ideal %.2f)", r.bw26IdealHz / 1000.0);
        tw::Text("Shoulders (13.5-20 kHz):"); tw::SameNext();
        {
            auto shCol = [&](double v) { return (v - r.shoulderFloorDb < 3.0) ? tc::grey() : (v <= -45.0 ? good : (v <= -35.0 ? warn : bad)); };
            tw::TextColored(shCol(r.shoulderLoDb), "%.1f", r.shoulderLoDb); tw::SameText("/"); tw::SameTextColored(shCol(r.shoulderHiDb), "%.1f dB", r.shoulderHiDb);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip(ui_text::T("Spectral density just outside the TETRA spectrum, relative to the in-band density.\n"
                                  "An ideal transmitter has nothing there. Raised shoulders = spectral regrowth from\n"
                                  "non-linearity (PA compression, DAC clipping, too high digital level).\n"
                                  "Floor here: %.1f dB. Different lower/upper values point to I/Q imbalance or IMD asymmetry."),
                                  r.shoulderFloorDb);
            }
        }
        tw::Text(ui_text::T("Edge slope (-6..-30 dB):")); tw::SameNext();
        if (r.slopeLoDbPerKHz > 0 && r.slopeHiDbPerKHz > 0) {
            tw::TextColored(val, "%.1f / %.1f dB/kHz", r.slopeLoDbPerKHz, r.slopeHiDbPerKHz);
            tw::SameTextDisabled("(ideal %.1f)", r.slopeIdealDbPerKHz);
        } else {
            tw::TextDisabled(ui_text::T("-- (not enough dynamic range)"));
        }

        // Carrier leakage / DC: spectral line and constellation
        tw::Text(ui_text::T("Carrier line (spectrum):")); tw::SameNext();
        if (r.carrierLeakBelow) { tw::TextColored(good, "< %.1f dBc", r.carrierLeakDbc); }
        else { tw::TextColored(r.carrierLeakDbc <= -30.0 ? good : (r.carrierLeakDbc <= -20.0 ? warn : bad), "%.1f dBc", r.carrierLeakDbc); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("Unmodulated line at the carrier (transmitter LO leakage), found with a 3.8 Hz\n"
                              "resolution FFT. Detection limit about -35 dBc; the constellation value below\n"
                              "is far more sensitive."));
        }
        tw::Text(ui_text::T("I/Q offset (constellation):")); tw::SameNext();
        if (m.valid && m.symSync) {
            tw::TextColored(m.iqOffsetDb <= -30.0f ? good : (m.iqOffsetDb <= -20.0f ? warn : bad), "%.1f dB", m.iqOffsetDb);
        } else { tw::TextDisabled("--"); }
        // diagnosis: where does a strong carrier component come from?
        if (m.valid && m.symSync && m.iqOffsetDb > -30.0f) {
            if (std::fabs(rxDcHz) < 15000.0) {
                ImGui::TextColored(warn, "%s", "Cause unclear: the receiver DC is inside the channel (see above).");
            }
            else if (!r.carrierLeakBelow && std::fabs(r.carrierLeakDbc - m.iqOffsetDb) <= 4.0) {
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + menuWidth);
                ImGui::TextColored(m.iqOffsetDb > -20.0f ? bad : warn,
                    "Carrier leakage of the transmitter: spectrum and constellation agree (%.1f / %.1f dB) and the receiver DC is %+.0f kHz away. Check the TX LO / DC calibration.",
                    r.carrierLeakDbc, m.iqOffsetDb, rxDcHz / 1000.0);
                ImGui::PopTextWrapPos();
            }
            else if (!r.carrierLeakBelow) {
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + menuWidth);
                ImGui::TextColored(warn, "%s", "Carrier component: spectrum and constellation disagree. Check the level (overload?) and measure again.");
                ImGui::PopTextWrapPos();
            }
        }
        tw::Text(ui_text::T("Noise density:")); tw::SameTextDisabled(ui_text::T("%.1f dBFS/bin, in-band %.1f dBFS/bin"), r.noiseDensityDb, r.inbandDensityDb);
    }

    // ---------------- Trends, timeslots, further carriers, bursts (v0.18) ----------------

    double mainVfoFreq() { return vfo ? gui::waterfall.getCenterFrequency() + vfo->getOffset() : 0.0; }

    // neighbour cells announced by the network (label, DL frequency)
    std::vector<std::pair<std::string, double>> neighbourCarriers() {
        std::vector<std::pair<std::string, double>> out;
        if (decoder_mode != 0) { return out; }
        const struct tetra_display_state* d = osmotetradecoder.getDisplay();
        if (!d) { return out; }
        for (int i = 0; i < d->n_neigh && i < 16; i++) {
            const auto& n = d->neigh[i];
            int band = n.has_ext ? n.band : d->freq_band;
            int off = n.has_ext ? n.offset : d->freq_offset;
            double f = (double)tetra_dl_carrier_hz((uint8_t)band, (uint16_t)n.main_carrier, (uint8_t)off);
            if (f > 1e6) { out.push_back({ "Cell " + std::to_string(n.cell_id), f }); }
        }
        return out;
    }

    void saveCarriers() {
        config.acquire();
        json arr = json::array();
        for (int i = 0; i < carrierMon.count(); i++) {
            json c;
            c["label"] = carrierMon.at(i).label;
            c["freq"] = carrierMon.at(i).freqHz;
            arr.push_back(c);
        }
        config.conf[name]["carriers"] = arr;
        config.release(true);
    }

    void saveBurstConfig() {
        config.acquire();
        json& b = config.conf[name]["burst"];
        b["run"] = burstRun;
        b["source"] = burstSt.source;
        b["mhz"] = burstSt.manualMHz;
        b["avg"] = burstSt.averages;
        b["ripple"] = burstSt.maskRippleDb;
        b["off"] = burstSt.maskOffDbc;
        b["ramp"] = burstSt.maskRampSym;
        b["stdMask"] = burstSt.stdMask;
        b["station"] = burstSt.station;
        b["msClass4"] = burstSt.msClass4;
        b["msPowerKnown"] = burstSt.msPowerKnown;
        b["msPowerDbm"] = burstSt.msPowerDbm;
        b.erase("timing");       // removed option (burst timing vs. the downlink)
        b.erase("ulOnlyV222");
        b["linStepDb"] = burstSt.linStepDb;
        b["transients"] = burstSt.transients;
        b["overloadCheck"] = burstSt.overloadCheck;
        b["floorSpan"] = burstSt.floorSpan;
        b["page"] = burstSt.page;
        config.release(true);
    }

    void saveTrendConfig() {
        config.acquire();
        config.conf[name]["trendSpan"] = trendView.spanIdx;
        json arr = json::array();
        for (int i = 0; i < TetraTrendView::P_COUNT; i++) { arr.push_back(trendView.show[i]); }
        config.conf[name]["trendShow"] = arr;
        config.release(true);
    }

    // every GUI frame
    static double nz(float v) { return std::isnan(v) ? -999.0 : (double)v; }   // JSON has no NaN

    void extraLoops() {
        // the user retuned (SDR centre or VFO moved, not an AFC step): the carrier loops of
        // the demodulator start again from 0 Hz. Otherwise the FLL keeps the offset it
        // wandered to on the old frequency (on noise up to its limit of +-18 kHz) and has
        // to pull in from there on the new carrier, which can end in a lock kHz off the carrier
        if (vfo) {
            double c = gui::waterfall.getCenterFrequency(), o = vfo->getOffset();
            bool afcStep = afcAnchorValid && std::fabs(o - afcLastSet) <= 1.0;
            if (std::fabs(c - tunedCenter) > 0.5 || (std::fabs(o - tunedOffset) > 0.5 && !afcStep)) {
                if (tunedCenter != 0.0 && enabled) { mainDemodulator.reset(); }
            }
            tunedCenter = c;
            tunedOffset = o;
        }
        if (reportReq.exchange(false)) {
            std::string r = makeReport();
            std::lock_guard<std::mutex> lck(reportMtx);
            reportResult = r;
        }
        double pc = pendingCarrierHz.exchange(0.0);
        if (pc > 1e6) { carrierMon.add("", pc); }
        carrierMon.update(enabled && vfo != nullptr);
        bandMon.loop(enabled && vfo != nullptr);
        if (carrierMon.takeChanged()) { saveCarriers(); }
        double f = 0.0;
        if (burstSt.source == 0) { f = (double)meas.get().ulFreq; }
        else if (burstSt.source == 1) { f = burstSt.manualMHz * 1e6; }
        else { f = mainVfoFreq(); }
        burstAn.setKnownCarrier(burstSt.source == 2 && osmotetradecoder.getRxState() == 2);
        // overload check: downlink tap on the TETRA VFO (not when the bursts are measured there)
        double dlTap = (burstSt.overloadCheck && burstSt.source != 2) ? mainVfoFreq() : 0.0;
        {
            // modulation accuracy of mobile station bursts: cell from the decoder (scrambling
            // code), sample clock of the SDR from the downlink modulation accuracy if measured
            TetraMeasSnapshot cm = meas.get();
            double ppm = vemRun ? vemAn.get().clockPpm : NAN;
            double sps = std::isfinite(ppm) ? etsi_vem::SPS * (1.0 + ppm * 1e-6) : 0.0;
            burstAn.setUlVem(burstSt.station == 0, (uint16_t)cm.mcc, (uint16_t)cm.mnc, (uint8_t)cm.cc, sps);
            // uplink values for the CSV log
            TetraUlLog ul;
            if (burstRun && burstAn.isRunning()) {
                const TetraBurstResult br = burstAn.get();
                const TetraBurstResult::UlVem& u = br.ulVem;
                if (u.on && u.n > 0) {
                    ul.valid = true;
                    ul.acpN = br.acpN;
                    for (int i = 0; i < 4; i++) { ul.acpDbc[i] = br.acpDbc[i]; }
                    ul.n = u.n; ul.chkN = u.chk.n; ul.decN = u.dec.n; ul.othN = u.oth.n;
                    ul.chkRmsMax = u.chk.rmsMax; ul.chkPeak = u.chk.peakMax; ul.chkC0Max = u.chk.c0Max; ul.decRmsMax = u.dec.rmsMax;
                    ul.freqMean = u.freqMean; ul.freqMaxAbs = u.freqMaxAbs;
                    if (cm.absErrValid && cm.dlFreq > 0 && f > 1e6) { ul.msVsBs = u.freqMean - cm.absErrHz * f / (double)cm.dlFreq; }
                }
            }
            meas.setUlLog(ul);
        }
        burstAn.loop(enabled && burstRun, f, dlTap);
        clockCal.loop(enabled && vfo != nullptr && decoder_mode == 0, meas.get());
        chanAn.loop(enabled && mpRun && vfo != nullptr, mainVfoFreq());
        {
            TetraMeasSnapshot vm = meas.get();
            // nominal frequency only when the SYSINFO belongs to this carrier (absErrValid)
            vemAn.loop(enabled && vemRun && vfo != nullptr && decoder_mode == 0, mainVfoFreq(), (uint16_t)vm.mcc, (uint16_t)vm.mnc, (uint8_t)vm.cc,
                       vm.absErrValid && vm.dlFreq > 0 ? (double)vm.dlFreq : 0.0);
        }
        // direct mode receiver: on with "DMO" and "Auto", off with "TMO only". With "Auto"
        // it stays subscribed and only pauses while the decoder has been locked to a cell
        // for 3 s (a cell transmits continuously on the VFO frequency, a DM channel then
        // cannot be there): starting and stopping it adds and removes a VFO of the SDR++
        // signal chain, which must not follow every change of the decoder lock
        {
            double t = ImGui::GetTime();
            bool locked = osmotetradecoder.getRxState() == 2;
            if (!locked) { dmoUnlockedT = t; }
            dmoRx.setPaused(dmoMode == 0 && locked && t - dmoUnlockedT > 3.0);
        }
        dmoRx.loop(enabled && vfo != nullptr && decoder_mode == 0 && dmoMode != 1 && radioStd == 0, mainVfoFreq());
        m17Rx.loop(enabled && vfo != nullptr && opM17(), mainVfoFreq());
        fmRx.loop(enabled && vfo != nullptr && opFm(), mainVfoFreq());
        dmrRx.loop(enabled && vfo != nullptr && opDmr(), mainVfoFreq());
        ysfRx.loop(enabled && vfo != nullptr && opYsf(), mainVfoFreq());
        p25Rx.loop(enabled && vfo != nullptr && opP25(), mainVfoFreq());
        nxdnRx.loop(enabled && vfo != nullptr && opNxdn(), mainVfoFreq());
        alarmLoop();
        {
            // summary for the automation channel (read from another thread)
            std::string st = burstAn.status;
            for (auto& ch : st) { if (ch == '"' || ch == '\\') { ch = '\''; } }
            int run = 0, syn = 0;
            for (int i = 0; i < carrierMon.count(); i++) {
                if (carrierMon.at(i).valid) { run++; }
                if (carrierMon.at(i).valid && carrierMon.at(i).sync) { syn++; }
            }
            std::lock_guard<std::mutex> lck(dbgMtx);
            burstStatus = st;
            dbgCarr[0] = carrierMon.count(); dbgCarr[1] = run; dbgCarr[2] = syn;
            dbgAlarmTotal = alarms.total();
            dbgAlarmActive = alarms.any();
        }
    }

    void drawTrends(float width) {
        if (trendView.fileMode) {
            tw::Text("Log:");
            tw::SameTextColored(tc::val(), "%s", trendView.fileName.c_str());
            if (tw::SameSmallButton(CONCAT("Back to live##_tetra_trlive_", name))) {
                trendView.fileMode = false;
                trendView.filePts.clear();
                trendView.invalidate();
            }
        }
        std::string reqPath;
        int tabReq = -1;
        {
            std::lock_guard<std::mutex> lck(trendReqMtx);
            reqPath.swap(trendLoadReq);
            tabReq = trendTabReq;
            trendTabReq = -1;
        }
        // instrument view: softkey "Open log..." opens the dialog, no path field
        bool fileChanged;
        if (instUi) { fileChanged = trendFile.pollChanged(); }
        else {
            tw::Text("Open a CSV log:");
            fileChanged = trendFile.render("##_tetra_trfile_" + name);
        }
        if (fileChanged || !reqPath.empty()) {
            std::string path = reqPath.empty() ? trendFile.expandString(trendFile.path) : reqPath;
            if (!reqPath.empty() || trendFile.pathIsValid()) {
                std::vector<TetraTrendPoint> pts;
                if (TetraTrendStore::loadCsv(path, pts, trendFileError)) {
                    trendView.filePts = std::move(pts);
                    trendView.fileMode = true;
                    trendView.fileName = std::filesystem::path(path).filename().string();
                    trendView.spanIdx = TetraTrendView::SPAN_N - 1;   // whole log
                    trendView.invalidate();
                    trendFileError.clear();
                }
            }
        }
        if (!trendFileError.empty()) { tw::TextColored(tc::bad(), "%s", trendFileError.c_str()); }
        if (tw::Segmented(CONCAT("_tetra_trspan_", name), &trendView.spanIdx, TetraTrendView::spanNames())) { trendView.invalidate(); saveTrendConfig(); }
        {
            static const char* labels[TetraTrendView::P_COUNT] = { "Level", "MER", "CRC errors", "Carrier offset", "Timeslots", "Bursts/s" };
            std::string ids[TetraTrendView::P_COUNT];
            tw::CheckRow row;
            for (int i = 0; i < TetraTrendView::P_COUNT; i++) {
                ids[i] = std::string(labels[i]) + "##_tetra_trp" + std::to_string(i) + "_" + name;
                row.add(ids[i].c_str(), &trendView.show[i]);
            }
            if (row.draw("Show:") >= 0) { trendView.invalidate(); saveTrendConfig(); }
        }
        if (ImGui::BeginTabBar(CONCAT("##_tetra_trtabs_", name))) {
            if (ImGui::BeginTabItem(CONCAT("Over time##_tetra_trt0_", name), nullptr, tabReq == 0 ? ImGuiTabItemFlags_SetSelected : 0)) {
                // instrument view: the panels fill the main view; below 50 px per panel
                // the note and the timeslot table below are left out instead
                bool showTs = !trendView.fileMode;
                if (instUi) {
                    const float k = style::uiScale;
                    float nh = trendView.nominalH();
                    float minP = (nh - 18.0f * k) * (50.0f / 78.0f) + 18.0f * k;
                    float rest = mainFlexRest[IV_TREND];
                    float restNoTs = rest - (trTsShown ? trTsH : 0.0f);
                    if (showTs && rest > 0.0f && trTsH > 0.0f) { showTs = mainFlexAvail - restNoTs - trTsH >= minP; }
                    trendView.fitH = mainFlex(minP, nh, 3.0f);
                }
                trendView.draw("##_tetra_trplot_" + name, width, meas.trend(), constView.pal);
                if (showTs) {
                    float y0 = ImGui::GetCursorPosY();
                    tw::TextDisabled(ui_text::T("Last 24 h kept in memory; longer: Start CSV log (Measurements)\nand open the file here later."));
                    drawTimeslotTable(width);
                    trTsH = ImGui::GetCursorPosY() - y0;
                }
                trTsShown = showTs;
                ImGui::EndTabItem();
            }
            bool evalTab = false;
            if (ImGui::BeginTabItem(CONCAT("Frequency stability##_tetra_trt1_", name), nullptr, tabReq == 1 ? ImGuiTabItemFlags_SetSelected : 0)) {
                evalTab = true;
                updateEval();
                evalView.drawStability(name, width, constView.pal);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem(CONCAT("Level vs. quality##_tetra_trt2_", name), nullptr, tabReq == 2 ? ImGuiTabItemFlags_SetSelected : 0)) {
                evalTab = true;
                updateEval();
                bool ch = false;
                evalView.drawQuality(name, width, constView.pal, ch);
                if (ch) {
                    config.acquire();
                    config.conf[name]["crcLimit"] = evalView.crcLimit;
                    config.release(true);
                }
                ImGui::EndTabItem();
            }
            (void)evalTab;
            ImGui::EndTabBar();
        }
    }

    void updateEval() {
        if (trendView.fileMode) { evalView.update(trendView.filePts, evalFile != trendView.fileName); evalFile = trendView.fileName; }
        else {
            if (!evalFile.empty()) { evalFile.clear(); evalView.update(meas.trend().copy(0), true); }
            else { evalView.update(meas.trend().copy(0), false); }
        }
    }

    void drawTimeslotTable(float width) {
        if (decoder_mode != 0) { return; }
        TetraMeasSnapshot m = meas.get();
        if (!m.valid) { return; }
        tw::Text(ui_text::T("Timeslot occupancy since reset"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("From the ACCESS-ASSIGN PDU (AACH) of every downlink burst, frames 1-17\n"
                              "(frame 18 is always control). 'Reset totals' under Measurements\n"
                              "starts the statistics again."));
        }
        ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX;
        float th = ImGui::GetTextLineHeightWithSpacing() * 6.4f;
        if (!ImGui::BeginTable(CONCAT("##_tetra_tstab_", name), 7, tf, ImVec2(width, th))) { return; }
        tw::CellScope cells;
        ImGui::TableSetupScrollFreeze(1, 1);
        ImGui::TableSetupColumn("TS");
        ImGui::TableSetupColumn("Traffic");
        ImGui::TableSetupColumn("Assigned");
        ImGui::TableSetupColumn("Common");
        ImGui::TableSetupColumn("Free");
        ImGui::TableSetupColumn("UL traffic");
        ImGui::TableSetupColumn("Now");
        ImGui::TableHeadersRow();
        static const char* catName[4] = { "free", "assigned ctrl", "common ctrl", "traffic" };
        ImVec4 val = tc::val();
        for (int t = 0; t < 4; t++) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::Text("TS%d", t + 1);
            uint32_t n = 0, nu = 0;
            for (int c = 0; c < 4; c++) { n += m.dlUseTotal[t][c]; }
            for (int c = 0; c < 3; c++) { nu += m.ulUseTotal[t][c]; }
            if (n == 0) {
                ImGui::TableSetColumnIndex(1);
                ImGui::TextDisabled("--");
                continue;
            }
            int colOf[4] = { 4, 2, 3, 1 };
            for (int c = 0; c < 4; c++) {
                ImGui::TableSetColumnIndex(colOf[c]);
                ImGui::TextColored(c == 3 ? val : tc::lgrey(), "%.1f %%", 100.0 * m.dlUseTotal[t][c] / n);
            }
            ImGui::TableSetColumnIndex(5);
            if (nu) { ImGui::TextColored(tc::lgrey(), "%.1f %%", 100.0 * m.ulUseTotal[t][2] / nu); } else { ImGui::TextDisabled("--"); }
            ImGui::TableSetColumnIndex(6);
            int best = -1;
            uint32_t bn = 0;
            for (int c = 0; c < 4; c++) { if (m.dlUse[t][c] > bn) { bn = m.dlUse[t][c]; best = c; } }
            if (best >= 0) { ImGui::TextColored(best == 3 ? tc::good() : tc::lgrey(), "%s", catName[best]); } else { ImGui::TextDisabled("--"); }
        }
        ImGui::EndTable();
    }

    void drawCarriers(float width) {
        TetraMeasSnapshot m = meas.get();
        bool ok = m.valid;
        carrierMon.draw(name, width, constView.pal, mainVfoFreq(), ok ? m.levelDbfs : NAN, ok ? m.merDb : NAN,
                        ok && m.symSync, levelCalEff, neighbourCarriers());
        if (carrierMon.takeChanged()) { saveCarriers(); }
    }

    void drawBursts(float width) {
        TetraMeasSnapshot m = meas.get();
        bool run = burstRun;
        SourceGainInterface* g = findGainInterface();
        bool gainHeld = !autoGain || (gainHolding && !gainFollowNow()) || !(g && g->gainControllable());
        TetraBurstFreqRef fref;
        fref.freqRef = freqRef;
        fref.dlValid = m.absErrValid;
        fref.dlErrHz = m.absErrHz;
        fref.dlFreqHz = (double)m.dlFreq;
        if (burstAn.draw(name, width, constView.pal, burstSt, (double)m.ulFreq, mainVfoFreq(), levelCalEff, gainHeld, run, instUi, fref)) {
            burstRun = run;
            saveBurstConfig();
        }
        burstRun = run;
    }

    // ---- alarms (once per measurement second) ----
    void alarmLoop() {
        TetraMeasSnapshot m = meas.get();
        if (!m.valid || m.timestamp == lastAlarmT) { return; }
        lastAlarmT = m.timestamp;
        TetraAlarms::Input in;
        in.valid = enabled;
        in.level = m.levelDbfs + m.levelCalDb;
        if (m.rxState == 2 && m.symSync) { in.mer = m.merDb; }
        double ok = 0, fail = 0;
        for (int i = 0; i < 4; i++) { ok += m.crcOk[i]; fail += m.crcFail[i]; }
        if (ok + fail > 0) { in.crcFail = (float)(100.0 * fail / (ok + fail)); }
        in.lockLost = decoder_mode == 0 && (m.rxState != 2 || m.syncLost > 0);
        if (burstRun && burstAn.isRunning()) {
            TetraBurstResult br = burstAn.get();
            if (!std::isnan(br.gapDbfs)) { in.ulNoise = br.gapDbfs + m.levelCalDb; }
        }
        if (m.resyncSlip > slipLast) { lossThisSecond = true; }
        slipLast = m.resyncSlip;
        in.dataLoss = lossThisSecond;
        lossThisSecond = false;
        bool raised = false;
        auto ev = alarms.evaluate(alarmSt, in, raised);
        for (auto& e : ev) { meas.addEvent(e); }
        if (raised && alarmSt.autoLog && !meas.isLogging() && logFolder.pathIsValid()) {
            std::string err;
            if (meas.startLog(logFolder.expandString(logFolder.path), err)) { meas.addEvent("CSV log started by alarm"); }
        }
    }

    void saveAlarmConfig() {
        config.acquire();
        json& a = config.conf[name]["alarms"];
        a["enabled"] = alarmSt.enabled; a["levelOn"] = alarmSt.levelOn; a["levelBelow"] = alarmSt.levelBelow;
        a["merOn"] = alarmSt.merOn; a["merBelow"] = alarmSt.merBelow; a["crcOn"] = alarmSt.crcOn; a["crcAbove"] = alarmSt.crcAbove;
        a["syncOn"] = alarmSt.syncOn; a["ulOn"] = alarmSt.ulOn; a["ulAbove"] = alarmSt.ulAbove;
        a["holdS"] = alarmSt.holdS; a["beep"] = alarmSt.beep; a["autoLog"] = alarmSt.autoLog; a["lossOn"] = alarmSt.lossOn;
        config.release(true);
    }

    void saveMpConfig() {
        config.acquire();
        json& mp = config.conf[name]["mp"];
        mp["run"] = mpRun;
        mp["mem"] = mpMem;
        mp["detached"] = mpDetached;
        config.release(true);
    }

    // channel raster: dashed boundaries of the TETRA channel and its neighbours
    // (+-12.5 kHz, +-37.5 kHz) in the spectrum
    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        if (!_this->enabled || !_this->chanRaster || !_this->vfo) { return; }
        if (args.freqToPixelRatio * 25000.0 < 8.0) { return; }   // zoomed out too far
        double fc = _this->mainVfoFreq();
        ImDrawList* dl = args.window->DrawList;
        ImVec4 tc4 = ImGui::GetStyleColorVec4(ImGuiCol_Text);
        tc4.w *= 0.45f;
        ImU32 col = ImGui::ColorConvertFloat4ToU32(tc4);
        float dash = 4.0f * style::uiScale;
        for (int k = -3; k <= 3; k += 2) {
            double f = fc + k * 12500.0;
            if (f < args.lowFreq || f > args.highFreq) { continue; }
            float x = (float)std::round(args.min.x + (f - args.lowFreq) * args.freqToPixelRatio) + 0.5f;
            for (float y = args.min.y; y < args.max.y; y += 2.0f * dash) {
                dl->AddLine(ImVec2(x, y), ImVec2(x, (std::min)(y + dash, args.max.y)), col, 1.0f);
            }
        }
    }

    // modulation accuracy per TS 100 394-1 10.1.3 (own measurement path)
    void drawVem(float width) {
        if (decoder_mode != 0) { return; }
        ImGui::Separator();
        bool run = vemRun;
        SourceGainInterface* g = findGainInterface();
        bool gainHeld = !autoGain || (gainHolding && !gainFollowNow()) || !(g && g->gainControllable());
        if (vemAn.draw(name, width, run, gainHeld, freqRef)) {
            vemRun = run;
            config.acquire();
            config.conf[name]["vemRun"] = vemRun;
            config.release(true);
        }
    }

    // ---------------- audio quality (view "Audio quality", settings page 14) ----------------
    static void voiceTap(void* ctx, const int16_t* pcm, int count, const int16_t* bfi) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        _this->aqLive.onSlot(pcm, count, bfi, _this->osmotetradecoder.getVoiceTn());
    }
    void loadAqConfig() {
        if (!config.conf[name].contains("audioQuality") || !config.conf[name]["audioQuality"].is_object()) { return; }
        json& a = config.conf[name]["audioQuality"];
        if (a.contains("enabled")) { aqLive.setEnabled(a["enabled"]); }
        if (a.contains("recommend")) { aqRecommend = a["recommend"]; }
        if (a.contains("csv")) { aqCsv = a["csv"]; }
        if (a.contains("devices") && a["devices"].is_array()) {
            for (auto& e : a["devices"]) {
                if (e.contains("issi") && e.contains("type") && e["type"].is_string()) { aqLive.deviceOf[(uint32_t)e["issi"]] = e["type"].get<std::string>(); }
            }
        }
        aqCals.clear();
        if (a.contains("calibrations") && a["calibrations"].is_array()) {
            for (auto& e : a["calibrations"]) {
                audio_quality::Calibration c;
                if (aqCalFromJson(e, c)) { aqCals.push_back(c); }
            }
        }
    }
    void saveAqConfig() {
        config.acquire();
        json& a = config.conf[name]["audioQuality"];
        a = json::object();
        a["enabled"] = aqLive.enabled();
        a["recommend"] = aqRecommend;
        a["csv"] = aqCsv;
        json arr = json::array();
        for (auto& d : aqLive.deviceOf) {
            if (d.second.empty()) { continue; }
            json j; j["issi"] = d.first; j["type"] = d.second; arr.push_back(j);
        }
        a["devices"] = arr;
        json cals = json::array();
        for (const auto& c : aqCals) { cals.push_back(aqCalJson(c)); }
        a["calibrations"] = cals;
        config.release(true);
    }
    // DMO transmitter measurements: one line per measured DM burst in <log>_dmo.csv
    // while the CSV log runs (GUI thread, every frame)
    void dmoCsvLoop() {
        bool want = meas.isLogging() && dmoRx.isRunning();
        std::vector<TetraDmoReceiver::BurstRow> rows = dmoRx.takeRows(want);
        if (!want || rows.empty()) { return; }
        std::string lp = meas.getLogPath();
        if (lp.size() <= 4) { return; }
        std::string path = lp.substr(0, lp.size() - 4) + "_dmo.csv";
        FILE* f = fopen(path.c_str(), "rb");
        bool fresh = f == nullptr;
        if (f) { fclose(f); }
        f = fopen(path.c_str(), "ab");
        if (!f) { return; }
        static const char* types[3] = { "DSB", "DNB1", "DNB2" };
        static const char* srcs[4] = { "", "crc", "partial", "decisions" };
        if (fresh) {
            fprintf(f, "time;ssi;burst;channel_hz;freq_error_hz;rms_ve_pct;peak_ve_pct;peak_symbol;residual_carrier_pct;ideal_symbols;"
                       "bit_errors;phase_adjust_deviation;snr_db;level_dbfs;peak_dbfs;overload;ve_judged;freq_ref;"
                       "acp_m75_dbc;acp_m50_dbc;acp_m25_dbc;acp_p25_dbc;acp_p50_dbc;acp_p75_dbc;master_ssi;df_master_hz;dt_master_sym\n");
        }
        static const char* refs[3] = { "internal", "external", "calibrated" };
        for (const TetraDmoReceiver::BurstRow& r : rows) {
            const dmo_vem::Meas& m = r.m;
            bool judged = m.ok && !m.overload && m.src == dmo_vem::SRC_CRC;   // vector error judged against 6.6.1.2
            if (m.ok) {
                // adjacent power of this burst (EN 300 396-2 6.4.3.2.1; the limits apply to the average over 200 bursts)
                std::string acp;
                for (int i = 0; i < 6; i++) {
                    char b[16] = "";
                    if (r.close.ok && r.close.ref > 0.0) { snprintf(b, sizeof(b), "%.1f", 10.0 * std::log10((std::max)(r.close.off[i], 1e-30) / r.close.ref)); }
                    acp += std::string(";") + b;
                }
                char sy[64] = ";;";
                if (r.masterSsi != 0) { snprintf(sy, sizeof(sy), "%u;%.1f;%.3f", r.masterSsi, r.dfMaster, r.dtMaster); }
                fprintf(f, "%s;%u;%s;%.0f;%.1f;%.2f;%.2f;%d;%.2f;%s;%d;%d;%.1f;%.1f;%.1f;%d;%d;%s%s;%s\n", isoLocalTime(r.wall).c_str(), r.ssi, types[std::clamp((int)m.type, 0, 2)],
                        r.channelHz, r.freqErr, 100.0 * m.fit.rmsVe, 100.0 * m.fit.peakVe, m.fit.peakSym + 1, 100.0 * m.fit.residualCarrier,
                        srcs[std::clamp((int)m.src, 0, 3)], m.bitErrors, m.paDeviations, m.snrDb, r.levelDb, r.peakDbfs, m.overload ? 1 : 0, judged ? 1 : 0,
                        refs[std::clamp(freqRef, 0, 2)], acp.c_str(), sy);
            }
            else {
                fprintf(f, "%s;%u;%s;%.0f;;;;;;;%d;;%.1f;%.1f;%.1f;%d;0;%s;;;;;;;;;\n", isoLocalTime(r.wall).c_str(), r.ssi, types[std::clamp((int)m.type, 0, 2)],
                        r.channelHz, m.bitErrors, m.snrDb, r.levelDb, r.peakDbfs, m.overload ? 1 : 0, refs[std::clamp(freqRef, 0, 2)]);
            }
        }
        fclose(f);
    }
    // GUI thread, every frame (after "Playing" was updated)
    void aqLoop(double t) {
        // DMO speech (no timeslot, 0) is only played unencrypted (DM-MAC), so it is clear
        bool clear = play.valid && (play.ts == 0 || subscribers.listenEncState(play.ts) == TetraSubscriberTable::LISTEN_CLEAR);
        std::string csv;
        if (aqCsv && meas.isLogging()) {
            std::string lp = meas.getLogPath();
            if (lp.size() > 4) { csv = lp.substr(0, lp.size() - 4) + "_audio_quality.csv"; }
        }
        aqLive.update(t, play.valid, play.ts, play.group, play.individual, play.talker, clear, csv);
        aqCalRequests();
        if (aqWiz.state == audio_quality::CalWizard::STEP) { aqWiz.onFinished(aqLive.finishedSeq(), aqLive.finishedTalker(), aqLive.finishedResult()); }
    }
    // a station as "ISSI call sign" or "ISSI" (call sign from the name lists)
    std::string issiText(uint32_t issi) {
        std::string call, info;
        describeSsi(issi, TetraSubscriber::KIND_INDIVIDUAL, call, info);
        return call.empty() ? std::to_string(issi) : std::to_string(issi) + " " + call;
    }
    std::string aqTalkerName(uint32_t issi) {
        if (!issi) { return ui_text::T("not signalled"); }
        return issiText(issi);
    }
    static const char* aqBasisText(int b) {
        switch (b) {
        case audio_quality::BASIS_MEASURED: return "measured";
        case audio_quality::BASIS_MANUAL: return "from the manual";
        case audio_quality::BASIS_FREE: return "entered freely, general hints only";
        default: return "general hints only";
        }
    }
    static ImVec4 aqDevColor(double dev) {
        if (std::isnan(dev)) { return tc::grey(); }
        double a = std::fabs(dev);
        return a <= audio_quality::TOLERANCE_DB ? tc::good() : (a <= 2.0 * audio_quality::TOLERANCE_DB ? tc::warn() : tc::bad());
    }
    static std::string aqFmt(double v, const char* fmt) {
        if (std::isnan(v)) { return "--"; }
        char b[48];
        snprintf(b, sizeof(b), fmt, v);
        return b;
    }
    // right-click menu of a talker (table row)
    void aqTalkerMenu(uint32_t issi) {
        tw::TextDisabled("%s %s", ui_text::T("Talker"), aqTalkerName(issi).c_str());
        if (issi) {
            std::string curType = aqLive.device(issi);
            if (ImGui::MenuItem(ui_text::T("Device type: general"), nullptr, curType.empty())) { aqLive.deviceOf.erase(issi); saveAqConfig(); }
            if (ImGui::BeginMenu(ui_text::T("Device type"))) {
                for (const auto& d : audio_quality::deviceTypes()) {
                    if (ImGui::MenuItem(d.name, nullptr, curType == d.name)) { aqLive.deviceOf[issi] = d.name; saveAqConfig(); }
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem(ui_text::T("Enter device type... (Settings)"))) { settingsOpen = true; settingsPage = 14; aqAddIssi = issi; }
            if (ImGui::MenuItem(ui_text::T("Listen to this one (top of the priority list)"))) { listenAddTop(issi, false); }
        }
        if (ImGui::MenuItem(ui_text::T("Reset the values of this talker"))) { aqLive.resetTalker(issi); }
    }

    static constexpr int AQ_MAX_TALKERS = 8;
    // ---------------- audio calibration (wizard in the view "Audio quality") ----------------
    static constexpr size_t AQ_MAX_CALS = 100;
    static std::string aqCalDate(time_t t) {
        if (!t) { return "--"; }
        struct tm lt;
        isoLocalTm(t, lt);
        char b[64];
        snprintf(b, sizeof(b), "%02d.%02d.%04d %02d:%02d", lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900, lt.tm_hour, lt.tm_min);
        return b;
    }
    // reference of the live diagnosis: the calibration marked as reference, otherwise the newest
    const audio_quality::Calibration* aqRefCal(uint32_t issi) const {
        const audio_quality::Calibration* best = nullptr;
        for (const auto& c : aqCals) {
            if (c.issi != issi || !c.level(audio_quality::CAL_NORMAL)) { continue; }
            if (c.ref) { return &c; }
            if (!best || c.at > best->at) { best = &c; }
        }
        return best;
    }
    static json aqResJson(const audio_quality::TxResult& r) {
        json j = json::object();
        auto put = [&](const char* k, double v) { if (!std::isnan(v)) { j[k] = v; } };
        put("dur", r.durationS); put("good", r.goodS); put("bad", r.badFramePct); put("speech", r.speechS);
        j["noSpeech"] = r.noSpeech; j["normative"] = r.levelNormative; j["floor"] = r.nearCodecFloor;
        put("dbov", r.levelDbov); put("dbm0", r.levelDbm0); put("dev", r.deviationDb); put("peak", r.peakDbov); put("crest", r.crestDb);
        put("noise", r.noiseDbov); put("snr", r.snrDb); put("digsil", r.digitalSilencePct);
        j["onsets"] = r.onsets; j["hard"] = r.hardOnsets;
        put("overshoot", r.onsetOvershootDb); put("rise", r.pauseRiseDb); put("spread", r.levelSpreadDb); put("plosives", r.plosivesPerMin);
        put("bass", r.bassDevDb); put("treble", r.trebleDevDb);
        json bd = json::array();
        for (double v : r.bandDevDb) { if (std::isnan(v)) { bd.push_back(nullptr); } else { bd.push_back(v); } }
        j["bands"] = bd;
        return j;
    }
    static audio_quality::TxResult aqResFromJson(const json& j) {
        audio_quality::TxResult r;
        auto get = [&](const char* k) { return (j.contains(k) && j[k].is_number()) ? j[k].get<double>() : NAN; };
        auto flag = [&](const char* k) { return j.contains(k) && j[k].is_boolean() && j[k].get<bool>(); };
        r.durationS = get("dur"); r.goodS = get("good"); r.badFramePct = get("bad"); r.speechS = get("speech");
        r.noSpeech = flag("noSpeech"); r.levelNormative = flag("normative"); r.nearCodecFloor = flag("floor");
        r.levelDbov = get("dbov"); r.levelDbm0 = get("dbm0"); r.deviationDb = get("dev"); r.peakDbov = get("peak"); r.crestDb = get("crest");
        r.noiseDbov = get("noise"); r.snrDb = get("snr"); r.digitalSilencePct = get("digsil");
        r.onsets = j.contains("onsets") && j["onsets"].is_number() ? j["onsets"].get<int>() : 0;
        r.hardOnsets = j.contains("hard") && j["hard"].is_number() ? j["hard"].get<int>() : 0;
        r.onsetOvershootDb = get("overshoot"); r.pauseRiseDb = get("rise"); r.levelSpreadDb = get("spread"); r.plosivesPerMin = get("plosives");
        r.bassDevDb = get("bass"); r.trebleDevDb = get("treble");
        for (int i = 0; i < audio_quality::TxResult::NBANDS; i++) {
            r.bandDevDb[i] = (j.contains("bands") && j["bands"].is_array() && i < (int)j["bands"].size() && j["bands"][i].is_number()) ? j["bands"][i].get<double>() : NAN;
        }
        return r;
    }
    static json aqCalJson(const audio_quality::Calibration& c) {
        json j;
        j["issi"] = c.issi; j["device"] = c.device; j["profile"] = c.profile; j["at"] = (int64_t)c.at; j["ref"] = c.ref;
        json st = json::array();
        for (int i = 0; i < audio_quality::CAL_STEPS; i++) {
            json s;
            s["done"] = c.s[i].done; s["skipped"] = c.s[i].skipped; s["at"] = (int64_t)c.s[i].at;
            if (c.s[i].done) { s["r"] = aqResJson(c.s[i].r); }
            st.push_back(s);
        }
        j["steps"] = st;
        return j;
    }
    static bool aqCalFromJson(const json& j, audio_quality::Calibration& c) {
        if (!j.is_object() || !j.contains("issi") || !j["issi"].is_number() || !j.contains("steps") || !j["steps"].is_array()) { return false; }
        c = audio_quality::Calibration();
        c.issi = j["issi"].get<uint32_t>();
        if (j.contains("device") && j["device"].is_string()) { c.device = j["device"].get<std::string>(); }
        if (j.contains("profile") && j["profile"].is_string()) { c.profile = j["profile"].get<std::string>(); }
        if (j.contains("at") && j["at"].is_number()) { c.at = (time_t)j["at"].get<int64_t>(); }
        c.ref = j.contains("ref") && j["ref"].is_boolean() && j["ref"].get<bool>();
        for (int i = 0; i < audio_quality::CAL_STEPS && i < (int)j["steps"].size(); i++) {
            const json& s = j["steps"][i];
            if (!s.is_object()) { continue; }
            c.s[i].done = s.contains("done") && s["done"].is_boolean() && s["done"].get<bool>() && s.contains("r");
            c.s[i].skipped = s.contains("skipped") && s["skipped"].is_boolean() && s["skipped"].get<bool>();
            if (s.contains("at") && s["at"].is_number()) { c.s[i].at = (time_t)s["at"].get<int64_t>(); }
            if (c.s[i].done) { c.s[i].r = aqResFromJson(s["r"]); }
        }
        return true;
    }

    void aqWizOpen() {
        aqWiz.open(std::string());
        aqWizSel = -1;
        instMode = IM_MEASURE;
        instView = IV_AUDIO;
        instPage = 0;
    }
    void aqWizStart() {
        // the rating must run: the wizard takes its transmissions
        if (!aqLive.enabled()) { aqLive.setEnabled(true); saveAqConfig(); }
        if (!aqWiz.autoIssi && aqWiz.cal.device.empty()) { aqWiz.cal.device = aqLive.device(aqWiz.issiEntered); }
        aqWiz.begin(aqLive.finishedSeq());
        aqWizSel = -1;
    }
    void aqWizSave() {
        audio_quality::Calibration c = aqWiz.cal;
        if (c.issi == 0) { return; }
        if (c.device.empty()) { c.device = aqLive.device(c.issi); }
        c.ref = true;
        for (auto& o : aqCals) { if (o.issi == c.issi) { o.ref = false; } }
        aqCals.push_back(c);
        while (aqCals.size() > AQ_MAX_CALS) { aqCals.erase(aqCals.begin()); }
        if (!c.device.empty()) { aqLive.deviceOf[c.issi] = c.device; }
        saveAqConfig();
        aqWiz.close();
    }
    void aqWizCsv() {
        using namespace audio_quality;
        const Calibration& c = aqWiz.cal;
        std::string dir = logFolder.expandString(logFolder.path);
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        struct tm lt;
        isoLocalTm(c.at ? c.at : time(nullptr), lt);
        char fn[96];
        snprintf(fn, sizeof(fn), "audio_calibration_%u_%04d-%02d-%02d_%02d-%02d-%02d.csv", c.issi, lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec);
        std::string path = (std::filesystem::path(dir) / fn).string();
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { meas.addEvent("Audio calibration: " + path); return; }
        std::string prof = c.profile;
        for (char& ch : prof) { if (ch == ';' || ch == '\n' || ch == '\r') { ch = ' '; } }
        fprintf(f, "step;profile;%s\n", Live::csvHeader().c_str());
        for (int i = 0; i < CAL_STEPS; i++) {
            if (!c.s[i].done) { continue; }
            fprintf(f, "%s;%s;%s\n", calStepInfo(i).csvName, prof.c_str(), Live::csvLine(c.s[i].at, 0, 0, c.issi, c.device, c.s[i].r).c_str());
        }
        fclose(f);
        setFileNotice("Calibration saved:", path);
    }
    // requests of "inst aqcal ..." (tests, screenshots), done in the GUI thread
    void aqCalRequests() {
        std::vector<std::string> rq;
        {
            std::lock_guard<std::mutex> lk(aqReqMtx);
            rq.swap(aqReqs);
        }
        for (const std::string& q : rq) {
            std::string k = q.substr(0, q.find(' '));
            std::string v = q.find(' ') == std::string::npos ? "" : q.substr(q.find(' ') + 1);
            if (k == "open") { aqWizOpen(); }
            else if (k == "issi") { aqWiz.autoIssi = v.empty() || v == "auto"; aqWiz.issiEntered = (uint32_t)atol(v.c_str()); }
            else if (k == "device") { aqWiz.cal.device = v; }
            else if (k == "profile") { aqWiz.cal.profile = v; }
            else if (k == "start") { aqWizStart(); }
            else if (k == "next") { aqWiz.next(); }
            else if (k == "skip") { aqWiz.skip(); }
            else if (k == "repeat") { aqWiz.repeat(); }
            else if (k == "sel") { aqWizSel = atoi(v.c_str()); }
            else if (k == "redo") { aqWiz.repeatFromResult(atoi(v.c_str())); aqWizSel = -1; }
            else if (k == "save") { aqWizSave(); }
            else if (k == "csv") { aqWizCsv(); }
            else if (k == "close") { aqWiz.close(); }
        }
    }
    std::string aqCalState() {
        char b[256];
        snprintf(b, sizeof(b), "{\"state\": %d, \"step\": %d, \"issi\": %u, \"valid\": %s, \"saved\": %zu, \"status\": \"", (int)aqWiz.state, aqWiz.step, aqWiz.cal.issi,
                 aqWiz.stepValid() ? "true" : "false", aqCals.size());
        std::string st = aqWiz.status;
        for (auto& c : st) { if (c == '"' || c == '\\' || (unsigned char)c < 0x20) { c = '_'; } }
        return std::string(b) + st + "\"}";
    }

    void aqWizSoftkeys() {
        using audio_quality::CalWizard;
        using audio_quality::CAL_STEPS;
        softGroup("CALIBRATION");
        switch (aqWiz.state) {
        case CalWizard::SETUP:
            ImGui::BeginDisabled(!aqWiz.autoIssi && aqWiz.issiEntered == 0);
            if (softkey("Start", "aqcstart", 1, nullptr, false)) { aqWizStart(); }
            ImGui::EndDisabled();
            softTip("Enter the ISSI or choose \"next talker\".");
            if (softkey("Cancel", "aqccancel")) { aqWiz.close(); }
            break;
        case CalWizard::STEP: {
            if (softkey("Cancel", "aqccancel")) { aqWiz.close(); }
            ImGui::BeginDisabled(!aqWiz.cal.s[aqWiz.step].done && aqWiz.status.empty());
            if (softkey("Repeat", "aqcrep")) { aqWiz.repeat(); }
            ImGui::EndDisabled();
            bool last = aqWiz.returnToResult || aqWiz.step == CAL_STEPS - 1;
            ImGui::BeginDisabled(!aqWiz.stepValid());
            if (softkey(last ? "Result" : "Next", "aqcnext", aqWiz.stepValid() ? 1 : 0, nullptr, false)) { aqWiz.next(); }
            ImGui::EndDisabled();
            softTip("Available once the step is valid.");
            if (softkey("Skip", "aqcskip")) { aqWiz.skip(); }
            break;
        }
        case CalWizard::RESULT:
            ImGui::BeginDisabled(aqWiz.cal.issi == 0);
            if (softkey("Save", "aqcsave", 1, nullptr, false)) { aqWizSave(); }
            ImGui::EndDisabled();
            if (softkey("Discard", "aqcdisc")) { aqWiz.close(); }
            ImGui::BeginDisabled(aqWizSel < 0);
            if (softkey("Repeat step", "aqcrstep")) { aqWiz.repeatFromResult(aqWizSel); aqWizSel = -1; }
            ImGui::EndDisabled();
            softTip("Click a step in the table first.");
            ImGui::BeginDisabled(aqWiz.cal.issi == 0);
            if (softkey("Save CSV", "aqccsv")) { aqWizCsv(); }
            ImGui::EndDisabled();
            break;
        default: break;
        }
    }

    static ImVec4 aqSevColor(int sev) {
        return sev == 1 ? tc::good() : sev == 2 ? tc::warn() : sev == 3 ? tc::bad() : sev == 4 ? tc::val() : tc::grey();
    }
    // saved calibrations (issi 0: all), newest first; fresh: the unsaved one of the result page
    void aqCalTable(uint32_t issi, float w, const audio_quality::Calibration* fresh) {
        using namespace audio_quality;
        std::vector<int> idx;
        for (int i = (int)aqCals.size() - 1; i >= 0; i--) { if (!issi || aqCals[i].issi == issi) { idx.push_back(i); } }
        if (idx.empty() && !fresh) {
            ImGui::TextDisabled("%s", ui_text::T(issi ? "none for this ISSI yet" : "none yet"));
            return;
        }
        int del = -1;
        if (ImGui::BeginTable(CONCAT("##_aqw_cals_", name), 9, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg, ImVec2(w, 0))) {
            ImGui::TableSetupColumn(ui_text::T("Date"));
            ImGui::TableSetupColumn("ISSI");
            ImGui::TableSetupColumn(ui_text::T("Profile"));
            ImGui::TableSetupColumn(ui_text::T("Device"));
            ImGui::TableSetupColumn(ui_text::T("normal dev."));
            ImGui::TableSetupColumn(ui_text::T("Spread"));
            ImGui::TableSetupColumn("AGC");
            ImGui::TableSetupColumn(ui_text::T("Treble"));
            ImGui::TableSetupColumn(ui_text::T("Reference"));
            ImGui::TableHeadersRow();
            auto row = [&](const Calibration& c, int i) {
                CalEval e = evaluate(c);
                const TxResult* n = c.level(CAL_NORMAL);
                const Calibration* rc = aqRefCal(c.issi);
                bool isRef = i >= 0 && rc == &aqCals[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                std::string lbl = aqCalDate(c.at) + "##_aqw_cal_" + std::to_string(i) + name;
                if (i < 0) { ImGui::TextColored(tc::val(), "%s", aqCalDate(c.at).c_str()); }
                else if (ImGui::Selectable(lbl.c_str(), isRef, ImGuiSelectableFlags_SpanAllColumns)) {
                    for (auto& o : aqCals) { if (o.issi == c.issi) { o.ref = false; } }
                    aqCals[i].ref = true;
                    saveAqConfig();
                }
                if (i >= 0 && ImGui::BeginPopupContextItem((std::string("##_aqw_calctx_") + std::to_string(i) + name).c_str())) {
                    if (ImGui::MenuItem(ui_text::T("Use as reference"))) {
                        for (auto& o : aqCals) { if (o.issi == c.issi) { o.ref = false; } }
                        aqCals[i].ref = true;
                        saveAqConfig();
                    }
                    if (ImGui::MenuItem(ui_text::T("Delete this calibration"))) { del = i; }
                    ImGui::EndPopup();
                }
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%u", c.issi);
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", c.profile.empty() ? "--" : c.profile.c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", c.device.empty() ? ui_text::T("general") : c.device.c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(n ? aqDevColor(n->deviationDb) : tc::grey(), "%s", n ? aqFmt(n->deviationDb, "%+.1f dB").c_str() : "--");
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", aqFmt(e.spreadDb, "%.1f dB").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", e.agc < 0 ? "--" : ui_text::T(e.agc ? "yes" : "no"));
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", n ? aqFmt(n->trebleDevDb, "%+.1f dB").c_str() : "--");
                ImGui::TableNextColumn();
                if (i < 0) { ImGui::TextColored(tc::good(), "%s", ui_text::T("new")); }
                else { ImGui::TextColored(isRef ? tc::good() : tc::grey(), "%s", isRef ? ui_text::T("reference") : "--"); }
            };
            if (fresh) { row(*fresh, -1); }
            for (int i : idx) { row(aqCals[i], i); }
            ImGui::EndTable();
        }
        if (del >= 0) { aqCals.erase(aqCals.begin() + del); saveAqConfig(); }
    }

    void drawAqWizard(float w) {
        using namespace audio_quality;
        const CalWizard& z = aqWiz;
        std::string who;
        {
            uint32_t is = z.cal.issi ? z.cal.issi : (z.autoIssi ? 0 : z.issiEntered);
            std::string dv = (z.cal.device.empty() && is) ? aqLive.device(is) : z.cal.device;
            who = is ? "ISSI " + aqTalkerName(is) : std::string(ui_text::T("ISSI: next talker"));
            if (!dv.empty()) { who += " (" + dv + ")"; }
            if (!z.cal.profile.empty()) { who += std::string("  ") + ui_text::T("profile") + " \"" + z.cal.profile + "\""; }
        }
        // the page scrolls inside only when it does not fit (small windows)
        ImGui::BeginChild(CONCAT("##_aqw_", name), ImVec2(w, ImGui::GetContentRegionAvail().y), false);
        float cw = ImGui::GetContentRegionAvail().x;
        if (z.state == CalWizard::SETUP) { aqWizSetup(cw); }
        else if (z.state == CalWizard::STEP) { aqWizStep(cw, who); }
        else { aqWizResult(cw, who); }
        ImGui::EndChild();
    }

    void aqWizSetup(float w) {
        using namespace audio_quality;
        CalWizard& z = aqWiz;
        const float em = ImGui::GetFontSize();
        char b[160];
        snprintf(b, sizeof(b), ui_text::T("step %d of %d"), 0, (int)CAL_STEPS);
        instHeader(ui_text::T("Audio calibration: setup"), w, b);
        ImGui::Spacing();
        if (!ImGui::BeginTable(CONCAT("##_aqw_setup_", name), 2, ImGuiTableFlags_SizingStretchSame)) { return; }
        ImGui::TableNextColumn();
        float lw = ImGui::GetContentRegionAvail().x;
        float labW = em * 11.0f;
        instHeader(ui_text::T("Radio"), lw);
        auto label = [&](const char* t) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%s", ui_text::T(t));
            ImGui::SameLine(labW);
        };
        auto note = [&](const std::string& t) {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + labW);
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + lw - labW);
            ImGui::TextDisabled("%s", t.c_str());
            ImGui::PopTextWrapPos();
        };
        label("ISSI");
        if (ImGui::RadioButton(ui_text::L("Next talker", "_aqw_auto_" + name).c_str(), z.autoIssi)) { z.autoIssi = true; }
        ImGui::SameLine();
        if (ImGui::RadioButton(ui_text::L("Enter", "_aqw_man_" + name).c_str(), !z.autoIssi)) { z.autoIssi = false; }
        if (z.autoIssi) { note(ui_text::T("taken from the first transmission with speech")); }
        else {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + labW);
            char ib[16];
            snprintf(ib, sizeof(ib), "%s", z.issiEntered ? std::to_string(z.issiEntered).c_str() : "");
            ImGui::SetNextItemWidth(em * 8.0f);
            if (ImGui::InputTextWithHint(CONCAT("##_aqw_issi_", name), "ISSI", ib, sizeof(ib), ImGuiInputTextFlags_CharsDecimal)) {
                long v = atol(ib);
                z.issiEntered = (v > 0 && v < 0xFFFFFF) ? (uint32_t)v : 0;
            }
        }
        label("Device type");
        {
            std::string cur = z.cal.device;
            if (cur.empty() && !z.autoIssi && z.issiEntered) { cur = aqLive.device(z.issiEntered); }
            char buf[40];
            snprintf(buf, sizeof(buf), "%s", cur.c_str());
            ImGui::SetNextItemWidth(em * 10.0f);
            if (ImGui::InputText(CONCAT("##_aqw_dev_", name), buf, sizeof(buf))) { z.cal.device = buf; }
            ImGui::SameLine(0, 0);
            if (ImGui::BeginCombo(CONCAT("##_aqw_devl_", name), "", ImGuiComboFlags_NoPreview | ImGuiComboFlags_HeightLarge)) {
                if (ImGui::Selectable(ui_text::T("general"), cur.empty())) { z.cal.device.clear(); }
                for (const auto& d : deviceTypes()) { if (ImGui::Selectable(d.name, cur == d.name)) { z.cal.device = d.name; } }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            int bs = deviceBasis(cur);
            ImGui::TextColored(bs == BASIS_MEASURED ? tc::good() : bs == BASIS_MANUAL ? tc::warn() : tc::grey(), "%s", ui_text::T(aqBasisText(bs)));
        }
        label("Audio profile (name)");
        {
            char buf[40];
            snprintf(buf, sizeof(buf), "%s", z.cal.profile.c_str());
            ImGui::SetNextItemWidth(em * 10.0f);
            if (ImGui::InputText(CONCAT("##_aqw_prof_", name), buf, sizeof(buf))) { z.cal.profile = buf; }
        }
        note(ui_text::T("free text, as in the codeplug; only to tell the calibrations apart"));
        ImGui::Spacing();
        instHeader(ui_text::T("Preparation"), lw);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + lw);
        ImGui::TextUnformatted(ui_text::T("- Choose a talk group without network bridging (e.g. a local test group); the call must be unencrypted and is played by the analyzer."));
        ImGui::TextUnformatted(ui_text::T("- Stable reception: a transmission with 5 % bad frames or more is not used."));
        ImGui::TextUnformatted(ui_text::T("- Quiet room; microphone at the top of the radio, free, not covered."));
        ImGui::TextUnformatted(ui_text::T("- Every step needs at least 10 s of speech (TS 100 392-16, 7.7.2), i.e. read for about 15-20 s."));
        ImGui::TextUnformatted(ui_text::T("- Read the same text each time. About 4 minutes in total."));
        ImGui::PopTextWrapPos();

        ImGui::TableNextColumn();
        float rw = ImGui::GetContentRegionAvail().x;
        instHeader(ui_text::T("Procedure"), rw, ui_text::T("one PTT per step"));
        if (ImGui::BeginTable(CONCAT("##_aqw_proc_", name), 3, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg, ImVec2(rw, 0))) {
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
            for (int i = 0; i < CAL_STEPS; i++) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextDisabled("%d", i + 1);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(ui_text::T(calStepInfo(i).title));
                ImGui::TableNextColumn(); ImGui::TextDisabled("%s", calStepInfo(i).distance);
            }
            ImGui::EndTable();
        }
        ImGui::Spacing();
        uint32_t fi = z.autoIssi ? 0 : z.issiEntered;
        instHeader(ui_text::T(fi ? "Earlier calibrations of this radio" : "Saved calibrations"), rw, ui_text::T("click: reference, right-click: delete"));
        aqCalTable(fi, rw, nullptr);
        ImGui::Spacing();
        instHeader(ui_text::T("Result"), rw);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + rw);
        ImGui::TextUnformatted(ui_text::T("Level, drop with distance, loud and soft, pauses, background noise and tone. From them a recommendation in direction and dB (e.g. \"microphone gain about +7 dB\"). The program does not know the codeplug steps of a radio: choose the matching value in the programming software yourself. The calibration is saved per ISSI; the live diagnosis then also compares with it."));
        ImGui::PopTextWrapPos();
        ImGui::EndTable();
    }

    void aqWizStep(float w, const std::string& who) {
        using namespace audio_quality;
        CalWizard& z = aqWiz;
        const float em = ImGui::GetFontSize();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        char b[256];
        const int st = z.step;
        snprintf(b, sizeof(b), ui_text::T("Audio calibration: step %d of %d"), st + 1, (int)CAL_STEPS);
        instHeader(b, w, who.c_str());
        ImGui::Spacing();
        if (!ImGui::BeginTable(CONCAT("##_aqw_step_", name), 2, ImGuiTableFlags_SizingFixedFit)) { return; }
        float lw = (std::min)(em * 21.0f, w * 0.32f);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, lw);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableNextColumn();
        // steps with their state
        {
            const bool live = aqLive.isActive();
            for (int i = 0; i < CAL_STEPS; i++) {
                ImVec2 p = ImGui::GetCursorScreenPos();
                float rh = ImGui::GetFrameHeight() * 1.2f;
                bool cur = i == st;
                dl->AddRectFilled(p, ImVec2(p.x + lw, p.y + rh), ImGui::GetColorU32(cur ? ImGuiCol_ButtonActive : ImGuiCol_FrameBg), 2.0f);
                const CalStep& cs = z.cal.s[i];
                ImVec4 nc = cs.done ? tc::good() : (cur ? tc::val() : tc::grey());
                float ty = p.y + (rh - em) * 0.5f;
                char nb[8]; snprintf(nb, sizeof(nb), "%d", i + 1);
                dl->AddText(ImVec2(p.x + em * 0.5f, ty), ImGui::GetColorU32(nc), nb);
                // the long title when it fits beside the value, otherwise the short one
                const char* ttl = ui_text::T(calStepInfo(i).title);
                if (em * 1.6f + ImGui::CalcTextSize(ttl).x + ImGui::CalcTextSize("-00.0 dBm0").x + em * 1.5f > lw) { ttl = ui_text::T(calStepInfo(i).shortTitle); }
                dl->AddText(ImVec2(p.x + em * 1.6f, ty), ImGui::GetColorU32(ImGuiCol_Text), ttl);
                std::string rt;
                ImVec4 rc = tc::val();
                if (cs.done) {
                    if (i == CAL_SILENT) { rt = aqFmt(cs.r.digitalSilencePct, ui_text::T("%.0f %% silence")); }
                    else { rt = aqFmt(cs.r.levelDbm0, "%.1f dBm0"); }
                }
                else if (cs.skipped) { rt = ui_text::T("skipped"); rc = tc::grey(); }
                else if (cur) { rt = ui_text::T(live ? "running" : "waiting"); rc = tc::grey(); }
                if (!rt.empty()) {
                    float tw_ = ImGui::CalcTextSize(rt.c_str()).x;
                    dl->AddText(ImVec2(p.x + lw - tw_ - em * 0.5f, ty), ImGui::GetColorU32(rc), rt.c_str());
                }
                ImGui::Dummy(ImVec2(lw, rh + 2.0f));
            }
            ImGui::Spacing();
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + lw);
            ImGui::TextDisabled("%s", ui_text::T("A step is valid with at least 10 s of speech, less than 5 % bad frames, the same ISSI and an unencrypted call. Then \"Next\" leads to the next step."));
            ImGui::PopTextWrapPos();
        }
        ImGui::TableNextColumn();
        float cw = ImGui::GetContentRegionAvail().x;
        const CalStepInfo& info = calStepInfo(st);
        ImGui::PushFont(style::valueFont);
        ImGui::TextUnformatted(ui_text::T(info.title));
        ImGui::PopFont();
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + cw);
        ImGui::TextUnformatted(ui_text::T(info.instruction));
        ImGui::PopTextWrapPos();
        if (st != CAL_SILENT) {
            // reading text in a box
            ImGui::Spacing();
            const char* txt = ui_text::T(calReadingText());
            float wrapW = cw - em * 2.0f;
            ImVec2 ts = ImGui::CalcTextSize(txt, nullptr, false, wrapW);
            ImVec2 p = ImGui::GetCursorScreenPos();
            float bh = ts.y + em;
            dl->AddRectFilled(p, ImVec2(p.x + cw, p.y + bh), ImGui::GetColorU32(ImGuiCol_FrameBg), 2.0f);
            dl->AddRectFilled(p, ImVec2(p.x + 3.0f, p.y + bh), ImGui::GetColorU32(ImGuiCol_ButtonActive));
            ImGui::SetCursorScreenPos(ImVec2(p.x + em, p.y + em * 0.5f));
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + wrapW);
            ImGui::TextUnformatted(txt);
            ImGui::PopTextWrapPos();
            ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + bh));
            ImGui::Dummy(ImVec2(cw, 2.0f));
        }
        ImGui::Spacing();
        // the running transmission (if it is from the radio) or the last result of this step
        const bool live = aqLive.isActive();
        const uint32_t lt = aqLive.curTalkerIssi();
        const bool ours = live && (z.cal.issi == 0 || lt == 0 || lt == z.cal.issi);
        const TxResult* r = nullptr;
        if (ours) { r = &aqLive.current(); }
        else if (z.cal.s[st].done) { r = &z.cal.s[st].r; }
        else if (!z.status.empty() && aqLive.finishedSeq() == z.seenSeq && (z.cal.issi == 0 || aqLive.finishedTalker() == z.cal.issi)) { r = &aqLive.finishedResult(); }
        std::string right;
        if (live) {
            if (aqLive.curGroupSsi() && !aqLive.curIsIndividual()) { snprintf(b, sizeof(b), "%s  %s %u  ", tsText(aqLive.curTimeslot()).c_str(), ui_text::T("Group"), aqLive.curGroupSsi()); }
            else { snprintf(b, sizeof(b), "%s  ", tsText(aqLive.curTimeslot()).c_str()); }
            right = b;
            right += playClock(aqLive.current().durationS);
            snprintf(b, sizeof(b), "  BFI %.0f %%", aqLive.current().badFramePct);
            right += b;
        }
        instHeader(ui_text::T("Recording"), cw, right.empty() ? nullptr : right.c_str());
        {
            std::string s;
            ImVec4 c = tc::grey();
            if (live && !ours) { snprintf(b, sizeof(b), ui_text::T("Transmission of %s: not used (another ISSI)."), aqTalkerName(lt).c_str()); s = b; }
            else if (live) { s = ui_text::T("Recording"); c = tc::good(); }
            else if (!z.status.empty()) { s = z.status; c = aqSevColor(z.statusSev == 4 ? 0 : z.statusSev); }
            else if (z.cal.issi) { snprintf(b, sizeof(b), ui_text::T("Waiting for PTT of %s"), aqTalkerName(z.cal.issi).c_str()); s = b; }
            else { s = ui_text::T("Waiting for PTT of the radio"); }
            ImGui::TextColored(c, "%s", s.c_str());
            // progress: speech (silent step: duration) against the 10 s needed
            double have = r ? (st == CAL_SILENT ? r->durationS : r->speechS) : 0.0;
            double need = st == CAL_SILENT ? 10.0 : MIN_SPEECH_S_NORMATIVE;
            ImGui::SameLine();
            snprintf(b, sizeof(b), ui_text::T(st == CAL_SILENT ? "%.1f s of %.0f s" : "speech %.1f s of %.0f s"), have, need);
            ImGui::TextColored(tc::val(), "%s", b);
            ImVec4 pc = have >= need ? tc::good() : tc::val();
            pc.w = 0.8f;
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, pc);
            ImGui::ProgressBar((float)std::clamp(have / need, 0.0, 1.0), ImVec2(cw, em * 0.7f), "");
            ImGui::PopStyleColor();
        }
        ImGui::Spacing();
        const TxResult* n = z.cal.level(CAL_NORMAL);
        std::string mt = ui_text::T("Active speech level (ITU-T P.56 method B), nominal -20 dBm0 +-4 dB (TS 100 392-16, 7.4)");
        if (n && st != CAL_NORMAL) { mt += std::string("; ") + ui_text::T("cyan: step \"normal\""); }
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + cw);
        ImGui::TextDisabled("%s", mt.c_str());
        ImGui::PopTextWrapPos();
        {
            double lvl = r ? r->levelDbm0 : NAN;
            if (ours && std::isnan(lvl)) { double lv = aqLive.liveLevelDbov(); if (!std::isnan(lv)) { lvl = lv - DBM0_TO_DBOV; } }
            aqMeter(cw, ours ? aqLive.lastFrameDbov() : NAN, lvl, (n && st != CAL_NORMAL) ? n->levelDbm0 : NAN);
        }
        if (ImGui::BeginTable(CONCAT("##_aqw_vals_", name), cw < em * 36.0f ? 2 : 4, ImGuiTableFlags_SizingStretchSame, ImVec2(cw, 0))) {
            auto cell = [&](const char* lbl, const std::string& v, ImVec4 c, const std::string& extra = std::string(), ImVec4 ec = ImVec4()) {
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", ui_text::T(lbl));
                ImGui::TextColored(c, "%s", v.c_str());
                if (!extra.empty()) { ImGui::SameLine(); ImGui::TextColored(ec, "%s", extra.c_str()); }
            };
            bool ns = !r || r->noSpeech || std::isnan(r->levelDbm0);
            cell("Level", ns ? std::string("--") : aqFmt(r->levelDbm0, "%.1f dBm0"), tc::val(), ns ? std::string() : aqFmt(r->deviationDb, "%+.1f dB"), aqDevColor(ns ? NAN : r->deviationDb));
            cell("Against normal", (ns || !n || st == CAL_NORMAL) ? std::string("--") : aqFmt(r->levelDbm0 - n->levelDbm0, "%+.1f dB"), tc::val());
            cell("Peak", r ? aqFmt(r->peakDbov, "%.1f dBov") : std::string("--"), tc::val());
            cell("Pause noise", r ? aqFmt(r->noiseDbov, "%.0f dBov") : std::string("--"), tc::val());
            ImGui::EndTable();
        }
        ImGui::EndTable();
    }

    void aqWizResult(float w, const std::string& who) {
        using namespace audio_quality;
        const Calibration& c = aqWiz.cal;
        const float em = ImGui::GetFontSize();
        std::string right = who + "  " + aqCalDate(c.at);
        instHeader(ui_text::T("Audio calibration: result"), w, right.c_str());
        if (ImGui::BeginTable(CONCAT("##_aqw_res_", name), 8, ImGuiTableFlags_SizingStretchProp, ImVec2(w, 0))) {
            // short headings and step names in narrow windows
            const bool narrow = w < em * 62.0f;
            const char* hd[8] = { "Step", "Level dBm0", "Dev. nominal", "Peak dBov", "Noise dBov", "Speech to noise", "Silence in pauses", "Speech" };
            const char* hs[8] = { "Step", "dBm0", "Dev.", "Peak", "Noise level", "S/N", "Silence", "Speech" };
            for (int k = 0; k < 8; k++) { ImGui::TableSetupColumn(ui_text::T(narrow ? hs[k] : hd[k])); }
            ImGui::TableHeadersRow();
            for (int i = 0; i < CAL_STEPS; i++) {
                const CalStep& s = c.s[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                std::string lbl = std::to_string(i + 1) + " " + ui_text::T(narrow ? calStepInfo(i).shortTitle : calStepInfo(i).title) + "##_aqw_rs_" + std::to_string(i) + name;
                if (ImGui::Selectable(lbl.c_str(), aqWizSel == i, ImGuiSelectableFlags_SpanAllColumns)) { aqWizSel = aqWizSel == i ? -1 : i; }
                if (!s.done) {
                    ImGui::TableNextColumn();
                    ImGui::TextDisabled("%s", ui_text::T(s.skipped ? "skipped" : "--"));
                    for (int k = 0; k < 6; k++) { ImGui::TableNextColumn(); }
                    continue;
                }
                const TxResult& r = s.r;
                bool ns = r.noSpeech || std::isnan(r.levelDbm0);
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", ns ? "--" : aqFmt(r.levelDbm0, "%.1f").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(aqDevColor(ns ? NAN : r.deviationDb), "%s", ns ? "--" : aqFmt(r.deviationDb, "%+.1f").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", aqFmt(r.peakDbov, "%.1f").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", aqFmt(r.noiseDbov, "%.0f").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", aqFmt(r.snrDb, "%.0f dB").c_str());
                ImGui::TableNextColumn(); ImGui::TextColored(tc::val(), "%s", aqFmt(r.digitalSilencePct, "%.0f %%").c_str());
                ImGui::TableNextColumn();
                if (i == CAL_SILENT) { ImGui::TextColored(tc::val(), "%s", aqFmt(r.durationS, ui_text::T("%.1f s PTT")).c_str()); }
                else { ImGui::TextColored(tc::val(), "%s", aqFmt(r.speechS, "%.1f s").c_str()); }
            }
            ImGui::EndTable();
        }
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w);
        ImGui::TextDisabled("%s", ui_text::T("Click a step and \"Repeat step\" to measure it again. Silence in pauses: in the silent step the share of all frames."));
        ImGui::PopTextWrapPos();
        CalEval e = evaluate(c);
        ImGui::Spacing();
        instHeader(ui_text::T("Findings"), w, ui_text::T("limits: level from the norm, the rest empirical (measurements 06.12.2026)"));
        if (ImGui::BeginTable(CONCAT("##_aqw_find_", name), 2, ImGuiTableFlags_SizingFixedFit, ImVec2(w, 0))) {
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, em * 13.0f);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
            for (const CalFinding& f : e.findings) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextDisabled("%s", ui_text::T(f.label.c_str()));
                ImGui::TableNextColumn();
                ImGui::TextColored(aqSevColor(f.sev), "%s", f.value.c_str());
                if (!f.note.empty()) {
                    ImGui::SameLine();
                    ImGui::PushTextWrapPos(0.0f);
                    ImGui::TextDisabled("%s", f.note.c_str());
                    ImGui::PopTextWrapPos();
                }
            }
            ImGui::EndTable();
        }
        ImGui::Spacing();
        {
            int bs = deviceBasis(c.device);
            std::string rr = c.device.empty() ? std::string(ui_text::T("device type: general")) : c.device + ": " + ui_text::T(aqBasisText(bs));
            instHeader(ui_text::T("Recommendation"), w, rr.c_str());
        }
        for (const CalAdvice& a : e.advice) {
            ImGui::TextColored(aqSevColor(a.sev), "%s", "*");
            ImGui::SameLine();
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w - em * 1.5f);
            ImGui::TextUnformatted(a.text.c_str());
            if (!a.detail.empty()) { ImGui::TextDisabled("%s", a.detail.c_str()); }
            ImGui::PopTextWrapPos();
        }
        ImGui::Spacing();
        std::string eh = c.issi ? std::string(ui_text::T("Earlier calibrations of")) + " " + aqTalkerName(c.issi) : std::string(ui_text::T("Saved calibrations"));
        instHeader(eh.c_str(), w, ui_text::T("click: reference, right-click: delete"));
        aqCalTable(c.issi ? c.issi : 0xFFFFFFFFu, w, &c);
    }

    // level meter -50 ... 0 dBm0: nominal range shaded, short-term level (last 30 ms frame, dBov)
    // as fill, P.56 level as marker; ref: a second marker (calibration: the step "normal")
    void aqMeter(float w, double st, double lvl, double ref) {
        using namespace audio_quality;
        const float em = ImGui::GetFontSize();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        float lblW = ImGui::CalcTextSize("dBm0").x + em;
        float x0 = ImGui::GetCursorScreenPos().x + em * 1.2f, y0 = ImGui::GetCursorScreenPos().y + 2.0f;
        float bw = (std::max)(em * 10.0f, w - lblW - em * 2.4f), bh = em * 1.6f;
        auto X = [&](double dbm0) { return x0 + (float)((std::clamp(dbm0, -50.0, 0.0) + 50.0) / 50.0) * bw; };
        dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + bw, y0 + bh), ImGui::GetColorU32(ImGuiCol_FrameBg));
        ImVec4 nb = tc::good(); nb.w = 0.22f;
        dl->AddRectFilled(ImVec2(X(NOMINAL_DBM0 - TOLERANCE_DB), y0), ImVec2(X(NOMINAL_DBM0 + TOLERANCE_DB), y0 + bh), ImGui::GetColorU32(nb));
        if (!std::isnan(st) && st > DIGITAL_SILENCE_DBOV) {
            ImVec4 fc = tc::good(); fc.w = 0.75f;
            dl->AddRectFilled(ImVec2(x0, y0 + bh * 0.28f), ImVec2(X(st - DBM0_TO_DBOV), y0 + bh * 0.72f), ImGui::GetColorU32(fc));
        }
        if (!std::isnan(ref)) {
            float xr = X(ref);
            dl->AddRectFilled(ImVec2(xr - 1.0f, y0 - 2.0f), ImVec2(xr + 1.0f, y0 + bh + 2.0f), ImGui::GetColorU32(tc::cyan()));
        }
        if (!std::isnan(lvl)) {
            float xm = X(lvl);
            dl->AddRectFilled(ImVec2(xm - 2.0f, y0 - 3.0f), ImVec2(xm + 2.0f, y0 + bh + 3.0f), ImGui::GetColorU32(tc::val()));
        }
        for (int v = -50; v <= 0; v += 10) {
            char t[8]; snprintf(t, sizeof(t), "%d", v);
            float tw_ = ImGui::CalcTextSize(t).x;
            dl->AddLine(ImVec2(X(v), y0 + bh), ImVec2(X(v), y0 + bh + 3.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled));
            dl->AddText(ImVec2(X(v) - tw_ * 0.5f, y0 + bh + 3.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
        }
        dl->AddText(ImVec2(x0 + bw + em * 0.5f, y0 + (bh - em) * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), "dBm0");
        ImGui::Dummy(ImVec2(w, bh + em + 8.0f));
    }
    void drawAudioQuality(float w) {
        using namespace audio_quality;
        const float em = ImGui::GetFontSize();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        if (aqWiz.active()) { drawAqWizard(w); return; }
        if (!aqLive.enabled()) {
            ImGui::Spacing();
            tw::TextDisabled("%s", ui_text::T("The audio quality rating is off (Settings > Audio quality)."));
            if (ImGui::Button(ui_text::L("Switch on", "_aq_on_" + name).c_str())) { aqLive.setEnabled(true); saveAqConfig(); }
            return;
        }
        // small windows: the explanation of the meter moves into its tooltip
        const bool compact = ImGui::GetContentRegionAvail().y < em * 40.0f;
        const bool live = aqLive.isActive();
        const TxResult& r = aqLive.current();
        uint32_t talker = live ? aqLive.curTalkerIssi() : aqLive.lastTalker;
        std::string dev = aqLive.device(talker);

        // ---- current transmission ----
        {
            std::string right;
            char b[200];
            if (live) {
                if (aqLive.curIsIndividual() && aqLive.curGroupSsi()) { snprintf(b, sizeof(b), "%s  %s -> %s", tsText(aqLive.curTimeslot()).c_str(), aqTalkerName(talker).c_str(), issiText(aqLive.curGroupSsi()).c_str()); }
                else if (aqLive.curGroupSsi()) { snprintf(b, sizeof(b), "%s  %s %u  %s", tsText(aqLive.curTimeslot()).c_str(), ui_text::T("Group"), aqLive.curGroupSsi(), aqTalkerName(talker).c_str()); }
                else { snprintf(b, sizeof(b), "%s  %s", tsText(aqLive.curTimeslot()).c_str(), aqTalkerName(talker).c_str()); }
                right = b;
                if (!dev.empty()) { right += " (" + dev + ")"; }
                snprintf(b, sizeof(b), "  %s  BFI %.0f %%", playClock(r.durationS).c_str(), r.badFramePct);
                right += b;
            }
            else if (aqLive.encryptedNotRated()) { right = ui_text::T("encrypted or unknown call - not rated"); }
            else if (r.durationS > 0) { right = std::string(ui_text::T("last:")) + " " + aqTalkerName(talker) + (dev.empty() ? "" : " (" + dev + ")"); }
            else { right = ui_text::T("nothing played yet"); }
            instHeader(ui_text::T(live ? "Current transmission" : "Last transmission"), w, right.c_str());
        }
        ImGui::Spacing();
        const char* meterText = ui_text::T("Active speech level (ITU-T P.56 method B) against the nominal -20 dBm0 +-4 dB (ETSI TS 100 392-16, 7.4)");
        if (!compact) { tw::TextDisabled("%s", meterText); }
        {
            double lvl = r.levelDbm0;
            if (live && std::isnan(lvl)) { double lv = aqLive.liveLevelDbov(); if (!std::isnan(lv)) { lvl = lv - DBM0_TO_DBOV; } }
            aqMeter(w, live ? aqLive.lastFrameDbov() : NAN, lvl, NAN);
            if (compact && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", meterText); }
        }
        // values
        if (ImGui::BeginTable(CONCAT("##_aq_vals_", name), 4, ImGuiTableFlags_SizingStretchSame)) {
            auto cell = [&](const char* lbl, const std::string& v, ImVec4 c, const char* extra = nullptr, ImVec4 ec = ImVec4()) {
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", ui_text::T(lbl));
                ImGui::TextColored(c, "%s", v.c_str());
                if (extra) { ImGui::SameLine(); ImGui::TextColored(ec, "%s", extra); }
            };
            bool ns = r.noSpeech || std::isnan(r.levelDbm0);
            std::string dv = ns ? "" : aqFmt(r.deviationDb, "%+.1f dB");
            cell("Level", ns ? std::string(ui_text::T(r.durationS > 0 ? "no speech" : "--")) : aqFmt(r.levelDbm0, "%.1f dBm0"), ns ? tc::grey() : tc::val(), dv.c_str(), aqDevColor(r.deviationDb));
            cell("Speech", aqFmt(r.speechS, "%.1f s"), tc::val(), (!ns && !r.levelNormative) ? ui_text::T("provisional") : nullptr, tc::warn());
            cell("Peak", aqFmt(r.peakDbov, "%.1f dBov"), tc::val());
            cell("Pause noise", aqFmt(r.noiseDbov, "%.0f dBov"), tc::val());
            cell("Silence in pauses", aqFmt(r.digitalSilencePct, "%.0f %%"), r.digitalSilencePct > LIM_DIGSIL_PCT ? tc::warn() : tc::val());
            cell("Hard onsets", ns ? std::string("--") : std::to_string(r.hardOnsets) + "/" + std::to_string(r.onsets), (r.hardOnsets >= 2 && r.hardOnsets >= LIM_HARD_ONSET_SHARE * r.onsets) ? tc::warn() : tc::val());
            cell("Start of speech", aqFmt(r.onsetOvershootDb, "%+.1f dB"), r.onsetOvershootDb > LIM_OVERSHOOT_DB ? tc::warn() : tc::val());
            cell("Spread", aqFmt(r.levelSpreadDb, "%.1f dB"), tc::val());
            ImGui::EndTable();
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Level: P.56 active speech level, deviation from -20 dBm0 (provisional below 10 s of speech).\n"
                                               "Silence in pauses: share of the pauses with digital silence (muting in the radio).\n"
                                               "Hard onsets: word starts straight out of digital silence / all word starts.\n"
                                               "Start of speech: first 300 ms against the active level (gain control).\n"
                                               "Spread: 90th minus 10th percentile of the frame levels.\n"
                                               "Only frames without a bad frame indicator are rated."));
        }

        // heights from the window size only (not from the data): nothing moves while a call runs,
        // and the view itself never needs a scroll bar
        const float rowH = ImGui::GetTextLineHeight() + 2.0f * ImGui::GetStyle().CellPadding.y;
        const float diagReserve = aqRecommend ? ImGui::GetStyle().ItemSpacing.y * 2.0f + ImGui::GetFrameHeightWithSpacing() + 3.0f * ImGui::GetTextLineHeightWithSpacing() : 0.0f;
        // ---- tone balance ----
        ImGui::Spacing();
        float toneH = em * 9.0f;
        {
            // tone balance block without the chart: header, labels, bass/treble line; then talker header and table
            float fixed = ImGui::GetFrameHeightWithSpacing() + em * 1.8f + ImGui::GetTextLineHeightWithSpacing() * 2.0f + ImGui::GetStyle().ItemSpacing.y * 2.0f
                        + ImGui::GetFrameHeightWithSpacing() + (AQ_MAX_TALKERS + 1) * rowH + diagReserve;
            float spare = ImGui::GetContentRegionAvail().y - fixed - toneH;
            if (spare < 0.0f) { toneH = (std::max)(em * 4.0f, toneH + spare); }
        }
        instHeader(ui_text::T("Tone balance: one-third octaves against the long-term spectrum of ITU-T P.50"), w, ui_text::T("aligned 315-2500 Hz"));
        {
            float h = toneH;
            float lx = ImGui::CalcTextSize("-18 dB").x + em * 0.6f;
            float x0 = ImGui::GetCursorScreenPos().x + lx, y0 = ImGui::GetCursorScreenPos().y + em * 0.5f;
            float cw = w - lx - em * 0.5f, ch = h;
            // +12 ... -18 dB
            auto Y = [&](double d) { return y0 + (float)((12.0 - std::clamp(d, -18.0, 12.0)) / 30.0) * ch; };
            ImVec4 nb = tc::good(); nb.w = 0.14f;
            dl->AddRectFilled(ImVec2(x0, Y(LIM_TONE_DB)), ImVec2(x0 + cw, Y(-LIM_TONE_DB)), ImGui::GetColorU32(nb));
            dl->AddLine(ImVec2(x0, Y(0)), ImVec2(x0 + cw, Y(0)), ImGui::GetColorU32(ImGuiCol_TextDisabled));
            const int ticks[] = { 12, 6, 0, -6, -18 };
            for (int v : ticks) {
                char t[12]; snprintf(t, sizeof(t), v == -18 ? "%d dB" : "%+d", v);
                if (v == 0) { snprintf(t, sizeof(t), "0"); }
                dl->AddText(ImVec2(x0 - ImGui::CalcTextSize(t).x - em * 0.3f, Y(v) - em * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
            }
            float slot = cw / TxResult::NBANDS;
            bool any = false;
            for (int j = 0; j < TxResult::NBANDS; j++) {
                float bx = x0 + j * slot + slot * 0.15f, bx1 = x0 + (j + 1) * slot - slot * 0.15f;
                double d = r.bandDevDb[j];
                if (!std::isnan(d)) {
                    any = true;
                    ImVec4 c = THIRD_OCT_HZ[j] < 315 ? tc::grey() : (std::fabs(d) > LIM_TONE_DB ? tc::warn() : tc::good());
                    float ya = Y(0), yb = Y(d);
                    if (std::fabs(ya - yb) < 1.0f) { yb = ya - 1.0f; }
                    dl->AddRectFilled(ImVec2(bx, (std::min)(ya, yb)), ImVec2(bx1, (std::max)(ya, yb)), ImGui::GetColorU32(c));
                }
                char t[12];
                double f = THIRD_OCT_HZ[j];
                if (f >= 1000) { snprintf(t, sizeof(t), (std::fmod(f, 1000.0) == 0) ? "%.0fk" : "%.2gk", f / 1000.0); } else { snprintf(t, sizeof(t), "%.0f", f); }
                float tw_ = ImGui::CalcTextSize(t).x;
                dl->AddText(ImVec2((bx + bx1) * 0.5f - tw_ * 0.5f, y0 + ch + 2.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
            }
            if (!any) {
                const char* t = ui_text::T("needs about 1 s of speech");
                dl->AddText(ImVec2(x0 + cw * 0.5f - ImGui::CalcTextSize(t).x * 0.5f, Y(6)), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
            }
            ImGui::Dummy(ImVec2(w, ch + em * 1.8f));
            std::string bs = std::string(ui_text::T("Bass 125-250 Hz:")) + " " + aqFmt(r.bassDevDb, "%+.1f dB");
            std::string tr = std::string(ui_text::T("Treble 2-3.15 kHz:")) + " " + aqFmt(r.trebleDevDb, "%+.1f dB");
            ImGui::TextDisabled("%s", bs.c_str());
            ImGui::SameLine(w - ImGui::CalcTextSize(tr.c_str()).x);
            ImGui::TextDisabled("%s", tr.c_str());
        }

        // ---- talkers ----
        ImGui::Spacing();
        // newest first, only talkers with rated speech, up to AQ_MAX_TALKERS rows visible (no jumping lines)
        instHeader(ui_text::T("Talkers since start"), w, ui_text::T("newest first, click: level and diagnosis of the talker, right-click: device type"));
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", ui_text::T("Rated is what arrives over the air interface. For calls from bridged networks the result is the path up to the gateway, not the radio."));
        }
        const auto& tsAll = aqLive.talkers();
        std::vector<std::pair<uint32_t, TalkerStats>> ts;
        for (const auto& kv : tsAll) {
            bool isLive = live && kv.first == aqLive.curTalkerIssi();
            bool liveSpeech = isLive && !r.noSpeech && !std::isnan(r.levelDbm0);
            if (kv.second.speechS > 0 || liveSpeech) { ts.push_back(kv); }
        }
        std::sort(ts.begin(), ts.end(), [&](const auto& a, const auto& b) {
            bool la = a.second.live || (live && a.first == aqLive.curTalkerIssi());
            bool lb = b.second.live || (live && b.first == aqLive.curTalkerIssi());
            if (la != lb) { return la; }
            return a.second.last > b.second.last;
        });
        // more talkers than rows: the older ones below, reachable with the scroll bar of the table
        // fixed height for the header and AQ_MAX_TALKERS rows: a new talker does not move the lines below
        // on small windows fewer rows (down to one, the others behind the scroll bar of the table),
        // so that the diagnosis keeps its lines and the view needs no scroll bar (1366x700)
        const float tblTop = ImGui::GetCursorPosY();
        const int tblRows = std::clamp((int)std::floor((ImGui::GetContentRegionAvail().y - diagReserve) / rowH) - 1, 1, AQ_MAX_TALKERS);
        const float tblH = (tblRows + 1) * rowH;
        if (ts.empty()) { tw::TextDisabled("%s", ui_text::T("No transmission rated yet.")); }
        else if (ImGui::BeginTable(CONCAT("##_aq_talk_", name), 11, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2(0.0f, tblH))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            const char* hd[11] = { "ISSI", "Device", "Last group", "PTT", "Speech", "Level", "Dev.", "Treble", "Silence", "Onsets", "Last" };
            // natural width of each column (header or widest value); spare width is shared by all columns
            // in proportion, so no single column turns wide. Too narrow for that: ISSI and device are never
            // cut off, the (informative) group column gives way
            float nat[11];
            const char* sample[11] = { "", "", "", "999", "999.9 s", "-99.9", "+99.9", "+99.9", "100 %", "999/999", "00:00" };
            for (int i = 0; i < 11; i++) { nat[i] = (std::max)(ImGui::CalcTextSize(ui_text::T(hd[i])).x, ImGui::CalcTextSize(sample[i]).x); }
            nat[1] = (std::max)(nat[1], ImGui::CalcTextSize(ui_text::T("general")).x);
            for (const auto& kv : ts) {
                nat[0] = (std::max)(nat[0], ImGui::CalcTextSize(aqTalkerName(kv.first).c_str()).x);
                nat[1] = (std::max)(nat[1], ImGui::CalcTextSize(aqLive.device(kv.first).c_str()).x);
                char g[32]; snprintf(g, sizeof(g), "%s %u", ui_text::T("ind."), kv.second.lastGroup);
                nat[2] = (std::max)(nat[2], ImGui::CalcTextSize(g).x);
            }
            float natSum = 0.0f;
            for (int i = 0; i < 11; i++) { natSum += nat[i] + 2.0f * ImGui::GetStyle().CellPadding.x; }
            const bool share = natSum <= w - ImGui::GetStyle().ScrollbarSize;
            for (int i = 0; i < 11; i++) {
                if (share) { ImGui::TableSetupColumn(ui_text::T(hd[i]), ImGuiTableColumnFlags_WidthStretch, nat[i]); }
                else { ImGui::TableSetupColumn(ui_text::T(hd[i]), i == 2 ? ImGuiTableColumnFlags_WidthStretch : ImGuiTableColumnFlags_WidthFixed); }
            }
            ImGui::TableHeadersRow();
            uint32_t sel = aqLive.selected ? aqLive.selected : talker;
            for (const auto& kv : ts) {
                // the running transmission counts in its talker's row already
                TalkerStats s = kv.second;
                if (live && kv.first == aqLive.curTalkerIssi()) {
                    s.ptt++;
                    if (!r.noSpeech && !std::isnan(r.levelDbm0)) {
                        s.speechS += r.speechS;
                        s.energy += r.speechS * std::pow(10.0, r.levelDbm0 / 10.0);
                        if (!std::isnan(r.trebleDevDb)) { s.trebleW += r.speechS * r.trebleDevDb; s.trebleS += r.speechS; }
                        if (!std::isnan(r.digitalSilencePct)) { s.digsilW += r.speechS * r.digitalSilencePct; s.digsilS += r.speechS; }
                        s.hardOnsets += r.hardOnsets;
                        s.onsets += r.onsets;
                    }
                }
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                std::string nm = aqTalkerName(kv.first);
                bool isSel = kv.first == sel;
                if (ImGui::Selectable((nm + "##_aq_row_" + std::to_string(kv.first) + name).c_str(), isSel, ImGuiSelectableFlags_SpanAllColumns)) { aqLive.selected = kv.first; }
                if (ImGui::BeginPopupContextItem((std::string("##_aq_ctx_") + std::to_string(kv.first) + name).c_str())) { aqTalkerMenu(kv.first); ImGui::EndPopup(); }
                ImGui::TableNextColumn();
                std::string dv = aqLive.device(kv.first);
                ImGui::TextColored(dv.empty() ? tc::grey() : tc::val(), "%s", dv.empty() ? ui_text::T("general") : dv.c_str());
                // where the talker spoke (information only, the row belongs to the ISSI)
                ImGui::TableNextColumn();
                {
                    uint32_t g = (live && kv.first == aqLive.curTalkerIssi()) ? aqLive.curGroupSsi() : s.lastGroup;
                    bool ind = (live && kv.first == aqLive.curTalkerIssi()) ? aqLive.curIsIndividual() : s.lastIndividual;
                    if (!g) { ImGui::TextDisabled("--"); }
                    else if (ind) { ImGui::TextDisabled("%s %u", ui_text::T("ind."), g); }
                    else { ImGui::TextDisabled("%u", g); }
                }
                ImGui::TableNextColumn(); ImGui::Text("%d", s.ptt);
                ImGui::TableNextColumn(); ImGui::Text("%s", aqFmt(s.speechS, "%.1f s").c_str());
                double L = s.levelDbm0();
                ImGui::TableNextColumn();
                if (std::isnan(L)) { ImGui::TextDisabled("%s", ui_text::T("no speech")); } else { ImGui::TextColored(tc::val(), "%.1f", L); }
                ImGui::TableNextColumn(); ImGui::TextColored(aqDevColor(L - NOMINAL_DBM0), "%s", aqFmt(L - NOMINAL_DBM0, "%+.1f").c_str());
                ImGui::TableNextColumn(); { double t = s.treble(); ImGui::TextColored(std::fabs(t) > LIM_TONE_DB ? tc::warn() : tc::val(), "%s", aqFmt(t, "%+.1f").c_str()); }
                ImGui::TableNextColumn(); { double d = s.digsil(); ImGui::TextColored(d > LIM_DIGSIL_PCT ? tc::warn() : tc::val(), "%s", aqFmt(d, "%.0f %%").c_str()); }
                ImGui::TableNextColumn(); ImGui::TextColored((s.hardOnsets >= 2 && s.hardOnsets >= LIM_HARD_ONSET_SHARE * s.onsets) ? tc::warn() : tc::val(), "%d/%d", s.hardOnsets, s.onsets);
                ImGui::TableNextColumn();
                if (s.live) { ImGui::TextColored(tc::good(), "%s", ui_text::T("live")); }
                else if (s.last) { struct tm lt; isoLocalTm(s.last, lt); ImGui::Text("%02d:%02d", lt.tm_hour, lt.tm_min); }
            }
            ImGui::EndTable();
        }
        if (ImGui::GetCursorPosY() < tblTop + tblH) {
            ImGui::SetCursorPosY(tblTop + tblH);
            ImGui::Dummy(ImVec2(0.0f, 0.0f));
        }

        // ---- level per transmission (only when there is room; no scroll bar for it) ----
        {
            uint32_t sel = aqLive.selected ? aqLive.selected : talker;
            auto it = tsAll.find(sel);
            float need = ImGui::GetFrameHeightWithSpacing() + em * 4.0f + (aqRecommend ? ImGui::GetFrameHeightWithSpacing() + 4.0f * ImGui::GetTextLineHeightWithSpacing() : 0.0f);
            // the finished transmissions and the running one of this talker
            std::deque<std::pair<double, double>> pts;
            if (it != tsAll.end()) { pts = it->second.recent; }
            if (live && sel == aqLive.curTalkerIssi() && !r.noSpeech && !std::isnan(r.levelDbm0)) {
                pts.push_back({ r.levelDbm0, r.speechS });
                while ((int)pts.size() > audio_quality::Live::RECENT) { pts.pop_front(); }
            }
            if (!pts.empty() && ImGui::GetContentRegionAvail().y >= need) {
                ImGui::Spacing();
                // whose levels: talker (and device) named in the heading, its row is marked in the table
                std::string sdv = aqLive.device(sel);
                std::string t = std::string(ui_text::T("Level per transmission of talker")) + " " + aqTalkerName(sel) + (sdv.empty() ? "" : " (" + sdv + ")");
                instHeader(t.c_str(), w, ui_text::T("last 20 PTT, band = nominal range"));
                float lx = ImGui::CalcTextSize("-40").x + em * 0.6f;
                float x0 = ImGui::GetCursorScreenPos().x + lx, y0 = ImGui::GetCursorScreenPos().y + em * 0.3f;
                float cw = w - lx - em * 0.5f, ch = em * 3.0f;
                // -40 ... 0 dBm0
                auto Y = [&](double d) { return y0 + (float)((0.0 - std::clamp(d, -40.0, 0.0)) / 40.0) * ch; };
                ImVec4 nb = tc::good(); nb.w = 0.22f;
                dl->AddRectFilled(ImVec2(x0, Y(NOMINAL_DBM0 + TOLERANCE_DB)), ImVec2(x0 + cw, Y(NOMINAL_DBM0 - TOLERANCE_DB)), ImGui::GetColorU32(nb));
                dl->AddText(ImVec2(x0 - ImGui::CalcTextSize("-20").x - em * 0.3f, Y(-20) - em * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), "-20");
                dl->AddText(ImVec2(x0 - ImGui::CalcTextSize("-40").x - em * 0.3f, Y(-40) - em * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), "-40");
                float step = cw / audio_quality::Live::RECENT;
                int i = 0;
                for (const auto& pr : pts) {
                    float cx = x0 + (i + 0.5f) * step;
                    float yy = Y(pr.first);
                    ImVec4 c = pr.second >= MIN_SPEECH_S_NORMATIVE ? tc::val() : tc::grey();
                    dl->AddRectFilled(ImVec2(cx - step * 0.3f, yy - 2.5f), ImVec2(cx + step * 0.3f, yy + 2.5f), ImGui::GetColorU32(c));
                    i++;
                }
                ImGui::Dummy(ImVec2(w, ch + em * 0.6f));
            }
        }
        // ---- diagnosis (at the bottom: its lines change live) ----
        // follows the running transmission; a clicked talker (not the one speaking now) shows the
        // diagnosis of the last transmission with speech of that talker
        const TxResult* dr = &r;
        uint32_t dTalker = talker;
        time_t dAt = 0;
        if (aqLive.selected && !(live && aqLive.selected == aqLive.curTalkerIssi())) {
            auto it = tsAll.find(aqLive.selected);
            if (it != tsAll.end() && it->second.lastRatedAt) { dr = &it->second.lastRated; dTalker = aqLive.selected; dAt = it->second.lastRatedAt; }
        }
        if (aqRecommend && dr->durationS > 0) {
            ImGui::Spacing();
            std::string ddev = aqLive.device(dTalker);
            int basis = deviceBasis(ddev);
            std::string right = ddev.empty() ? std::string(ui_text::T("device type: general")) : ddev + ": " + ui_text::T(aqBasisText(basis));
            // with a calibration of the talker: the level line against it, and the tone against it
            const Calibration* rc = aqRefCal(dTalker);
            if (rc) {
                right += std::string("  ") + ui_text::T("reference: calibration") + (rc->profile.empty() ? "" : " \"" + rc->profile + "\"") + " " + aqCalDate(rc->at).substr(0, 10);
            }
            std::string left = std::string(ui_text::T("Diagnosis")) + " " + aqTalkerName(dTalker);
            if (dAt) { struct tm lt; isoLocalTm(dAt, lt); char b[64]; snprintf(b, sizeof(b), ", %s %02d:%02d", ui_text::T("transmission of"), lt.tm_hour, lt.tm_min); left += b; }
            else if (live) { left += std::string(", ") + ui_text::T("running transmission"); }
            else { left += std::string(", ") + ui_text::T("last transmission"); }
            instHeader(left.c_str(), w, right.c_str());
            std::vector<Hint> hs = recommend(*dr, ddev);
            if (rc) {
                std::vector<Hint> ch = compareToCalibration(*dr, *rc);
                if (!ch.empty()) {
                    hs.erase(std::remove_if(hs.begin(), hs.end(), [](const Hint& x) { return x.topic == 1 && x.sev < 3; }), hs.end());
                    hs.insert(hs.begin(), ch.begin(), ch.end());
                }
            }
            // the rest of the height; a scroll bar only inside, and only when the lines do not fit
            float dh = (std::max)(ImGui::GetTextLineHeightWithSpacing() * 2.0f, ImGui::GetContentRegionAvail().y - ImGui::GetStyle().ItemSpacing.y);
            ImGui::BeginChild(CONCAT("##_aq_diag_", name), ImVec2(w, dh), false);
            float dw = ImGui::GetContentRegionAvail().x;
            for (const Hint& hnt : hs) {
                ImVec4 c = hnt.sev == 1 ? tc::good() : hnt.sev == 2 ? tc::warn() : hnt.sev == 3 ? tc::bad() : tc::grey();
                ImGui::TextColored(c, "%s", "*");
                ImGui::SameLine();
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + dw - em * 1.5f);
                ImGui::TextWrapped("%s", ui_text::T(hnt.text.c_str()));
                if (!hnt.device.empty()) {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                    ImGui::TextWrapped("%s", ui_text::T(hnt.device.c_str()));
                    ImGui::PopStyleColor();
                }
                ImGui::PopTextWrapPos();
            }
            ImGui::EndChild();
        }
    }

    void drawAqSettings(float w) {
        (void)w;
        float fw = ImGui::GetContentRegionAvail().x;
        instHeader(ui_text::T("Rating"), fw, ui_text::T("only the call being played"));
        const float prevCol = tw::formLabelW();
        if (prevCol <= 0.0f) { tw::formLabelW() = ImGui::GetFontSize() * 17.0f; }
        bool on = aqLive.enabled();
        if (toggle(ui_text::L("Rate the audio quality", "_aq_en_" + name).c_str(), &on)) { aqLive.setEnabled(on); saveAqConfig(); }
        if (toggle(ui_text::L("Show diagnosis", "_aq_rec_" + name).c_str(), &aqRecommend)) { saveAqConfig(); }
        if (toggle(ui_text::L("CSV log per transmission", "_aq_csv_" + name).c_str(), &aqCsv)) { saveAqConfig(); }
        dlgNote("<log>_audio_quality.csv");
        tw::RowLabel(ui_text::T("Nominal level"));
        ImGui::TextColored(tc::val(), "-20 dBm0 +-4 dB");
        dlgNote("ETSI TS 100 392-16 7.4");
        tw::RowLabel(ui_text::T("Provisional below"));
        ImGui::TextColored(tc::val(), "%s", ui_text::T("10 s of speech"));
        dlgNote("TS 100 392-16 7.7.2");
        tw::formLabelW() = prevCol;
        ImGui::Spacing();
        instHeader(ui_text::T("Device types"), ImGui::GetContentRegionAvail().x, ui_text::T("for device hints"));
        // rows: entered types and talkers seen
        std::vector<uint32_t> rows;
        for (auto& d : aqLive.deviceOf) { rows.push_back(d.first); }
        for (auto& t : aqLive.talkers()) { if (t.first && !aqLive.deviceOf.count(t.first)) { rows.push_back(t.first); } }
        if (aqAddIssi && std::find(rows.begin(), rows.end(), aqAddIssi) == rows.end()) { rows.push_back(aqAddIssi); }
        std::sort(rows.begin(), rows.end());
        uint32_t removeIssi = 0;
        if (ImGui::BeginTable(CONCAT("##_aq_dev_", name), 4, ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("ISSI");
            ImGui::TableSetupColumn(ui_text::T("Device type (list or free text)"));
            ImGui::TableSetupColumn(ui_text::T("Basis of the hints"));
            ImGui::TableSetupColumn("");
            ImGui::TableHeadersRow();
            for (uint32_t issi : rows) {
                ImGui::PushID((int)issi);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::TextColored(tc::val(), "%s", aqTalkerName(issi).c_str());
                ImGui::TableNextColumn();
                std::string cur = aqLive.device(issi);
                char buf[40];
                snprintf(buf, sizeof(buf), "%s", cur.c_str());
                ImGui::SetNextItemWidth(em() * 10.0f);
                if (issi == aqAddIssi && aqFocus) { ImGui::SetKeyboardFocusHere(); aqFocus = false; }
                if (ImGui::InputText("##_aq_type", buf, sizeof(buf))) {
                    std::string v = buf;
                    if (v.empty()) { aqLive.deviceOf.erase(issi); } else { aqLive.deviceOf[issi] = v; }
                    saveAqConfig();
                }
                ImGui::SameLine(0, 0);
                if (ImGui::BeginCombo("##_aq_list", "", ImGuiComboFlags_NoPreview | ImGuiComboFlags_HeightLarge)) {
                    if (ImGui::Selectable(ui_text::T("general"), cur.empty())) { aqLive.deviceOf.erase(issi); saveAqConfig(); }
                    for (const auto& d : audio_quality::deviceTypes()) {
                        if (ImGui::Selectable(d.name, cur == d.name)) { aqLive.deviceOf[issi] = d.name; saveAqConfig(); }
                    }
                    ImGui::EndCombo();
                }
                ImGui::TableNextColumn();
                {
                    int b = audio_quality::deviceBasis(cur);
                    ImVec4 bc = b == audio_quality::BASIS_MEASURED ? tc::good() : b == audio_quality::BASIS_MANUAL ? tc::warn() : tc::grey();
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextColored(bc, "%s", ui_text::T(aqBasisText(b)));
                }
                ImGui::TableNextColumn();
                if (!cur.empty() && ImGui::Button("x")) { removeIssi = issi; }
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        if (removeIssi) { aqLive.deviceOf.erase(removeIssi); saveAqConfig(); }
        static char addBuf[16] = "";
        ImGui::SetNextItemWidth(em() * 8.0f);
        ImGui::InputTextWithHint(CONCAT("##_aq_add_", name), "ISSI", addBuf, sizeof(addBuf), ImGuiInputTextFlags_CharsDecimal);
        ImGui::SameLine();
        if (ImGui::Button(ui_text::L("Add ISSI", "_aq_addb_" + name).c_str())) {
            long v = atol(addBuf);
            if (v > 0 && v < 0xFFFFFF) { aqAddIssi = (uint32_t)v; aqFocus = true; addBuf[0] = 0; }
        }
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0.0f);
        tw::TextDisabled("%s", ui_text::T("List: MXP600, MXP660 (measured); MXM600, MTP3550, MTP6550/6650/6750 (from the manual); MTM5x00, MTH800, MTM800, MTP850, MTP8000Ex (general hints only). Free text possible. Also by right-click on a talker in the view \"Audio quality\"."));
        ImGui::PopTextWrapPos();
    }
    static float em() { return ImGui::GetFontSize(); }

    void drawMultipath(float width) {
        bool run = mpRun;
        int mem = mpMem;
        bool ch = chanAn.draw(name, width, constView.pal, run, mem, instUi);
        mpRun = run;
        mpMem = mem;
        if (ch) { saveMpConfig(); }
    }

    void drawAlarms(float width) {
        if (TetraAlarms::draw(name, width, alarmSt, levelCalDb != 0.0f)) { saveAlarmConfig(); }
        if (alarmSt.enabled) {
            if (alarms.any()) { tw::TextColored(tc::bad(), "Active: %s", alarms.activeText().c_str()); }
            else { tw::TextColored(tc::good(), "No alarm"); }
            tw::SameTextDisabled("(%d raised)", alarms.total());
        }
    }

    // ---- report ----
    std::string makeReport() {
        TetraReportData d;
        d.edition = EDITION_NAME;
        d.version = EDITION_VERSION;
        d.notes = reportNotes;
        core::configManager.acquire();
        std::string res = core::configManager.conf.contains("resourcesDirectory") ? core::configManager.conf["resourcesDirectory"].get<std::string>() : std::string();
        core::configManager.release();
        if (!res.empty()) { d.logoPath = res + "/icons/sdrpp.png"; }
        TetraMeasSnapshot m = meas.get();
        d.cellValid = m.mcc != 0;
        d.mcc = m.mcc; d.mnc = m.mnc; d.cc = m.cc;
        d.dlFreq = m.dlFreq; d.ulFreq = m.ulFreq; d.vfoFreq = mainVfoFreq();
        d.levelCalibrated = levelCalDb != 0.0f;
        int span = TetraTrendView::spanSeconds(trendView.spanIdx);
        d.trend = trendView.fileMode ? trendView.filePts : meas.trend().copy(span > 0 ? time(nullptr) - span : 0);
        if (trendView.fileMode) { d.levelCalibrated = !d.trend.empty() && d.trend.front().calibrated; }   // unit of the loaded log
        memcpy(d.dlUseTotal, m.dlUseTotal, sizeof(d.dlUseTotal));
        memcpy(d.ulUseTotal, m.ulUseTotal, sizeof(d.ulUseTotal));
        d.syncLostTotal = m.syncLostTotal;
        for (int i = 0; i < 4; i++) { d.crcOkTotal += m.crcOkTotal[i]; d.crcFailTotal += m.crcFailTotal[i]; }
        d.berTotal = m.berTotal;
        TxAnalysisResult r = txa.get();
        if (txaRun && r.valid) {
            d.txaValid = true;
            d.txaChan = r.chanPowerDbfs;
            for (int i = 0; i < 6; i++) { d.txaAcp[i] = r.acpDbc[i]; d.txaAcpFloor[i] = r.acpFloorDbc[i]; }
            d.txaObw = r.obwHz; d.txaObwIdeal = r.obwIdealHz; d.txaBw26 = r.bw26Hz; d.txaBw26Ideal = r.bw26IdealHz;
            d.txaLeak = r.carrierLeakDbc; d.txaLeakBelow = r.carrierLeakBelow;
        }
        if (burstRun && burstAn.isRunning()) {
            d.burstValid = true;
            d.burst = burstAn.get();
            d.burstFreq = burstSt.source == 0 ? (double)m.ulFreq : burstSt.source == 1 ? burstSt.manualMHz * 1e6 : mainVfoFreq();
        }
        if (mpRun && chanAn.isRunning()) {
            TetraChannelResult c = chanAn.get();
            d.mpValid = c.valid;
            d.mp = c.mp;
            d.mpSlots = c.slots;
        }
        d.mainLevel = m.valid ? m.levelDbfs + levelCalEff : NAN;
        for (int i = 0; i < carrierMon.count(); i++) {
            const auto& c = carrierMon.at(i);
            if (!c.valid) { continue; }
            d.carriers.push_back({ c.label, c.freqHz / 1e6, c.level + levelCalEff, c.sync ? c.mer : NAN, c.sync });
        }
        auto subs = subscribers.snapshot();
        for (auto& sub : subs) { if (sub.kind == TetraSubscriber::KIND_GROUP) { d.groups++; } else { d.stations++; } }
        d.traffic = (int)subscribers.trafficSnapshot().size();
        for (auto& e : meas.getEvents()) { d.events.push_back({ e.t, e.text }); }
        d.crcLimit = evalView.crcLimit;
        std::string dir = logFolder.expandString(logFolder.path);
        if (dir.empty()) { return "!No log folder (Measurements)"; }
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (!std::filesystem::is_directory(dir)) { return "!Log folder not valid (Measurements): " + dir; }
        return TetraReport::write(dir, d);
    }

    void drawReport(float width) {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
        ImGui::TextDisabled("%s", "One HTML file with the results of the session (summary, trends, timeslots, TX and burst analysis, multipath, carriers, events) in the log folder. Print it to PDF from the browser.");
        ImGui::PopTextWrapPos();
        tw::Text("Notes:");
        ImGui::SetNextItemWidth(width);
        if (ImGui::InputText(CONCAT("##_tetra_rep_notes_", name), reportNotes, sizeof(reportNotes))) {
            config.acquire();
            config.conf[name]["reportNotes"] = std::string(reportNotes);
            config.release(true);
        }
        tw::TextDisabled(ui_text::T("Period: the time span chosen under Trends."));
        if (ImGui::Button(CONCAT("Create report##_tetra_rep_", name), ImVec2(width, 0))) {
            reportPath = makeReport();
            if (!reportPath.empty() && reportPath[0] != '!') { opener.open(reportPath); setFileNotice("Report created:", reportPath); }
        }
        if (!reportPath.empty()) {
            if (reportPath[0] == '!') { tw::TextColored(tc::bad(), "%s", reportPath.c_str() + 1); }
            else {
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
                ImGui::TextDisabled("%s", reportPath.c_str());
                ImGui::PopTextWrapPos();
                if (ImGui::SmallButton(ui_text::L("Open", "_tetra_rep_open_" + name).c_str())) { opener.open(reportPath); }
                if (tw::SameSmallButton(ui_text::L("Open folder", "_tetra_rep_dir_" + name).c_str())) {
                    openFolder(std::filesystem::path(reportPath).parent_path().string());
                }
                if (tw::SameSmallButton(ui_text::L("Copy path", "_tetra_rep_copy_" + name).c_str())) { ImGui::SetClipboardText(reportPath.c_str()); }
            }
        }
        drawOpenerStatus(width);
    }

    void drawOpenerStatus(float width) {
        ExternalOpener::State os = opener.getState();
        if (os == ExternalOpener::RUNNING) { tw::TextDisabled("Opening ..."); }
        else if (os == ExternalOpener::FAILED) {
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
            ImGui::TextColored(tc::bad(), "%s", (opener.message() + " - open the file by hand: Copy path, then paste it into the browser's address bar.").c_str());
            ImGui::PopTextWrapPos();
        }
    }

    // automation (documentation screenshots): one own window at a fixed place
    void placeSolo(const char* key = nullptr) {
        // layout preset: place the window at its tile for a few frames
        if (layoutFrames > 0 && key) {
            auto it = layoutRects.find(key);
            if (it != layoutRects.end()) {
                const ImGuiViewport* vp = ImGui::GetMainViewport();
                const float* r = it->second.r;
                ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + r[0] * vp->WorkSize.x, vp->WorkPos.y + r[1] * vp->WorkSize.y), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(r[2] * vp->WorkSize.x, r[3] * vp->WorkSize.y), ImGuiCond_Always);
                return;
            }
        }
        if (soloFrames <= 0) { return; }
        ImGui::SetNextWindowPos(ImVec2(soloRect[0], soloRect[1]), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(soloRect[2], soloRect[3]), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
    }

    void floatingWindow(bool& detached, bool& focus, const char* title, const char* key, ImVec2 size, ImVec2 pos, void (TetraDemodulatorModule::*body)(float)) {
        if (!detached) { return; }
        ImGui::SetNextWindowSize(size, ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(pos, ImGuiCond_FirstUseEver);
        placeSolo(key);
        bool open = true;
        std::string t = std::string(title) + " (" + name + ")##_tetra_" + key + "_" + name;
        if (focus) { ImGui::SetNextWindowFocus(); focus = false; }
        if (ImGui::Begin(t.c_str(), &open)) {
            (this->*body)(ImGui::GetContentRegionAvail().x);
            touch::dragScroll();
        }
        ImGui::End();
        if (!open) {
            detached = false;
            config.acquire();
            config.conf[name][std::string(key) + "Detached"] = false;
            config.release(true);
        }
    }

    void drawFloatingWindows() {
        if (!enabled) { return; }
        {
            std::lock_guard<std::mutex> lck(dbgMtx);
            if (soloReq >= 0) {
                bool* f[8] = { &constDetached, &subsDetached, &netDetached, &txaDetached, &trendDetached, &carrDetached, &burstDetached, &mpDetached };
                for (int i = 0; i < 8; i++) { *f[i] = (i == soloReq); }
                soloReq = -1;
                soloFrames = 30;
            }
        }
        if (soloFrames > 0) { soloFrames--; }
        floatingWindow(measDetached, focusMeasWin, "TETRA measurements", "meas", ImVec2(440, 560), ImVec2(500, 90), &TetraDemodulatorModule::drawMeasWindow);
        floatingWindow(gpsDetached, focusGpsWin, "TETRA GPS & coverage", "gps", ImVec2(460, 520), ImVec2(520, 120), &TetraDemodulatorModule::drawGpsCoverage);
        if (layoutFrames > 0) { layoutFrames--; }
        floatingWindow(trendDetached, focusTrendWin, "TETRA trends & timeslots", "trend", ImVec2(620, 640), ImVec2(560, 90), &TetraDemodulatorModule::drawTrends);
        floatingWindow(carrDetached, focusCarrWin, "TETRA carriers", "carr", ImVec2(560, 420), ImVec2(600, 130), &TetraDemodulatorModule::drawCarriers);
        floatingWindow(burstDetached, focusBurstWin, "TETRA burst analysis", "burst", ImVec2(520, 620), ImVec2(640, 110), &TetraDemodulatorModule::drawBursts);
        {
            bool was = mpDetached;
            floatingWindow(mpDetached, focusMpWin, "TETRA multipath", "mp", ImVec2(500, 420), ImVec2(680, 140), &TetraDemodulatorModule::drawMultipath);
            if (was && !mpDetached) { saveMpConfig(); }
        }
        if (txaDetached) {
            ImGui::SetNextWindowSize(ImVec2(560, 760), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowPos(ImVec2(520, 100), ImGuiCond_FirstUseEver);
            placeSolo("txa");
            bool open = true;
            std::string title = "TETRA TX analysis (" + name + ")##_tetra_twin_" + name;
            if (focusTxaWin) { ImGui::SetNextWindowFocus(); focusTxaWin = false; }
            if (ImGui::Begin(title.c_str(), &open)) {
                drawTxAnalysis(ImGui::GetContentRegionAvail().x);
                touch::dragScroll();
            }
            ImGui::End();
            if (!open) {
                txaDetached = false;
                config.acquire();
                config.conf[name]["txaDetached"] = false;
                config.release(true);
            }
        }
        if (constDetached) {
            ImGui::SetNextWindowSize(ImVec2(420, 720), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowPos(ImVec2(470, 80), ImGuiCond_FirstUseEver);
            placeSolo("const");
            bool open = true;
            std::string title = "TETRA constellation (" + name + ")##_tetra_cwin_" + name;
            if (focusConstWin) { ImGui::SetNextWindowFocus(); focusConstWin = false; }
            if (ImGui::Begin(title.c_str(), &open)) {
                float w = ImGui::GetContentRegionAvail().x;
                drawConstellationOptions("w");
                drawConstellation(w);
                touch::dragScroll();
            }
            ImGui::End();
            if (!open) {
                constDetached = false;
                config.acquire();
                config.conf[name]["constDetached"] = false;
                config.release(true);
            }
        }
        if (netDetached && decoder_mode == 0) {
            ImGui::SetNextWindowSize(ImVec2(400, 560), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowPos(ImVec2(470, 120), ImGuiCond_FirstUseEver);
            placeSolo("net");
            bool open = true;
            std::string title = "TETRA network & cell (" + name + ")##_tetra_nwin_" + name;
            if (focusNetWin) { ImGui::SetNextWindowFocus(); focusNetWin = false; }
            if (ImGui::Begin(title.c_str(), &open)) {
                drawNetworkBody(ImGui::GetContentRegionAvail().x);
                touch::dragScroll();
            }
            ImGui::End();
            if (!open) {
                netDetached = false;
                config.acquire();
                config.conf[name]["netDetached"] = false;
                config.release(true);
            }
        }
        if (subsDetached && stationsOn) {
            ImGui::SetNextWindowSize(ImVec2(560, 360), ImGuiCond_FirstUseEver);
            // not on top of the constellation window
            ImGui::SetNextWindowPos(ImVec2(900, 80), ImGuiCond_FirstUseEver);
            placeSolo("subs");
            bool open = true;
            std::string title = "TETRA stations & traffic (" + name + ")##_tetra_swin_" + name;
            if (focusSubsWin) { ImGui::SetNextWindowFocus(); focusSubsWin = false; }
            if (ImGui::Begin(title.c_str(), &open)) {
                drawSubscribersBody(ImGui::GetContentRegionAvail().x, 0);
            }
            ImGui::End();
            if (!open) {
                subsDetached = false;
                config.acquire();
                config.conf[name]["subsDetached"] = false;
                config.release(true);
            }
        }
    }

    // ---------------- Subscribers (amateur radio mode) ----------------

    void drawSubscribers(float menuWidth) {
        if (inTiles(S_SUBS)) {
            if (sectionHeader(S_SUBS, (sectionLabel(S_SUBS) + name).c_str(), ImGuiTreeNodeFlags_DefaultOpen)) { tw::TextDisabled(ui_text::T("Shown in a tile.")); }
            return;
        }
        if (!sectionHeader(S_SUBS, CONCAT("Stations & Traffic##_tetra_subs_", name), ImGuiTreeNodeFlags_DefaultOpen)) { return; }
        if (subsDetached) {
            tw::TextDisabled(ui_text::T("Shown in its own window."));
            if (tw::SameSmallButton(CONCAT("Bring to front##_tetra_sfront_", name))) { focusSubsWin = true; }
            return;
        }
        drawSubscribersBody(menuWidth, 12);
    }

    // Name for an SSI: groups from the Brandmeister talkgroup list, individuals
    // (7 digits users, 6 digits repeaters) from radioid.net
    void describeSsi(uint32_t ssi, int kind, std::string& call, std::string& info) {
        call.clear();
        info.clear();
        if (ssi == 0xFFFFFF) { call = "ALL"; info = "broadcast address (all stations)"; return; }
        RadioIdEntry e;
        std::string tg;
        if (kind == TetraSubscriber::KIND_GROUP) {
            if (radioid.lookupGroup(ssi, tg)) { call = "TG"; info = tg; }
            return;
        }
        if (radioid.lookup(ssi, e)) { call = e.callsign; info = e.info; return; }
        if (kind == TetraSubscriber::KIND_UNKNOWN && radioid.lookupGroup(ssi, tg)) { call = "TG?"; info = tg; }
    }

    static const char* kindName(int k) {
        switch (k) {
        case TetraSubscriber::KIND_INDIVIDUAL: return "ISSI";
        case TetraSubscriber::KIND_GROUP: return "GSSI";
        case TetraSubscriber::KIND_BROADCAST: return "BC";
        default: return "?";
        }
    }

    static void agoText(long ago, char* buf, size_t n) {
        if (ago < 60) { snprintf(buf, n, "%lds", ago); }
        else if (ago < 3600) { snprintf(buf, n, "%ldm", ago / 60); }
        else { snprintf(buf, n, "%ldh", ago / 3600); }
    }

    // ---- instrument view: lists are paged instead of scrolled ----
    // rows per page from the height (header row included), page bar "<  Page 2/5  >"
    // and the mouse wheel over the list turn the pages; the page is kept per list
    struct ListPage { int first = 0, count = 0, page = 0, pages = 1; };
    ListPage listPage(const std::string& id, int total, int perPage) {
        ListPage lp;
        perPage = (std::max)(perPage, 1);
        lp.pages = (std::max)(1, (total + perPage - 1) / perPage);
        int& pg = listPages[id];
        pg = std::clamp(pg, 0, lp.pages - 1);
        lp.page = pg;
        lp.first = pg * perPage;
        lp.count = (std::min)(perPage, total - lp.first);
        return lp;
    }
    static float listRowH() { return ImGui::GetTextLineHeight() + ImGui::GetStyle().CellPadding.y * 2.0f; }
    // rows that fit into height (one header row); with a page bar line when they do not all fit
    static int listRowsFit(float height, int total, bool barOwnLine) {
        float rh = listRowH();
        int n = (int)std::floor((height - rh) / rh);
        if (barOwnLine && total > n) { n = (int)std::floor((height - rh - ImGui::GetFrameHeightWithSpacing()) / rh); }
        return (std::max)(n, 1);
    }
    void pageBar(const std::string& id, const ListPage& lp, bool sameLine) {
        if (lp.pages <= 1) { return; }
        char t[48];
        snprintf(t, sizeof(t), ui_text::T("Page %d/%d"), lp.page + 1, lp.pages);
        float bw = ImGui::CalcTextSize("<").x + ImGui::GetStyle().FramePadding.x * 2.0f;
        float need = ImGui::CalcTextSize(t).x + 2.0f * bw + 4.0f * ImGui::GetStyle().ItemSpacing.x;
        if (sameLine) { ImGui::SameLine((std::max)(ImGui::GetCursorPosX(), ImGui::GetWindowContentRegionMax().x - need)); }
        int& pg = listPages[id];
        if (ImGui::SmallButton(("<##_pg_prev_" + id).c_str()) && pg > 0) { pg--; }
        ImGui::SameLine();
        ImGui::TextUnformatted(t);
        ImGui::SameLine();
        if (ImGui::SmallButton((">##_pg_next_" + id).c_str()) && pg < lp.pages - 1) { pg++; }
    }
    // after the list: the mouse wheel over it turns the pages
    void pageWheel(const std::string& id, const ListPage& lp) {
        if (lp.pages <= 1 || !ImGui::IsMouseHoveringRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax())) { return; }
        float wh = ImGui::GetIO().MouseWheel;
        int& pg = listPages[id];
        if (wh < 0.0f && pg < lp.pages - 1) { pg++; }
        if (wh > 0.0f && pg > 0) { pg--; }
    }
    // columns that do not fit into the width are switched off, in the order of 'drop'
    static void fitColumns(float avail, const std::vector<float>& w, const std::vector<int>& drop, std::vector<bool>& on) {
        on.assign(w.size(), true);
        float sum = 0.0f;
        for (float x : w) { sum += x; }
        for (int c : drop) {
            if (sum <= avail) { break; }
            on[c] = false;
            sum -= w[c];
        }
    }

    // state of the name lists, download and reload (Settings -> Name lists, classic stations section)
    void drawNameListButtons(float menuWidth) {
        tw::TextDisabled("%s", radioid.status().c_str());
        bool busy = radioid.busy();
        if (busy) { style::beginDisabled(); }
        float w2 = menuWidth / 2.0f - 4;
        if (ImGui::Button(CONCAT("Download name lists##_tetra_rid_dl_", name), ImVec2(w2, 0))) {
            radioid.downloadAsync();
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(ui_text::T("radioid.net users (7-digit ISSI) and repeaters (6-digit),\nBrandmeister talkgroup names for groups (GSSI)."));
        }
        if (tw::SameButton(CONCAT("Reload files##_tetra_rid_rl_", name), ImVec2(w2, 0))) {
            radioid.loadAsync();
        }
        if (busy) { style::endDisabled(); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Files: %s\n       %s\n       %s", radioid.usersPath().c_str(), radioid.rptrsPath().c_str(), radioid.tgPath().c_str());
        }
    }

    void drawSubscribersBody(float menuWidth, int visibleRows) {
        // instrument view (strip, tile): paged, columns fitted to the width, no scrolling
        const bool paged = instUi && visibleRows == 0;
        // Name databases: download / reload in Settings -> Name lists (instrument view)
        bool listButtons = !instUi;
        if (!listButtons) {
            if (radioid.userCount() == 0 && radioid.talkgroupCount() == 0) { tw::TextDisabled("%s", ui_text::T("No name lists - Settings -> Name lists")); }
        }
        else { drawNameListButtons(menuWidth); }

        std::vector<TetraSubscriber> list = subscribers.snapshot();
        time_t now = time(nullptr);
        std::vector<TetraSubscriber> stations, groups;
        for (auto& sub : list) {
            if (sub.kind == TetraSubscriber::KIND_GROUP) { groups.push_back(sub); }
            else { stations.push_back(sub); }
        }

        auto tableHeight = [&](int rows) {
            return visibleRows > 0 ? ImGui::GetTextLineHeightWithSpacing() * ((std::min<int>)(rows, visibleRows) + 1.5f)
                                   : (std::max)(ImGui::GetContentRegionAvail().y - ImGui::GetStyle().WindowPadding.y * 0.5f, 60.0f);   // fill to the bottom edge (tile / strip)
        };
        // Tables: one line per row (cells clip with "..."), columns sized to
        // their content, resizable, movable to any place (drag the header),
        // hideable (right-click the header) and sortable (click the header:
        // ascending, descending, unsorted). If the window is narrower than the
        // minimum widths, the table scrolls sideways (header row stays).
        ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX |
                                ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Resizable | ImGuiTableFlags_Reorderable | ImGuiTableFlags_Hideable |
                                ImGuiTableFlags_Sortable | ImGuiTableFlags_SortTristate;
        if (paged) { flags &= ~(ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX); }
        auto colFlags = [&](const std::vector<bool>& on, int c) { return on[c] ? 0 : ImGuiTableColumnFlags_Disabled; };
        // sort 'v' (rows with precomputed keys) by the table's sort specs; key(a, b, column user id) < 0 if a before b
        auto sortRows = [](auto& v, auto key) {
            ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs();
            if (!ss || ss->SpecsCount == 0) { return; }
            std::stable_sort(v.begin(), v.end(), [&](const auto& a, const auto& b) {
                for (int i = 0; i < ss->SpecsCount; i++) {
                    const ImGuiTableColumnSortSpecs& sp = ss->Specs[i];
                    int c = key(a, b, (int)sp.ColumnUserID);
                    if (c != 0) { return sp.SortDirection == ImGuiSortDirection_Ascending ? c < 0 : c > 0; }
                }
                return false;
            });
        };
        auto cmpNum = [](double x, double y) { return x < y ? -1 : (x > y ? 1 : 0); };
        auto cmpStr = [](const std::string& x, const std::string& y) { return x.compare(y) < 0 ? -1 : (x == y ? 0 : 1); };
        // + room for the sort arrow of the header, otherwise short headers are cut ("Attach...")
        auto colW = [](const char* sample) { return ImGui::CalcTextSize(sample).x + ImGui::GetStyle().CellPadding.x * 2.0f + ImGui::GetFontSize() * 0.9f; };
        auto innerW = [&](float minTotal) { return (std::max)(menuWidth, minTotal); };
        tw::CellScope cells;
        ImVec4 green = tc::good(), yellow = tc::val(), grey = tc::grey();

        if (!ImGui::BeginTabBar(CONCAT("##_tetra_st_tabs_", name))) { return; }

        // ---- Stations ----
        std::string stTitle = "Stations (" + std::to_string(stations.size()) + ")###_tetra_tab_st_" + name;
        if (ImGui::BeginTabItem(stTitle.c_str())) {
            const std::string pgId = "st" + name;
            float tabH = paged ? ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() : 0.0f;
            ListPage lp = paged ? listPage(pgId, (int)stations.size(), listRowsFit(tabH, (int)stations.size(), false)) : ListPage{ 0, (int)stations.size() };
            if (ImGui::SmallButton(CONCAT("Clear all##_tetra_subs_clr_", name))) { subscribers.clear(); stations.clear(); lp.count = 0; }
            if (paged) { pageBar(pgId, lp, true); }
            float minSt = colW("16777215") + colW("ISSI") + colW("DB0XXX-12") + colW("4CE") + colW("59m") + 3 * colW("talking in 2620001");
            std::vector<bool> on(8, true);
            if (paged) {
                // dropped first: Info, Type, Groups, Seen, TS (ISSI, Call and Activity stay)
                fitColumns(menuWidth, { colW("16777215"), colW("ISSI"), colW("DB0XXX-12"), colW("4CE"), colW("59m"),
                                        colW("talking in 2620001"), colW("talking in 2620001"), colW("talking in 2620001") }, { 7, 1, 5, 4, 3 }, on);
            }
            if (ImGui::BeginTable(CONCAT("##_tetra_subs_tab_", name), 8, flags, ImVec2(menuWidth, paged ? 0.0f : tableHeight((int)stations.size())), paged ? 0.0f : innerW(minSt))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("ISSI", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoHide, colW("16777215"), 0);
                ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 1), colW("ISSI"), 1);
                ImGui::TableSetupColumn("Call", ImGuiTableColumnFlags_WidthFixed, colW("DB0XXX-12"), 2);
                ImGui::TableSetupColumn("TS", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 3), colW("4CE"), 3);
                ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 4), colW("59m"), 4);
                ImGui::TableSetupColumn("Groups (scan list)", ImGuiTableColumnFlags_WidthStretch | colFlags(on, 5), 1.0f, 6);
                ImGui::TableSetupColumn("Activity", ImGuiTableColumnFlags_WidthStretch, 1.2f, 5);
                ImGui::TableSetupColumn("Info", ImGuiTableColumnFlags_WidthStretch | colFlags(on, 7), 1.0f, 7);
                ImGui::TableHeadersRow();
                struct StRow { const TetraSubscriber* s; std::string call, info, act; };
                std::vector<StRow> rows;
                rows.reserve(stations.size());
                for (auto& sub : stations) {
                    StRow r { &sub, "", "", "" };
                    describeSsi(sub.ssi, sub.kind, r.call, r.info);
                    r.act = sub.talkingIn ? "TALKING in " + std::to_string(sub.talkingIn) : sub.lastActivity;
                    rows.push_back(std::move(r));
                }
                sortRows(rows, [&](const StRow& a, const StRow& b, int col) {
                    switch (col) {
                    case 0: return cmpNum(a.s->ssi, b.s->ssi);
                    case 1: return cmpNum(a.s->kind, b.s->kind);
                    case 2: return cmpStr(a.call, b.call);
                    case 3: return cmpNum(a.s->lastTn, b.s->lastTn);
                    case 4: return cmpNum((double)(now - a.s->lastSeen), (double)(now - b.s->lastSeen));
                    case 5: return cmpStr(a.act, b.act);
                    case 6: return cmpNum(a.s->groups.empty() ? 0 : a.s->groups[0], b.s->groups.empty() ? 0 : b.s->groups[0]);
                    default: return cmpStr(a.info, b.info);
                    }
                });
                for (int ri = lp.first; ri < lp.first + lp.count && ri < (int)rows.size(); ri++) {
                    const StRow& row = rows[ri];
                    const TetraSubscriber& sub = *row.s;
                    const std::string& call = row.call;
                    const std::string& info = row.info;
                    long ago = (long)(now - sub.lastSeen);
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    tw::TextColored(sub.talkingIn ? green : (ago < 120 ? yellow : grey), "%u%s", sub.ssi, listenHas(sub.ssi, false) ? " *" : "");
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Right-click: listen to this station / priority list (* = in the list)")); }
                    listenContext(sub.ssi, false);
                    ImGui::TableSetColumnIndex(1);
                    tw::TextDisabled("%s", kindName(sub.kind));
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("ISSI = individual (seen as calling/talking party or registering)\n"
                                          "? = only seen as MAC address so far (individual or group)"));
                    }
                    ImGui::TableSetColumnIndex(2);
                    if (!call.empty()) { tw::TextU(call.c_str()); } else { tw::TextDisabled("-"); }
                    ImGui::TableSetColumnIndex(3);
                    tw::Text("%u%s%s", sub.lastTn, sub.chanAlloc ? "C" : "", sub.encrypted ? "E" : "");
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("Last timeslot. C = channel allocation seen,\nE = encrypted traffic seen (not decoded - this program does not decrypt)"));
                    }
                    ImGui::TableSetColumnIndex(4);
                    char ab[32];
                    agoText(ago, ab, sizeof(ab));
                    tw::TextU(ab);
                    ImGui::TableSetColumnIndex(6);   // Activity (shown after Groups)
                    if (sub.talkingIn) {
                        std::string gc, gi;
                        describeSsi(sub.talkingIn, TetraSubscriber::KIND_GROUP, gc, gi);
                        tw::TextColored(green, "TALKING in %u%s", sub.talkingIn, gi.empty() ? "" : (" " + gi).c_str());
                    }
                    else if (!sub.lastActivity.empty()) { tw::TextU(sub.lastActivity.c_str()); }
                    else if (sub.encrypted) { tw::TextColored(tc::warn(), ui_text::T("encrypted - not decoded")); }
                    if (sub.hasPos && ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(ui_text::T("Last position %.5f, %.5f"), sub.lat, sub.lon);
                    }
                    ImGui::TableSetColumnIndex(5);   // Groups (scan list)
                    if (!sub.groups.empty()) {
                        std::string gl;
                        for (size_t gi = 0; gi < sub.groups.size(); gi++) { gl += (gi ? ", " : "") + std::to_string(sub.groups[gi]); }
                        tw::TextU(gl.c_str());
                        if (ImGui::IsItemHovered()) {
                            std::string tip = "Attached talkgroups (from group attach/detach / registration):";
                            for (auto g : sub.groups) {
                                std::string c, i;
                                describeSsi(g, TetraSubscriber::KIND_GROUP, c, i);
                                tip += "\n" + std::to_string(g) + (i.empty() ? "" : "  " + i);
                            }
                            ImGui::SetTooltip("%s", tip.c_str());
                        }
                    }
                    ImGui::TableSetColumnIndex(7);
                    tw::TextU(info.c_str());
                }
                ImGui::EndTable();
                if (paged) { pageWheel(pgId, lp); }
            }
            ImGui::EndTabItem();
        }

        // ---- Groups ----
        std::string grTitle = "Groups (" + std::to_string(groups.size()) + ")###_tetra_tab_gr_" + name;
        if (ImGui::BeginTabItem(grTitle.c_str())) {
            float minGr = colW("16777215") + colW("TETRA Oberbayern") + colW("4E") + colW("59m") + 2 * colW("2620001 DB0XXX") + colW("Attached");
            const std::string pgId = "gr" + name;
            ListPage lp = paged ? listPage(pgId, (int)groups.size(), listRowsFit(ImGui::GetContentRegionAvail().y, (int)groups.size(), true))
                                : ListPage{ 0, (int)groups.size() };
            if (paged) { pageBar(pgId, lp, false); }
            std::vector<bool> on(8, true);
            if (paged) {
                // dropped first: Attached by, Last talker, Attached, Seen, TS
                fitColumns(menuWidth, { colW("16777215"), colW("TETRA Oberbayern"), colW("4E"), colW("59m"), colW("2620001 DB0XXX"),
                                        colW("2620001 DB0XXX"), colW("Attached"), colW("10000001, 10000002") }, { 7, 5, 6, 3, 2 }, on);
            }
            if (ImGui::BeginTable(CONCAT("##_tetra_grp_tab_", name), 8, flags, ImVec2(menuWidth, paged ? 0.0f : tableHeight((int)groups.size())), paged ? 0.0f : innerW(minGr + colW("10000001, 10000002")))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("GSSI", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoHide, colW("16777215"), 0);
                ImGui::TableSetupColumn("Talkgroup", ImGuiTableColumnFlags_WidthStretch, 1.2f, 1);
                ImGui::TableSetupColumn("TS", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 2), colW("4E"), 2);
                ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 3), colW("59m"), 3);
                ImGui::TableSetupColumn("Talker", ImGuiTableColumnFlags_WidthStretch, 1.0f, 4);
                ImGui::TableSetupColumn("Last talker", ImGuiTableColumnFlags_WidthStretch | colFlags(on, 5), 1.0f, 5);
                ImGui::TableSetupColumn("Attached", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 6), colW("Attached"), 6);
                ImGui::TableSetupColumn("Attached by", ImGuiTableColumnFlags_WidthStretch | colFlags(on, 7), 1.2f, 7);
                ImGui::TableHeadersRow();
                struct GrRow { const TetraSubscriber* g; std::string info; int members; std::string by, byTip; };
                std::vector<GrRow> grows;
                grows.reserve(groups.size());
                for (auto& g : groups) {
                    GrRow r { &g, "", 0, "", "" };
                    std::string c;
                    describeSsi(g.ssi, TetraSubscriber::KIND_GROUP, c, r.info);
                    for (auto& st : stations) {
                        if (std::find(st.groups.begin(), st.groups.end(), g.ssi) == st.groups.end()) { continue; }
                        r.members++;
                        std::string sc, si;
                        describeSsi(st.ssi, TetraSubscriber::KIND_INDIVIDUAL, sc, si);
                        std::string one = std::to_string(st.ssi) + (sc.empty() ? "" : " " + sc);
                        r.by += (r.by.empty() ? "" : ", ") + one;
                        r.byTip += (r.byTip.empty() ? "" : "\n") + one + (si.empty() ? "" : "  " + si);
                    }
                    grows.push_back(std::move(r));
                }
                sortRows(grows, [&](const GrRow& a, const GrRow& b, int col) {
                    switch (col) {
                    case 0: return cmpNum(a.g->ssi, b.g->ssi);
                    case 1: return cmpStr(a.info, b.info);
                    case 2: return cmpNum(a.g->lastTn, b.g->lastTn);
                    case 3: return cmpNum((double)(now - a.g->lastSeen), (double)(now - b.g->lastSeen));
                    case 4: return cmpNum(a.g->talker, b.g->talker);
                    case 5: return cmpNum(a.g->lastTalker, b.g->lastTalker);
                    case 6: return cmpNum(a.members, b.members);
                    default: return cmpStr(a.by, b.by);
                    }
                });
                for (int ri = lp.first; ri < lp.first + lp.count && ri < (int)grows.size(); ri++) {
                    const GrRow& grow = grows[ri];
                    const TetraSubscriber& g = *grow.g;
                    const std::string& info = grow.info;
                    long ago = (long)(now - g.lastSeen);
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    tw::TextColored(g.talker ? green : (ago < 120 ? yellow : grey), "%u%s", g.ssi, listenHas(g.ssi, true) ? " *" : "");
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Right-click: listen to this group / priority list (* = in the list)")); }
                    listenContext(g.ssi, true);
                    ImGui::TableSetColumnIndex(1);
                    if (!info.empty()) { tw::TextU(info.c_str()); } else { tw::TextDisabled("-"); }
                    ImGui::TableSetColumnIndex(2);
                    tw::Text("%u%s", g.lastTn, g.encrypted ? "E" : "");
                    ImGui::TableSetColumnIndex(3);
                    char ab[32];
                    agoText(ago, ab, sizeof(ab));
                    tw::TextU(ab);
                    ImGui::TableSetColumnIndex(4);
                    if (g.talker) {
                        std::string tc, ti;
                        describeSsi(g.talker, TetraSubscriber::KIND_INDIVIDUAL, tc, ti);
                        tw::TextColored(green, "%u %s", g.talker, tc.c_str());
                    }
                    ImGui::TableSetColumnIndex(5);
                    if (g.lastTalker) {
                        std::string tc, ti;
                        describeSsi(g.lastTalker, TetraSubscriber::KIND_INDIVIDUAL, tc, ti);
                        tw::Text("%u %s", g.lastTalker, tc.c_str());
                    }
                    ImGui::TableSetColumnIndex(6);
                    if (grow.members) {
                        tw::Text("%d", grow.members);
                        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", grow.byTip.c_str()); }
                    } else { tw::TextDisabled("-"); }
                    ImGui::TableSetColumnIndex(7);
                    if (grow.members) {
                        tw::TextU(grow.by.c_str());
                        if (ImGui::IsItemHovered()) { ImGui::SetTooltip(ui_text::T("Subscribers with this group in their scan list (group attachment):\n%s"), grow.byTip.c_str()); }
                    } else { tw::TextDisabled("-"); }
                }
                ImGui::EndTable();
                if (paged) { pageWheel(pgId, lp); }
            }
            ImGui::EndTabItem();
        }

        // ---- Traffic ----
        std::vector<TetraTrafficEntry> traffic = subscribers.trafficSnapshot();
        std::string trTitle = "Traffic (" + std::to_string(traffic.size()) + ")###_tetra_tab_tr_" + name;
        if (ImGui::BeginTabItem(trTitle.c_str())) {
            // rows shown (call control can be hidden); newest first
            std::vector<const TetraTrafficEntry*> rows;
            rows.reserve(traffic.size());
            for (auto it = traffic.rbegin(); it != traffic.rend(); ++it) {
                bool control = it->pdu != "D-SDS-DATA" && it->pdu != "D-STATUS" && it->pdu != "encrypted";
                if (trafficHideControl && control) { continue; }
                rows.push_back(&*it);
            }
            const std::string pgId = "tr" + name;
            float tabH = paged ? ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() : 0.0f;
            ListPage lp = paged ? listPage(pgId, (int)rows.size(), listRowsFit(tabH, (int)rows.size(), false)) : ListPage{ 0, (int)rows.size() };
            if (ImGui::SmallButton(CONCAT("Clear##_tetra_tr_clr_", name))) { subscribers.clearTraffic(); traffic.clear(); rows.clear(); lp.count = 0; }
            tw::SameCheckbox(CONCAT("Hide call control##_tetra_tr_cc_", name), &trafficHideControl);
            if (paged) { pageBar(pgId, lp, true); }
            float minTr = colW("00:00:00") + colW("TS") + colW("D-TX-GRANTED") + 2 * colW("2620001 DB0XXX") + colW("SDS text: Hello World");
            std::vector<bool> on(6, true);
            if (paged) {
                // dropped first: TS, PDU (time, to, from and content stay)
                fitColumns(menuWidth, { colW("00:00:00"), colW("2620001 DB0XXX"), colW("D-TX-GRANTED"), colW("2620001 DB0XXX"), colW("TS"),
                                        colW("SDS text: Hello World") }, { 4, 2 }, on);
            }
            if (ImGui::BeginTable(CONCAT("##_tetra_tr_tab2_", name), 6, flags, ImVec2(menuWidth, paged ? 0.0f : tableHeight((int)traffic.size())), paged ? 0.0f : innerW(minTr))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoHide, colW("00:00:00"), 0);
                ImGui::TableSetupColumn("To", ImGuiTableColumnFlags_WidthStretch, 0.8f, 1);
                ImGui::TableSetupColumn("PDU", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 2), colW("D-TX-GRANTED"), 2);
                ImGui::TableSetupColumn("From", ImGuiTableColumnFlags_WidthStretch, 0.8f, 3);
                ImGui::TableSetupColumn("TS", ImGuiTableColumnFlags_WidthFixed | colFlags(on, 4), colW("TS"), 4);
                ImGui::TableSetupColumn("Content", ImGuiTableColumnFlags_WidthStretch, 2.0f, 5);
                ImGui::TableHeadersRow();
                // only the visible rows are drawn (up to 1000 entries); unsorted: newest first (as received)
                sortRows(rows, [&](const TetraTrafficEntry* a, const TetraTrafficEntry* b, int col) {
                    switch (col) {
                    case 0: return cmpNum((double)a->t, (double)b->t);
                    case 1: return cmpNum(a->to, b->to);
                    case 2: return cmpStr(a->pdu, b->pdu);
                    case 3: return cmpNum(a->from, b->from);
                    case 4: return cmpNum(a->tn, b->tn);
                    default: return cmpStr(a->text, b->text);
                    }
                });
                auto trRow = [&](int ri) {
                    const TetraTrafficEntry* it = rows[ri];
                    bool control = it->pdu != "D-SDS-DATA" && it->pdu != "D-STATUS" && it->pdu != "encrypted";
                    struct tm lt;
#ifdef _WIN32
                    localtime_s(&lt, &it->t);
#else
                    localtime_r(&it->t, &lt);
#endif
                    char ts[16];
                    strftime(ts, sizeof(ts), "%H:%M:%S", &lt);
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    tw::TextDisabled("%s", ts);
                    ImGui::TableSetColumnIndex(4);
                    tw::Text("%u", it->tn);
                    ImGui::TableSetColumnIndex(2);
                    if (it->pdu == "encrypted") { tw::TextColored(tc::warn(), "encrypted"); }
                    else if (control) { tw::TextU(it->pdu.c_str()); } else { tw::TextColored(yellow, "%s", it->pdu.c_str()); }
                    ImGui::TableSetColumnIndex(3);
                    if (it->from) {
                        std::string c, i;
                        describeSsi(it->from, TetraSubscriber::KIND_INDIVIDUAL, c, i);
                        tw::Text("%u %s", it->from, c.c_str());
                    }
                    ImGui::TableSetColumnIndex(1);
                    if (it->to) {
                        std::string c, i;
                        describeSsi(it->to, it->toGroup ? TetraSubscriber::KIND_GROUP : TetraSubscriber::KIND_UNKNOWN, c, i);
                        tw::Text("%s%u %s", it->toGroup ? "G " : "", it->to, it->toGroup ? i.c_str() : c.c_str());
                    }
                    ImGui::TableSetColumnIndex(5);
                    tw::TextU(it->text.c_str());
                    if (it->hasPos && ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("Position %.5f, %.5f", it->lat, it->lon);
                    }
                };
                // instrument view: the rows of the page; classic: scrolling, only the visible rows
                if (paged) {
                    for (int ri = lp.first; ri < lp.first + lp.count && ri < (int)rows.size(); ri++) { trRow(ri); }
                }
                else {
                    ImGuiListClipper clipper;
                    clipper.Begin((int)rows.size());
                    while (clipper.Step()) { for (int ri = clipper.DisplayStart; ri < clipper.DisplayEnd; ri++) { trRow(ri); } }
                }
                ImGui::EndTable();
                if (paged) { pageWheel(pgId, lp); }
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    static void _constDiagSinkHandler(dsp::complex_t* data, int count, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        // The Costas loop derotates every symbol by -pi/4 (cumulative), which
        // folds the 8 pi/4-DQPSK points onto 4. For the 8-point view, re-apply
        // a +k*pi/4 rotation per symbol. Any constant offset is a multiple of
        // pi/4, so the 8 target positions are always the same.
        static const dsp::complex_t rot8[8] = {
            { 1.0f, 0.0f }, { 0.70710678f, 0.70710678f }, { 0.0f, 1.0f }, { -0.70710678f, 0.70710678f },
            { -1.0f, 0.0f }, { -0.70710678f, -0.70710678f }, { 0.0f, -1.0f }, { 0.70710678f, -0.70710678f }
        };
        dsp::complex_t tmp[TetraConstellationView::N];
        int n = (std::min)(count, (int)TetraConstellationView::N);
        // raw pi/4-DQPSK frame (8 points)
        for (int i = 0; i < n; i++) {
            tmp[i] = data[i] * rot8[(_this->rotIdx + i) & 7];
        }
        if (_this->compOriginOffset && n > 0) {
            // Origin (I/Q) offset is a constant vector in the raw frame: remove
            // the block mean, like the "compensate origin offset" option of
            // vector signal analysers. Display only - measurements stay raw.
            double mr = 0.0, mi = 0.0;
            for (int i = 0; i < n; i++) { mr += tmp[i].re; mi += tmp[i].im; }
            mr /= n; mi /= n;
            for (int i = 0; i < n; i++) { tmp[i].re -= (float)mr; tmp[i].im -= (float)mi; }
        }
        if (!_this->constellation8) {
            // back to the 4-point (derotated) frame
            for (int i = 0; i < n; i++) {
                const dsp::complex_t& r = rot8[(_this->rotIdx + i) & 7];
                dsp::complex_t c = { r.re, -r.im };
                tmp[i] = tmp[i] * c;
            }
        }
        _this->constView.set(tmp, n);
        _this->rotIdx = (_this->rotIdx + count) & 7;
    }

    static void _demodSinkHandler(uint8_t* data, int count, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        if(_this->conn && _this->conn->isOpen()) {
            _this->conn->send(data, count);
        }
        for(int j = 0; j < count; j++) {
            for(int i = 0; i < 44; i++) {
                _this->tsfind_buffer[i] = _this->tsfind_buffer[i+1];
            }
            _this->tsfind_buffer[44] = data[j];
            if(!memcmp(_this->tsfind_buffer, training_seq_n, sizeof(training_seq_n)) ||
                !memcmp(_this->tsfind_buffer, training_seq_p, sizeof(training_seq_p)) ||
                !memcmp(_this->tsfind_buffer, training_seq_q, sizeof(training_seq_q)) ||
                !memcmp(_this->tsfind_buffer, training_seq_N, sizeof(training_seq_N)) ||
                !memcmp(_this->tsfind_buffer, training_seq_P, sizeof(training_seq_P)) ||
                !memcmp(_this->tsfind_buffer, training_seq_x, sizeof(training_seq_x)) ||
                !memcmp(_this->tsfind_buffer, training_seq_X, sizeof(training_seq_X)) ||
                !memcmp(_this->tsfind_buffer, training_seq_y, sizeof(training_seq_y))
            ) {
                _this->tsfound = true;
                _this->symsbeforeexpire = 2048;
            }
            if(_this->symsbeforeexpire > 0) {
                _this->symsbeforeexpire--;
                if(_this->symsbeforeexpire == 0) {
                    _this->tsfound = false;
                }
            }
        }
    }

    static void sampleRateChangeHandler(float sampleRate, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        _this->audioSampleRate = sampleRate;
        _this->resamp.stop();
        _this->resamp.setOutSamplerate(_this->audioSampleRate);
        _this->resamp.start();
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo;

    dsp::demod::PI4DQPSK mainDemodulator;
    dsp::routing::Splitter<dsp::complex_t> constDiagSplitter;
    dsp::stream<dsp::complex_t> constDiagStream;
    dsp::buffer::Reshaper<dsp::complex_t> constDiagReshaper;
    dsp::sink::Handler<dsp::complex_t> constDiagSink;
    TetraConstellationView constView;
    bool constDetached = false;
    bool compOriginOffset = true;    // edition default: display without I/Q offset
    bool afcEnabled = true;     // edition default
    bool afcAnchorValid = false;
    double afcTrackT = 0.0;     // last time the FLL was not narrowed (AFC waits 2 s after narrowing)
    double tunedCenter = 0.0, tunedOffset = 0.0;   // last tuning seen by extraLoops (retune: demodulator reset)
    double afcAnchor = 0.0, afcLastSet = 0.0;
    std::string afcStatus;
    std::chrono::steady_clock::time_point afcLastStep;
    bool autoGain = true;       // edition default
    // 0 level once and hold, 1 follow continuously, 2 automatic: follow while
    // moving (GPS, > 5 km/h), hold when standing (30 s) or without GPS
    int gainMode = 2;
    bool gainHolding = false;   // levelled, gain held
    int gainQuiet = 0;          // evaluations without a step (levelling done after 2)
    float gainHoldSnr = NAN;    // band SNR when the gain was fixed
    std::string gainHoldWarn;   // why re-levelling is advised
    std::string gainHeldAt;     // wall clock time of the levelling
    bool gainMoving = false;
    double gainSpeedAvg = 0.0;
    int gainStillS = 0;
    std::chrono::steady_clock::time_point gainMoveLast;
    std::string gainStatus;
    std::chrono::steady_clock::time_point gainLastStep;
    int gainLastSet = -1;
    SourceGainInterface* ovIf = nullptr;
    long long ovLast = -1;
    uint64_t vemJumpsLast = 0;                 // slot grid jumps of the modulation accuracy already reported
    bool lossThisSecond = false;               // overflow or timing slip since the last alarm check
    uint32_t slipLast = 0;
    std::vector<int> secOrder;                 // menu sections in display order
    int secMoveSrc = -1, secMoveDst = -1;
    bool secMoveAfter = false, secResetReq = false;
    // auto RF gain by SNR: state of the last step and an upper limit found
    bool agcLastUp = false;
    double agcPrevSnr = NAN, agcPrevGainDb = NAN, agcCeilDb = NAN;
    std::chrono::steady_clock::time_point agcCeilT;
    TetraBandMonitor bandMon;
    TetraBandMonitor::Result bandRes;
    std::chrono::steady_clock::time_point bandLast;
    SourceGainInterface* gainLastIf = nullptr;       // gain step auto RF gain last saw / set (detects manual changes)
    bool subsDetached = false;
    bool trafficHideControl = false;
    bool focusSubsWin = false;
    bool netDetached = false;
    bool focusNetWin = false;
    TetraAnalysisTap anaTap;   // declared before its users: destroyed after them
    TetraTxAnalyzer txa;
    bool txaRun = false;
    bool txaDetached = false;
    bool focusTxaWin = false;
    int txaFftIdx = 1;        // 0: 4096, 1: 8192, 2: 16384
    int txaAvg = 20;
    float txaLimit[3] = { -60.0f, -70.0f, -70.0f };   // dBc at 25 / 50 / 75 kHz
    bool txaPowerKnown = false;                         // -36 dBm rule (7.1.3.2)
    float txaPowerDbm = 30.0f;
    int freqRef = 0;   // frequency reference of the SDR: 0 internal, 1 external 10 MHz, 2 calibrated
    bool focusConstWin = false;
    // trends, further carriers, burst analysis (v0.18)
    TetraTrendView trendView;
    FileSelect trendFile { "%ROOT%/tetra_logs", { "TETRA CSV logs", "*.csv" } };
    FileSelect driveFile { "%ROOT%/tetra_logs", { "TETRA CSV logs", "*.csv" } };
    // drive test map
    DriveMapView driveMap;
    std::vector<DrivePoint> drivePts;
    uint64_t driveSeq = (uint64_t)-1;
    bool driveLoaded = false;
    // replay of a loaded drive
    bool replayOn = false, replayPlay = false;
    int replaySpeed = 1;                      // 1x, 10x, 60x
    double replayT = 0;                       // seconds since the first sample
    std::chrono::steady_clock::time_point replayLast;
    std::vector<DrivePoint> replayPts;        // the drive up to the replay time
    std::string driveLoadedPath, driveLoadErr;
    bool gpsDlgOpen = false, siteDlgOpen = false;
    double siteEdLat = 0, siteEdLon = 0;
    std::mutex driveReqMtx;
    std::string driveLoadReq, driveSiteReq;
    std::atomic<int> drivePtsShown { 0 };
    // map tiles under the drive map
    std::vector<tiles::Provider> mapProviders;
    tiles::Provider testProvider;
    std::string mapTileKey;   // "" off, provider key, "saved:<folder>", "test" (debug command)
    std::vector<mapstore::SavedMap> savedMaps;
    std::vector<tiles::Provider> savedProviders;
    MapBuilder mapBuilder;
    bool mapsDlgOpen = false, mapBuilderWasBusy = false;
    char mkName[64] = "";
    int mkSrc = 0, mkCentre = 0, mkAreaMode = 0, mkZ = 15, mkDelete = -1;
    double mkLat = 0, mkLon = 0, mkR = 10, mkW = 20, mkH = 20;
    TileLayer mapTiles;
    std::string tileReq;
    std::atomic<int> mapTexShown { 0 };
    std::string exportLast, exportRaw;
    bool exportOk = true;
    std::atomic<bool> mapImgReq { false };
    double exportNoticeT = -100.0;
    std::string trendFileError;
    std::mutex trendReqMtx;
    std::string trendLoadReq;   // debug: open this CSV log in the GUI thread
    int trendTabReq = -1;       // debug: select this trends tab
    bool trendDetached = false, focusTrendWin = false;
    bool measDetached = false, focusMeasWin = false;
    bool gpsDetached = false, focusGpsWin = false;
    struct LayoutRect { float r[4]; };
    std::map<std::string, LayoutRect> layoutRects;   // tiles of the active layout preset (fractions of the work area)
    int layoutFrames = 0;
    TetraCarrierMonitor carrierMon;
    bool carrDetached = false, focusCarrWin = false;
    TetraBurstAnalyzer burstAn;
    TetraClockCal clockCal;       // internal clock of the SDR against its reference (requested by the source)
    TetraBurstSettings burstSt;
    bool burstRun = false;
    bool burstDetached = false, focusBurstWin = false;
    std::atomic<double> pendingCarrierHz { 0.0 };
    TetraChannelAnalyzer chanAn;
    TetraVemAnalyzer vemAn;
    TetraDmoReceiver dmoRx;
    TetraM17Receiver m17Rx;
    M17StationMap m17Map;
    m17::EyeData m17Eye;                // eye diagram / histogram shown (copy of the receiver's)
    uint64_t m17EyeSerial = 0;
    int radioStd = 0;         // standard on the VFO frequency: 0 TETRA, 1 M17, 2 FM, 3 DMR, 4 C4FM, 5 P25, 6 NXDN
    bool m17Voice = true;     // M17: play the speech (Codec 2)
    int m17Can = -1;          // M17: play only this channel access number (-1: all)
    bool m17PowerKnown = false;   // M17 transmitter under test: power at its antenna known (EN 300 113 dBm limits)
    float m17PowerDbm = 30.0f;
    TetraFmReceiver fmRx;
    fm::Spectrum fmSpec;                // spectrum of the modulation shown (copy of the receiver's)
    int fmRaster = 0;                   // channel separation: 0 12.5 kHz, 1 25 kHz
    bool fmVoice = true;                // FM: play the speech
    bool fmBase = false;                // transmitter under test is a base station (repeater)
    bool fmStdTone = false;             // test tone at the microphone as in EN 300 086
    bool fmPowerKnown = false;          // its power at the antenna known (EN 300 086 dBm limit)
    float fmPowerDbm = 37.0f;
    TetraDmrReceiver dmrRx;
    fsk4::EyeData dmrEye;               // eye diagram / histogram shown (copy of the receiver's)
    uint64_t dmrEyeSerial = 0;
    bool dmrVoice = true;               // DMR: play the speech
    int dmrSlot = 0;                    // of time slot 1 or 2 only; 0: the first one on the air
    bool dmrPowerKnown = false;         // DMR transmitter under test: power at its antenna known (dBm limits)
    float dmrPowerDbm = 37.0f;
    TetraYsfReceiver ysfRx;
    fsk4::EyeData ysfEye;               // eye diagram / histogram shown (copy of the receiver's)
    uint64_t ysfEyeSerial = 0;
    bool ysfVoice = true;               // C4FM: play the speech
    bool ysfPowerKnown = false;         // C4FM transmitter under test: power at its antenna known (dBm limits)
    float ysfPowerDbm = 37.0f;
    TetraP25Receiver p25Rx;
    fsk4::EyeData p25Eye;               // eye diagram / histogram shown (copy of the receiver's)
    uint64_t p25EyeSerial = 0;
    bool p25Voice = true;               // P25: play unencrypted speech
    bool p25PowerKnown = false;         // P25 transmitter under test: power at its antenna known (more than 6 W or not)
    float p25PowerDbm = 37.0f;
    TetraNxdnReceiver nxdnRx;
    fsk4::EyeData nxdnEye;              // eye diagram / histogram shown (copy of the receiver's)
    uint64_t nxdnEyeSerial = 0;
    bool nxdnVoice = true;              // NXDN: play unencrypted speech
    bool nxdnPowerKnown = false;        // NXDN transmitter under test: power at its antenna known (more than 6 W or not)
    float nxdnPowerDbm = 37.0f;
    int dmoMode = 0;          // operating mode of the decoder: 0 Auto (TMO and DMO), 1 TMO only, 2 DMO
    // DM transmitter under test (EN 300 396-2 6.4.3.2, 6.4.6): power class 4, 4L, 5 or 5L
    // (other limits), transmit power at the antenna for the -36 dBm rule
    bool dmoClass45 = false;
    bool dmoPowerKnown = false;
    float dmoPowerDbm = 12.6f;
    double dmoUnlockedT = 0.0;   // ImGui time when the decoder was last not locked (Auto mode pause)
    bool vemRun = true;
    bool chanRaster = true;   // 25 kHz channel boundaries around the TETRA channel in the spectrum
    bool vfoLocked = false;   // no mouse tuning of the TETRA VFO (drag pans the view)
    bool snapCarrier = true;  // a mouse tune lands on the centre of the nearest carrier
    bool snapMouseDown = false, snapPending = false;
    double snapStartFreq = 0.0, snapClickOffset = 0.0;
    std::chrono::steady_clock::time_point snapReqTime;
    std::string snapStatus;
    bool startViewDone = false;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    bool mpRun = false, mpDetached = false, focusMpWin = false;
    int mpMem = 1;
    TetraEvalView evalView;
    std::string evalFile;
    TetraAlarmSettings alarmSt;
    TetraAlarms alarms;
    time_t lastAlarmT = 0;
    char reportNotes[256] = "";
    std::string reportPath;
    std::atomic<bool> reportReq { false };
    std::mutex reportMtx;
    std::string reportResult;
    std::string burstStatus;
    std::mutex dbgMtx;
    int dbgCarr[3] = { 0, 0, 0 };
    int dbgAlarmTotal = 0;
    int soloReq = -1, soloFrames = 0;
    float soloRect[4] = { 380, 40, 820, 760 };
    bool dbgAlarmActive = false;
    EventHandler<ImGuiContext*> windowDrawHandler;

    dsp::stream<dsp::complex_t> demodStream;

    dsp::DQPSKSymbolExtractor symbolExtractor;
    dsp::BitUnpacker bitsUnpacker;

    dsp::sink::Handler<uint8_t> demodSink;

    dsp::osmotetradec osmotetradecoder;

    EventHandler<float> srChangeHandler;
    dsp::AudioDecoupler audioDecoupler;
    dsp::multirate::RationalResampler<float> resamp;
    dsp::convert::MonoToStereo outconv;
    SinkManager::Stream stream;
    double audioSampleRate = 48000.0;


    int decoder_mode = 0;

    bool constellation8 = true;
    bool hamMode = true; // amateur radio duplex table (default); ETSI table otherwise
    bool stationsOn = true;   // stations list, name lists, stations CSV (own or amateur radio networks)
    // softkey column: key height, compact view selection and the counts of the
    // last frame (the column never scrolls)
    float softH = 34.0f;
    bool softCompact = false;
    // Measure side column: plot height of the mini trends, heights of the other parts (last frame)
    float miniH = 0.0f, miniFixedH = 0.0f, lastResH = 0.0f, measTableH = 0.0f, measNotesH = 0.0f;
    // main view: available height, height used by the flexible plot, other parts per view (last frame)
    float mainFlexAvail = 0.0f, mainFlexUsed = 0.0f;
    float mainFlexRest[16] = {};
    // instrument view: current page of each paged list
    std::map<std::string, int> listPages;
    // windows that would scroll (last frame), for the headless test
    std::mutex overflowMtx;
    std::string overflowList;
    std::string overflowText() { std::lock_guard<std::mutex> lck(overflowMtx); return overflowList; }
    // trends view: height of the note and timeslot table below the panels, shown in the last frame
    float trTsH = 0.0f;
    bool trTsShown = true;
    int softCount = 0, softGroups = 0;
    bool softDry = false;   // dry run of the softkey column: only count keys and group headings
    int hamTable[8][16];
    std::string hamTableStatus;
    TetraSubscriberTable subscribers;
    NmeaGps gps;
    std::string gpsPort;
    int gpsBaud = 9600;
    std::vector<sports::Port> ports;     // serial ports with the device behind them (serial_ports.h)
    bool portsAll = false;               // lists: all serial ports instead of the fitting ones (not saved)
    PeiRadio pei;
    std::string peiPort;
    int peiBaud = 9600;
    RadioMeasStream rstream;
    std::string rstreamPort;
    int posSource = 0;   // 0 GPS mouse, 1 the radio's GPS over the PEI
    PeiRadio::PingConfig pingCfg;   // SDS ping (switched on only by the user)
    char atConsoleBuf[260] = {};    // AT console: input line
    uint64_t atConsoleVer = ~0ull;  // AT console: shown version of the list
    bool atConsoleFollow = false;   // AT console: scroll to the newest line
    bool atConsoleOpen = false;     // AT console window open (not saved)
    PeiRadio::MsgConfig msgCfg;     // messenger (switched on only by the user)
    bool msgLog = false;            // messages in the drive file: only by explicit choice, off at every start
    bool msgOpen = false;
    bool topItemsSet = false;   // GPS / radio items registered in the top bar
    int msgPid = 130;
    bool msgReport = false;
    std::string msgPeer, msgSendErr;
    bool msgPeerGroup = false, msgNewGroup = false;
    std::pair<std::string, bool> msgDelAsk;   // conversation to delete (question open)
    std::vector<BookEntry> msgBook;
    char msgBookName[48] = "";
    static constexpr const char* MSG_BROADCAST = "16777215";   // GSSI FFFFFF hex: all (broadcast)
    char msgNewBuf[24] = "";
    char msgBuf[4096] = "";
    std::vector<pei::ChatMsg> msgList;
    uint64_t msgSeenVer = ~0ull, msgCacheVer = 0;
    std::chrono::steady_clock::time_point msgCacheAt;
    std::map<std::string, uint32_t> msgRead;   // last read message per conversation
    std::map<uint32_t, int> msgLogged;         // state of each message when last looked at

    // position of the drive test from the chosen source
    bool posRunning() { return posSource == 1 ? pei.isRunning() : gps.isRunning(); }
    GpsFix posFix() {
        if (posSource == 1) { return pei.isRunning() ? pei.getFix() : GpsFix(); }
        return gps.isRunning() ? gps.get() : GpsFix();
    }
    CoverageMapExporter mapExport;
    int mapMetric = 0;
    // instrument UI (test version)
    bool instUi = true;           // false = classic layout (tiles / everything in the menu)
    bool instActive = false;      // panels of the instrument UI are registered
    int instMode = 0, instView = 1;
    std::atomic<uint64_t> frameCount{ 0 };   // per-frame work runs (debug "inst state")
    float instSideW = 700.0f, instBottomH = 260.0f;   // px (saved without the UI scale)
    float instTopH = 0.0f, instMsgH = 0.0f;
    bool instTopReg = false, instMsgReg = false, instDirty = false;
    int instMainCur = -1;
    int instWorst = 0;            // worst assessment of the last drawn table (message line)
    std::string instWorstText;
    bool settingsOpen = false;
    int settingsPage = 0;
    float setSpacing[21] = {};   // line spacing per settings page (0: not measured yet)
    float setSpacingAvail[21] = {};   // page height it was measured for
    float setSpacingUsed[21] = {};    // page content height in the last frame
    float setSpacingUsedSp[21] = {};  // and the spacing it was drawn with
    // main area of Monitor / Measure: 0 the view, 1 cell details, 2 events (softkeys)
    int instPage = 0;
    int cellSubPage = 0;     // cell details: 0 cell, 1 cell parameters, 2 network broadcast, 3 CRC (narrow)
    bool rfOpen = false;     // RF / Gain window (instrument UI)
    // I/Q recording softkey (recorder module): state of the last frame, request of "inst iqrec"
    RecorderStatus iqRec;
    std::atomic<bool> iqRecOn{ false }, iqRecAvail{ false };
    // audio recording with the drive (GUI thread, except the requests of "inst")
    VoiceRecorder voiceRec;
    bool voiceRecOn = false;
    std::string voiceRecGroups;
    std::vector<uint32_t> voiceRecFilter;
    std::string voiceRecLog, voiceRecFailedLog;
    std::atomic<int> voiceRecReq{ 0 }, logReq{ 0 };
    std::mutex voiceReqMtx;
    std::string voiceGroupsReq;
    bool voiceGroupsReqSet = false;
    std::atomic<int> iqRecReq{ 0 };
    std::string recorderErr;
    // message line notice "... saved: file  [Open folder]"
    std::string fileNoticeText, fileNoticeFolder, fileNoticeLog;
    std::chrono::steady_clock::time_point fileNoticeT;
    bool fileNoticeOn = false, fileNoticeLogging = false, fileNoticeRec = false;
    uint64_t fileNoticePackDone = 0;   // packings of the recorder seen (RecorderStatus::packDone)
    std::atomic<bool> fileNoticeShown{false};   // for "inst state" (HTTP thread)
    bool instLeftReg = false;   // content column registered as left panel
    int instViewSeen = -1;      // mode*100+view last seen (an analysis starts with its view)
    // burst, multipath and TX analysis run only while their view is shown: all of
    // them at once load the CPU so much that the decoder can lose its lock
    void instViewEntered(int v) {
        if (v == IV_BURST && !burstRun) { burstRun = true; saveBurstConfig(); }
        if (v == IV_MP && !mpRun) { mpRun = true; saveMpConfig(); }
        if (v == IV_TXA && !txaRun) { txaRun = true; saveTxaConfig(); }
    }
    void instViewLeft(int v) {
        if (v == IV_BURST && burstRun) { burstRun = false; saveBurstConfig(); }
        if (v == IV_MP && mpRun) { mpRun = false; saveMpConfig(); }
        if (v == IV_TXA && txaRun) { txaRun = false; saveTxaConfig(); }
    }
    float instLeftW = 0.0f;
    std::atomic<bool> settingsCloseReq{ false };   // debug "inst settings -1"
    struct AlignRef { bool set = false; time_t t = 0; double hz = NAN, evm = NAN, iq = NAN, ph = NAN, am = NAN, acp = NAN; };
    AlignRef alignRef;
    bool alignDelta = true, alignHold = false, alignMs = false;
    TetraMeasSnapshot alignHoldSnap;
    std::vector<TileCfg> tiles;   // tile column right of the waterfall, top to bottom
    float tileColW = 440.0f;      // px (saved without the UI scale)
    bool tileBottom = false;      // Stations & Traffic as a strip below the waterfall
    float tileBottomH = 220.0f;
    int tilePreset = 0;
    int tilesMigrate = 0;
    bool tilesDirty = false, sideRegistered = false, bottomRegistered = false;
    int touchTab = 0, touchStepIdx = 2;
    std::atomic<int> layoutReq { -1 };
    // "Listen to": which voice call goes to the loudspeaker
    struct ListenEntry { uint32_t ssi; bool group; };
    int listenMode = 0;           // 0 auto, 1 one timeslot, 2 priority list
    int listenTs = 2;
    bool listenOthers = true;     // priority list: other calls when no listed one is active
    bool listenMuteEnc = true;    // encrypted calls are not played (noise)
    std::vector<ListenEntry> listenList;
    // "Playing": current and last transmission (GUI thread)
    struct PlayInfo {
        bool valid = false;
        int ts = 0;
        uint32_t group = 0, talker = 0;   // group: called group, or the called ISSI of an individual call (0 = unknown)
        bool individual = false;
        double start = 0.0, lastVoice = 0.0;
        uint32_t ok0 = 0, bad0 = 0, ok = 0, bad = 0;   // speech burst counters at the start / now
    };
    static constexpr double PLAY_HANG_S = 2.0;
    struct SimPlay { int mode = 0, ts = 0; uint32_t group = 0, talker = 0, ok = 0, bad = 0; double sec = 0; bool fresh = false; };
    SimPlay simPlay;              // debug command sim_play (tests, manual screenshots)
    std::mutex simPlayMtx;
    double simPlayT0 = 0.0;
    PlayInfo play, playLast;
    uint32_t playSeenOk = 0, playSeenBad = 0, playCallGroup = 0;
    double playCallStart = 0.0, playLastVoiceAny = -1e9;
    int playMode = 2;
    float playModeAtW = -1.0f, playMaxH = 0.0f, playMaxHAtW = -1.0f;
    int listenMutedEnc = 0;           // "Mute encrypted" is muting speech: 1 encrypted call, 2 encryption unknown
    int listenUnknownMask = 0;        // timeslots with traffic muted only because the encryption is unknown
    bool listenUnkPlay[4] = { false, false, false, false };   // "Play anyway" given for that timeslot
    double listenUnkLast[4] = { 0, 0, 0, 0 };                  // last traffic seen on it (s)
    static constexpr double LISTEN_UNK_HANG_S = 10.0;          // traffic pause that ends "Play anyway"
    void listenPlayAnyway() {
        for (int ts = 1; ts <= 4; ts++) {
            if (listenUnknownMask & (1 << (ts - 1))) { listenUnkPlay[ts - 1] = true; listenUnkLast[ts - 1] = playNow(); }
        }
    }
    double listenMutedEncT = -1e9;
    uint32_t listenAddSsi = 0;
    bool listenAddGroup = true;
    TetraPropagationView propView;
    RadioIdDb radioid;
    float levelCalDb = 0.0f;
    float levelCalGainDb = NAN;   // RF gain (dB) when the calibration was entered
    float levelCalEff = 0.0f;     // calibration corrected by the gain change since then
    FolderSelect logFolder;
    ExternalOpener opener;
    std::string manualLabelSet;   // label of the manual button in the top bar (empty: not registered)
    std::string logError;
    TetraMeasurements meas;
    audio_quality::Live aqLive;
    audio_quality::CalWizard aqWiz;
    std::vector<audio_quality::Calibration> aqCals;   // saved calibrations (config "audioQuality.calibrations")
    int aqWizSel = -1;                                // step selected on the result page
    std::mutex aqReqMtx;
    std::vector<std::string> aqReqs;                  // "inst aqcal ..." requests
    bool aqRecommend = true, aqCsv = false;
    uint32_t aqAddIssi = 0;   // ISSI added in the settings (row shown before a type is entered)
    bool aqFocus = false;
    int rotIdx = 0;
    int duplexEditTable = 0;


    //Sequences from osmo-tetra-sq5bpf source
    /* 9.4.4.3.2 Normal Training Sequence */
    static const constexpr uint8_t training_seq_n[22] = { 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0 };
    static const constexpr uint8_t training_seq_p[22] = { 0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0 };
    static const constexpr uint8_t training_seq_q[22] = { 1,0, 1,1, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 1,0, 1,1, 0,1 };
    static const constexpr uint8_t training_seq_N[33] = { 1,1,1, 0,0,1, 1,0,1, 1,1,1, 0,0,0, 1,1,1, 1,0,0, 0,1,1, 1,1,0, 0,0,0, 0,0,0 };
    static const constexpr uint8_t training_seq_P[33] = { 1,0,1, 0,1,1, 1,1,1, 1,0,1, 0,1,0, 1,0,1, 1,1,0, 0,0,1, 1,0,0, 0,1,0, 0,1,0 };

    /* 9.4.4.3.3 Extended training sequence */
    static const constexpr uint8_t training_seq_x[30] = { 1,0, 0,1, 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0, 0,0, 1,1 };
    static const constexpr uint8_t training_seq_X[45] = { 0,1,1,1,0,0,1,1,0,1,0,0,0,0,1,0,0,0,1,1,1,0,1,1,0,1,0,1,0,1,1,1,1,1,0,1,0,0,0,0,0,1,1,1,0 };

    /* 9.4.4.3.4 Synchronization training sequence */
    static const constexpr uint8_t training_seq_y[38] = { 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1 };
    uint8_t tsfind_buffer[45];
    bool tsfound = false;
    int symsbeforeexpire = 0;

    char hostname[1024];
    int port = 8355;

    std::shared_ptr<net::Socket> conn;

};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/tetra_demodulator_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new TetraDemodulatorModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (TetraDemodulatorModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
