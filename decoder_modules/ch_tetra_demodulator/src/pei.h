#pragma once
// TETRA radio on its Peripheral Equipment Interface (PEI, ETSI EN 300 392-5)
// as an additional source for drive tests: registration state, location area
// and network (+CREG), cell broadcast (+CTBCT), operating mode (+CTOM) and
// the radio's own identity (+CNUMF). Only standard AT commands are used.
//
// The radio appears as a serial port: COMx on Windows (driver of the radio
// maker), /dev/ttyUSB* on Linux (vendor-class USB interfaces, bound to the
// usbserial "generic" driver by the udev rule in docs/udev) or /dev/ttyACM*.
// The port is opened in its own thread. Nothing is ever sent that makes the
// radio transmit: only queries and the switch-on of unsolicited +CREG reports.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gps.h"
#include "serial_port.h"

struct PeiState {
    bool running = false;    // port open
    bool connected = false;  // the radio answered within the last 25 s
    bool tetra = false;      // +GCAP answered "TETRA"
    int regStat = -1;        // +CREG <Reg stat> (EN 300 392-5 6.17.46), -1 unknown
    int la = -1;             // location area (6.17.30), -1 unknown / not registered
    int mcc = -1, mnc = -1;  // from the MNI (6.17.36), -1 unknown
    std::string mni;         // as sent by the radio
    int aiMode = -1;         // +CTOM <AI mode> (6.17.4), -1 unknown
    std::string bsService;   // +CTBCT <BS service> (hex, 6.17.7)
    int secClass = -1;       // +CTBCT <Security information> (6.17.52): 0 class 1 ... 2 class 3
    std::string itsi;        // +CNUMF num type 0
    std::string lastError;   // last "+CME ERROR" / "ERROR" with the command
    double ageS = 1e9;       // seconds since the last line from the radio
    // position from the radio's GPS receiver (+GPSPOS, manufacturer command, polled once per second
    // when the radio is the position source); speed and course derived from consecutive positions
    bool gpsAnswered = false; // the radio answered +GPSPOS at least once (with or without a fix)
    GpsFix gps;

    bool registered() const { return regStat == 1 || regStat == 5; }
};

namespace pei {
    // <Reg stat> as text (EN 300 392-5 6.17.46)
    inline const char* regText(int s) {
        switch (s) {
        case 0: return "searching";
        case 1: return "registered, home network";
        case 2: return "not registered, no network";
        case 3: return "system reject";
        case 4: return "unknown";
        case 5: return "registered, visited network";
        default: return "-";
        }
    }

    inline const char* aiModeText(int m) {
        switch (m) {
        case 0: return "TMO";
        case 1: return "DMO";
        case 2: return "TMO + DMO watch";
        case 3: return "DMO + TMO watch";
        case 4: return "TMO and DMO";
        case 5: return "DMO gateway";
        case 6: return "DMO repeater";
        default: return "-";
        }
    }

    // MNI digits -> MCC/MNC. The standard gives 7 digits (MCC 3, MNC 4) or,
    // extended, 9 (MCC 4, MNC 5) (EN 300 392-5 6.17.36 and 6.5.3). Some radios
    // send 8 digits (MCC 3, MNC 5) unless "7 digit MNI" is set in their codeplug.
    inline bool splitMni(const std::string& d, int& mcc, int& mnc) {
        for (char c : d) { if (c < '0' || c > '9') { return false; } }
        size_t m;
        if (d.size() == 7 || d.size() == 8) { m = 3; }
        else if (d.size() == 9) { m = 4; }
        else { return false; }
        mcc = atoi(d.substr(0, m).c_str());
        mnc = atoi(d.substr(m).c_str());
        return true;
    }

    inline std::string trim(const std::string& s) {
        size_t a = s.find_first_not_of(" \t"), b = s.find_last_not_of(" \t");
        return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
    }

    // "N: 48_08.2200" / "E: 011_34.5000" (degrees_minutes) or "N: 4808.2200" (ddmm.mmmm) -> degrees
    inline bool gpsCoord(const std::string& f, double& deg) {
        std::string s = trim(f);
        if (s.empty()) { return false; }
        char h = s[0];
        if (h != 'N' && h != 'S' && h != 'E' && h != 'W') { return false; }
        size_t c = s.find(':');
        std::string v = trim(c == std::string::npos ? s.substr(1) : s.substr(c + 1));
        if (v.empty()) { return false; }
        size_t u = v.find('_');
        double d, m;
        if (u != std::string::npos) {
            d = atof(v.substr(0, u).c_str());
            m = atof(v.substr(u + 1).c_str());
        }
        else {
            double x = atof(v.c_str());
            d = std::floor(x / 100.0);
            m = x - d * 100.0;
        }
        if (m < 0 || m >= 60) { return false; }
        deg = d + m / 60.0;
        if (h == 'S' || h == 'W') { deg = -deg; }
        return true;
    }

    inline std::vector<std::string> fields(const std::string& s) {
        std::vector<std::string> f;
        size_t start = 0;
        while (true) {
            size_t p = s.find(',', start);
            f.push_back(trim(s.substr(start, p == std::string::npos ? std::string::npos : p - start)));
            if (p == std::string::npos) { break; }
            start = p + 1;
        }
        return f;
    }
}

class PeiRadio {
public:
    ~PeiRadio() { stop(); }

    bool start(const std::string& port, int baud) {
        stop();
        {
            std::lock_guard<std::mutex> lck(mtx);
            error.clear();
            st = PeiState();
            lastLine = std::chrono::steady_clock::time_point();
            lastFix = std::chrono::steady_clock::time_point();
            line.clear();
            pending.clear();
            cnumfNext = false;
        }
        if (!openPort(port, baud)) { return false; }
        running = true;
        worker = std::thread(&PeiRadio::run, this);
        return true;
    }

    void stop() {
        running = false;
        if (worker.joinable()) { worker.join(); }
        closePort();
    }

    bool isRunning() { return running.load(); }

    std::string getError() {
        std::lock_guard<std::mutex> lck(mtx);
        return error;
    }

    PeiState get() {
        std::lock_guard<std::mutex> lck(mtx);
        PeiState s = st;
        s.running = running;
        if (lastFix.time_since_epoch().count() != 0) {
            s.gps.ageS = std::chrono::duration<double>(std::chrono::steady_clock::now() - lastFix).count();
        }
        if (lastLine.time_since_epoch().count() != 0) {
            s.ageS = std::chrono::duration<double>(std::chrono::steady_clock::now() - lastLine).count();
        }
        s.connected = s.running && s.ageS < 25.0;
        if (!s.connected) { s.regStat = -1; s.la = -1; }   // nothing known without the radio
        return s;
    }

    // ---- parsing (public for tests) ----
    void feed(const char* data, size_t len) {
        for (size_t i = 0; i < len; i++) {
            char c = data[i];
            if (c == '\r' || c == '\n') {
                if (!line.empty()) { parseLine(line); }
                line.clear();
            }
            else if (line.size() < 200) { line += c; }
            else { line.clear(); }
        }
    }

    // the command the reply belongs to (for error texts), set by the worker
    void sent(const std::string& cmd) {
        std::lock_guard<std::mutex> lck(mtx);
        pending = cmd;
        if (cmd == "AT+CNUMF?") { cnumfNext = false; }
    }

    // true while a command waits for its final result code
    bool busy() {
        std::lock_guard<std::mutex> lck(mtx);
        return !pending.empty();
    }

    // poll the radio's GPS position once per second (radio as position source)
    void setGpsPoll(bool on) { gpsPoll = on; }

    // position like the GPS mouse: valid while the last fix is younger than 5 s
    GpsFix getFix() {
        PeiState s = get();
        GpsFix f = s.gps;
        f.connected = s.connected && s.gpsAnswered;
        if (!s.connected || f.ageS > 5.0) { f.valid = false; }
        return f;
    }

private:
    void parseLine(const std::string& raw) {
        std::string s = pei::trim(raw);
        if (s.empty()) { return; }
        std::lock_guard<std::mutex> lck(mtx);
        lastLine = std::chrono::steady_clock::now();
        auto after = [&](const char* tag) { return pei::trim(s.substr(strlen(tag))); };
        if (s.rfind("AT", 0) == 0) { return; }   // command echo
        if (s == "OK") { pending.clear(); cnumfNext = false; return; }
        if (s == "ERROR" || s.rfind("+CME ERROR:", 0) == 0) {
            if (pending == "AT+GPSPOS?") {
                // "not supported" while the receiver has no fix: no position, not a fault
                st.gpsAnswered = true;
                st.gps.valid = false;
            }
            else if (!pending.empty()) { st.lastError = pending + ": " + s; }   // not the answer to the bare CR
            pending.clear();
            cnumfNext = false;
            return;
        }
        if (s.rfind("+GCAP:", 0) == 0) {
            st.tetra = after("+GCAP:").rfind("TETRA", 0) == 0;
            return;
        }
        if (s.rfind("+CREG:", 0) == 0) {
            std::string v = after("+CREG:");
            if (v.empty() || v[0] == '(') { return; }   // test command reply: supported values
            auto f = pei::fields(v);
            st.regStat = atoi(f[0].c_str());
            st.la = (f.size() > 1 && !f[1].empty()) ? atoi(f[1].c_str()) : -1;
            if (f.size() > 2 && !f[2].empty()) {
                int mcc, mnc;
                st.mni = f[2];
                if (pei::splitMni(f[2], mcc, mnc)) { st.mcc = mcc; st.mnc = mnc; }
            }
            if (!st.registered()) { st.la = -1; }   // LA only valid when registered (6.17.30)
            return;
        }
        if (s.rfind("+CTBCT:", 0) == 0) {
            auto f = pei::fields(after("+CTBCT:"));
            if (f.size() >= 3) {
                // its LA is not taken: the LA column follows +CREG, which is only valid when registered
                st.bsService = f[1];
                st.secClass = f[2].empty() ? -1 : atoi(f[2].c_str());
            }
            return;
        }
        if (s.rfind("+GPSPOS:", 0) == 0) {
            // +GPSPOS: hh:mm:ss,N: dd_mm.mmmm,E: ddd_mm.mmmm,<n> (last field: satellites, as observed)
            auto f = pei::fields(after("+GPSPOS:"));
            st.gpsAnswered = true;
            double lat, lon;
            if (f.size() >= 3 && pei::gpsCoord(f[1], lat) && pei::gpsCoord(f[2], lon) && std::fabs(lat) <= 90 && std::fabs(lon) <= 180) {
                auto now = std::chrono::steady_clock::now();
                GpsFix& g = st.gps;
                if (g.valid && lastFix.time_since_epoch().count() != 0) {
                    double dt = std::chrono::duration<double>(now - lastFix).count();
                    double dN = (lat - g.lat) * 111195.0, dE = (lon - g.lon) * 111195.0 * std::cos(lat * M_PI / 180.0);
                    double dist = std::sqrt(dN * dN + dE * dE);
                    if (dt > 0.5 && dt < 5.0) {
                        g.speedKmh = dist / dt * 3.6;
                        if (dist > 1.0) { g.courseDeg = std::fmod(std::atan2(dE, dN) * 180.0 / M_PI + 360.0, 360.0); }
                    }
                }
                else { g.speedKmh = 0.0; }
                g.lat = lat;
                g.lon = lon;
                g.valid = true;
                g.sats = f.size() >= 4 ? atoi(f[3].c_str()) : 0;
                g.quality = 1;
                g.utc.clear();
                for (char c : f[0]) { if (c >= '0' && c <= '9') { g.utc += c; } }
                lastFix = now;
            }
            else { st.gps.valid = false; }
            return;
        }
        if (s.rfind("+CTOM:", 0) == 0) {
            std::string v = after("+CTOM:");
            if (!v.empty() && v[0] != '(') { st.aiMode = atoi(v.c_str()); }
            return;
        }
        if (s.rfind("+CNUMF:", 0) == 0) {
            // first identity on the same line, further ones on the following lines
            auto f = pei::fields(after("+CNUMF:"));
            if (f.size() >= 2 && f[0] == "0") { st.itsi = f[1]; }
            cnumfNext = true;
            return;
        }
        if (cnumfNext) {
            auto f = pei::fields(s);
            if (f.size() >= 2 && f[0] == "0") { st.itsi = f[1]; }
        }
    }

    void setError(const std::string& e) {
        std::lock_guard<std::mutex> lck(mtx);
        error = e;
    }

    SerialPort sp;

    bool openPort(const std::string& port, int baud) {
        if (sp.open(port, baud)) { return true; }
        setError(sp.error());
        return false;
    }
    int readSome(char* buf, int n) { return sp.readSome(buf, n); }
    bool writeAll(const std::string& s) { return sp.writeAll(s); }
    void closePort() { sp.close(); }

    void run() {
        using clk = std::chrono::steady_clock;
        // A bare CR first: clears whatever is left in the radio's input buffer
        // (otherwise the first command is answered with a syntax error).
        std::deque<std::string> queue = { "", "AT+GCAP", "AT+CREG=2", "AT+CREG?", "AT+CTOM?", "AT+CTBCT?", "AT+CNUMF?" };
        auto lastPoll = clk::now();
        auto lastGpsPoll = clk::now();
        auto sentAt = clk::now();
        bool waiting = false;
        char buf[256];
        while (running) {
            int n = readSome(buf, sizeof(buf));
            if (n < 0) {
                setError("Radio disconnected");
                running = false;
                break;
            }
            if (n > 0) { feed(buf, (size_t)n); }
            auto now = clk::now();
            if (waiting && (!busy() || now - sentAt > std::chrono::seconds(3))) {
                waiting = false;
                sent("");   // timeout: forget the command
            }
            // position once per second when the radio is the position source
            if (gpsPoll && queue.empty() && !waiting && now - lastGpsPoll > std::chrono::seconds(1)) {
                queue.push_back("AT+GPSPOS?");
                lastGpsPoll = now;
            }
            // keep-alive: registration state and cell broadcast every 10 s
            if (queue.empty() && now - lastPoll > std::chrono::seconds(10)) {
                queue.push_back("AT+CREG?");
                queue.push_back("AT+CTBCT?");
                queue.push_back("AT+CTOM?");
                lastPoll = now;
            }
            if (!waiting && !queue.empty()) {
                std::string cmd = queue.front();
                queue.pop_front();
                if (cmd.empty()) {
                    writeAll("\r");
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                    continue;
                }
                sent(cmd);
                if (!writeAll(cmd + "\r")) {
                    setError("Cannot write to the radio");
                    running = false;
                    break;
                }
                sentAt = clk::now();
                waiting = true;
            }
        }
    }

    std::atomic<bool> running { false };
    std::thread worker;
    std::mutex mtx;
    PeiState st;
    std::string error;
    std::string line;
    std::string pending;
    bool cnumfNext = false;
    std::chrono::steady_clock::time_point lastLine;
    std::chrono::steady_clock::time_point lastFix;
    std::atomic<bool> gpsPoll { false };
};
