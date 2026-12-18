#pragma once
// TETRA radio on its Peripheral Equipment Interface (PEI, ETSI EN 300 392-5)
// as an additional source for drive tests: registration state, location area
// and network (+CREG), cell broadcast (+CTBCT), operating mode (+CTOM) and
// the radio's own identity (+CNUMF). Only standard AT commands are used.
//
// The radio appears as a serial port: COMx on Windows (driver of the radio
// maker), /dev/ttyUSB* on Linux (vendor-class USB interfaces, bound to the
// usbserial "generic" driver by the udev rule in docs/udev) or /dev/ttyACM*.
// The port is opened in its own thread. Nothing is sent that makes the radio
// transmit (only queries and the switch-on of unsolicited +CREG reports),
// except the SDS ping, which the user switches on explicitly:
//
// SDS ping: a pre-coded status (16 bit, EN 300 392-5 6.17.3 AI service 13)
// to an individual address, by default the radio's own (echo), every n s:
//   AT+CTSDS=13,<0 SSI | 1 TSI>            (6.14.6), the previous setting restored after
//   AT+CMGS=<called party>,16<CR><LF>      (6.13.2) - a short pause (the radio drops data sent at once)
//   <4 hex digits><CtrlZ>
//   -> +CMGS: <SDS instance> / OK           accepted by the radio
//   -> +CMGS: <SDS instance>,4 | 5          sent on the air interface | failed (6.17.51)
//   -> +CTSDSR: <AI service>,<calling>,..,16 <CR><LF><data>   the echo (6.13.3)
// Only values 32768..65535 ("available for network and user specific
// definitions", TS 100 392-2 table 14.72) are sent; 0 would be an emergency.
//
// Messenger (switched on by the user; sending only on the user's command): text
// SDS after TS 100 392-2 clause 29 (sds_msg.h), sent like the ping with
//   AT+CTSDS=12,<0 SSI | 1 TSI>,0,0,0 and AT+CMGS=<called>,<bits> (+CMGS: <inst>,4,<msg ref>).
// Received SDS come as +CTSDSR (6.13.3). The radio passes them to the PEI only as
// set with +CTSP (6.14.4, profile 0 MT only, 1 TE only, 2 both, 6.17.53): while the
// messenger is on, all SDS / SDS-TL entries the radio lists are set to "both", and
// the values read before are written back when it is switched off. The radio also
// changes an entry by itself after sending with that PID over the PEI (seen: 220 -> 1),
// so the table is read again after every message.
//
// AT console (settings, page TETRA radio): commands typed by the user are sent unchanged, one at a
// time when nothing else is under way, and every line up to the final result code is listed.
// Some commands make the radio transmit (ATD, +CMGS) or change its settings (+CTSP, +CTGS).

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gps.h"
#include "sds_msg.h"
#include "serial_port.h"
#include <map>
#include <set>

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
    // SDS ping
    bool pingOn = false;      // switched on (and the radio connected)
    bool pingActive = false;  // a ping is under way
    uint32_t pingSeq = 0;     // number of finished pings since connect
    uint32_t pingOk = 0, pingNoEcho = 0, pingFailed = 0, pingSentOnly = 0;
    int pingLast = -1;        // result of the last finished ping (pei::PING_*), -1 none
    double pingLastMs = NAN;  // its round-trip time to the echo, ms
    std::string pingTarget;   // address actually used
    // messenger
    bool msgOn = false;       // switched on
    bool msgReady = false;    // +CTSP read and set: messages are received
    int msgQueued = 0;        // messages waiting to be sent

    bool registered() const { return regStat == 1 || regStat == 5; }
};

namespace pei {
    // results of an SDS ping
    enum { PING_OK = 0, PING_NO_ECHO = 1, PING_FAILED = 2, PING_SENT = 3 };
    inline const char* pingText(int r) {
        switch (r) {
        case PING_OK: return "ok";
        case PING_NO_ECHO: return "no echo";
        case PING_FAILED: return "failed";
        case PING_SENT: return "sent";
        default: return "-";
        }
    }
    inline const char* pingKey(int r) {
        switch (r) {
        case PING_OK: return "ok";
        case PING_NO_ECHO: return "no_echo";
        case PING_FAILED: return "failed";
        case PING_SENT: return "sent";
        default: return "";
        }
    }
    inline int pingFromKey(const std::string& k) {
        for (int r = 0; r <= PING_SENT; r++) { if (k == pingKey(r)) { return r; } }
        return -1;
    }

    // a message of the messenger (sent or received)
    enum MsgState { M_QUEUED = 0, M_SENDING, M_SENT, M_DELIVERED, M_CONSUMED, M_FAILED, M_RECEIVED };
    inline const char* msgStateKey(int s) {
        static const char* k[] = { "queued", "sending", "sent", "delivered", "consumed", "failed", "received" };
        return s >= 0 && s <= M_RECEIVED ? k[s] : "";
    }
    inline int msgStateFromKey(const std::string& k) {
        for (int i = 0; i <= M_RECEIVED; i++) { if (k == msgStateKey(i)) { return i; } }
        return M_RECEIVED;
    }
    struct ChatMsg {
        uint32_t id = 0;
        bool out = false;
        std::string peer;         // ISSI of the other side, or the GSSI of a group message
        bool group = false;
        std::string from;         // group messages: ISSI of the sender
        int ai = 12;              // AI service: 12 SDS-TL / type 4, 13 status, 9..11 SDS type 1..3
        int pid = -1;             // protocol identifier (type 4)
        bool immediate = false;
        std::string text;         // UTF-8
        bool hasText = false;
        int coding = -1;
        int value = -1;           // status value (ai 13)
        size_t bytes = 0;         // size of data without text
        int state = M_QUEUED;
        int deliveryStatus = -1;  // last delivery status of a report (TS 100 392-2 table 29.16)
        int parts = 1, partsAir = 0, partsDelivered = 0;
        std::vector<int> refs;    // message references of the parts (sent)
        int64_t t = 0;            // unix time (s)
        std::string stamp;        // time stamp of the SwMI, if any
        std::string note;         // error text
    };

    // equal hex strings, upper or lower case
    inline bool sameHex(const std::string& a, const std::string& b) {
        if (a.size() != b.size()) { return false; }
        for (size_t i = 0; i < a.size(); i++) { if (toupper((unsigned char)a[i]) != toupper((unsigned char)b[i])) { return false; } }
        return true;
    }

    // SSI part of an ITSI as +CNUMF gives it (MNI digits followed by 8 SSI digits), "" unknown
    inline std::string ssiOf(const std::string& itsi) {
        if (itsi.size() <= 8) { return itsi; }
        std::string s = itsi.substr(itsi.size() - 8);
        size_t nz = s.find_first_not_of('0');
        return nz == std::string::npos ? std::string("0") : s.substr(nz);
    }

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

    // final result code of a command (V.250 verbose results, +CME ERROR of EN 300 392-5 6.16.3)
    inline bool isFinal(const std::string& s) {
        return s == "OK" || s == "ERROR" || s.rfind("+CME ERROR", 0) == 0 || s == "NO CARRIER" || s == "BUSY" ||
               s == "NO ANSWER" || s == "NO DIALTONE" || s.rfind("CONNECT", 0) == 0;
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
            pingStage = PS_IDLE;
            sdsrNext = false;
            ctsdsSaved.clear();
            restoreCtsds = false;
            lastPing = std::chrono::steady_clock::time_point();
            st.pingOn = ping.on;
            // messenger: the history stays, the radio's +CTSP is read again
            msgStage = MS_IDLE;
            for (auto& j : outbox) { failMsg(j.msgId, "radio reconnected"); }
            outbox.clear();
            st.msgOn = msg.on;
            ctspCheck = msg.on;
            ctspRead = ctspNext = ctspHaveSaved = false;
            ctspNow.clear();
            ctspSaved.clear();
            cmgsTested = false;
            sdsrAi = -1;
            consoleQ.clear();
            consoleSending.clear();
            consoleActive = false;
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
            else if (line.size() < 2600) { line += c; }   // SDS data lines: up to 2 x 2047 bits in hex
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

    // ---- AT console ----
    // queue a command typed by the user (one line; control characters are removed)
    bool sendConsole(const std::string& cmd) {
        std::string c;
        for (char ch : cmd) { if ((unsigned char)ch >= 0x20 && ch != 0x7f) { c += ch; } }
        c = pei::trim(c);
        if (c.empty() || c.size() > 256) { return false; }
        std::lock_guard<std::mutex> lck(mtx);
        if (consoleQ.size() >= 16) { return false; }
        consoleQ.push_back(c);
        return true;
    }
    // the listed lines (">> " sent, "<< " received, "-- " note), each with the local time; ver changes with every line
    std::vector<std::string> consoleLines(uint64_t& ver) {
        std::lock_guard<std::mutex> lck(mtx);
        ver = consoleVer;
        return std::vector<std::string>(consoleLog.begin(), consoleLog.end());
    }
    void clearConsole() {
        std::lock_guard<std::mutex> lck(mtx);
        consoleLog.clear();
        consoleVer++;
    }
    // commands waiting to be sent
    int consoleWaiting() {
        std::lock_guard<std::mutex> lck(mtx);
        return (int)consoleQ.size() + (consoleActive ? 1 : 0);
    }

    // poll the radio's GPS position once per second (radio as position source)
    void setGpsPoll(bool on) { gpsPoll = on; }

    // SDS ping: target "" = the radio's own ISSI (echo); digits only (SSI up to 8, TSI more)
    struct PingConfig {
        bool on = false;
        std::string target;
        int intervalS = 30;
        int value = 65000;
    };
    void setPing(const PingConfig& c) {
        std::lock_guard<std::mutex> lck(mtx);
        ping = c;
        ping.intervalS = (std::max)(5, (std::min)(3600, ping.intervalS));
        if (ping.value < 32768 || ping.value > 65535) { ping.value = 65000; }   // never 0 (emergency) or a reserved value
        std::string t;
        for (char ch : ping.target) { if (ch >= '0' && ch <= '9') { t += ch; } }
        ping.target = t.size() > 18 ? std::string() : t;
        st.pingOn = ping.on;
    }

    // messenger: receive (and send) text SDS; hmdPid: PID of the home mode display texts
    struct MsgConfig {
        bool on = false;
        int hmdPid = 220;
    };
    void setMessenger(const MsgConfig& c) {
        std::lock_guard<std::mutex> lck(mtx);
        bool was = msg.on;
        msg = c;
        if (msg.hmdPid < 128 || msg.hmdPid > 254) { msg.hmdPid = 220; }
        st.msgOn = msg.on;
        if (was != msg.on) { ctspCheck = true; }   // read +CTSP, then set or restore
        if (!msg.on) {
            // waiting messages are not sent any more
            for (auto& j : outbox) { failMsg(j.msgId, "messenger off"); }
            outbox.clear();
            st.msgQueued = 0;
        }
    }

    struct OutRequest {
        std::string dest;        // digits: SSI (1..8) / TSI (more)
        bool group = false;
        int pid = 130;           // 130 text, 137 immediate, 2 / 9 simple, the home mode display PID
        int concat = 138;        // long texts: 138 or 140
        bool report = false;
        std::string text;        // UTF-8
    };
    // queue a message; 0 and err if it cannot be sent
    uint32_t sendMessage(const OutRequest& r, std::string& err) {
        std::lock_guard<std::mutex> lck(mtx);
        if (!msg.on) { err = "messenger off"; return 0; }
        std::string dest;
        for (char ch : r.dest) { if (ch >= '0' && ch <= '9') { dest += ch; } }
        if (dest.empty() || dest.size() > 18) { err = "no address"; return 0; }
        sds::TxSpec spec;
        spec.pid = r.pid;
        spec.group = r.group;
        spec.report = r.report;
        spec.concat = r.concat == 140 ? 140 : 138;
        spec.maxBits = maxSdsBits;
        bool hmd = r.pid == msg.hmdPid;
        spec.maxChars = hmd ? 24 : 0;
        spec.allow7 = !hmd;   // the MXP showed the home mode display text in ISO 8859-1 (coding 1)
        spec.text = sds::fromUtf8(r.text);
        std::vector<sds::TxPart> parts;
        int coding = 0;
        if (!sds::build(spec, parts, err, coding)) { return 0; }
        pei::ChatMsg m;
        m.id = ++msgIds;
        m.out = true;
        m.peer = pei::ssiOf(dest);
        m.group = r.group;
        m.pid = r.pid;
        m.immediate = r.pid == 137 || r.pid == 9;
        m.text = r.text;
        m.hasText = true;
        m.coding = coding;
        m.parts = (int)parts.size();
        m.state = pei::M_QUEUED;
        m.t = (int64_t)std::time(nullptr);
        int cref = parts.size() > 1 ? (r.concat == 140 ? (concatRef++ & 0x0f) : (concatRef++ & 0xff)) : 0;
        for (auto& p : parts) {
            int ref = nextRef();
            sds::setRef(p, ref, cref);
            m.refs.push_back(ref);
            Job j;
            j.msgId = m.id;
            j.called = dest;
            j.hex = sds::toHex(p.pdu);
            j.bits = (int)p.pdu.size() * 8;
            j.part = (int)m.refs.size() - 1;
            outbox.push_back(j);
        }
        addMsg(m);
        st.msgQueued = countQueued();
        return m.id;
    }

    // all messages (copy); version changes with every change
    uint64_t msgVersion() {
        std::lock_guard<std::mutex> lck(mtx);
        return msgVer;
    }
    std::vector<pei::ChatMsg> messages() {
        std::lock_guard<std::mutex> lck(mtx);
        return msgs;
    }
    // history from the cache at the start of the program; clear(): all
    void loadMessages(const std::vector<pei::ChatMsg>& v) {
        std::lock_guard<std::mutex> lck(mtx);
        msgs = v;
        for (auto& m : msgs) {
            if (m.id > msgIds) { msgIds = m.id; }
            if (m.state == pei::M_QUEUED || m.state == pei::M_SENDING) { m.state = pei::M_FAILED; m.note = "not sent"; }
        }
        msgVer++;
    }
    // delete one conversation (messages still to be sent stay)
    void deleteConversation(const std::string& peer, bool group) {
        std::lock_guard<std::mutex> lck(mtx);
        std::vector<pei::ChatMsg> keep;
        for (auto& m : msgs) {
            bool queued = m.out && (m.state == pei::M_QUEUED || m.state == pei::M_SENDING);
            if (m.peer != peer || m.group != group || queued) { keep.push_back(m); }
        }
        msgs = keep;
        msgVer++;
    }

    void clearMessages() {
        std::lock_guard<std::mutex> lck(mtx);
        std::vector<pei::ChatMsg> keep;
        for (auto& m : msgs) { if (m.out && (m.state == pei::M_QUEUED || m.state == pei::M_SENDING)) { keep.push_back(m); } }
        msgs = keep;
        msgVer++;
    }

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
        if (consoleActive) {
            consoleAdd("<< " + s);
            if (pei::isFinal(s)) { consoleActive = false; }
        }
        if (sdsrNext) {
            // data line of +CTSDSR: the echo of the running ping?
            sdsrNext = false;
            if (pingStage == PS_WAIT && !pingHex.empty() && pei::sameHex(s, pingHex) && sdsrFromTarget) {
                double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pingSentAt).count();
                finishPing(pei::PING_OK, ms);
                return;
            }
            // the ping value coming back once more (the cell also returns it as SDS type 1): not a message
            if (!pingHex.empty() && pei::sameHex(s, pingHex) && sdsrFromTarget &&
                std::chrono::steady_clock::now() - pingSentAt < std::chrono::seconds(20)) { return; }
            // other status / SDS type 1-3 from the ping target right after a ping (the MXP also returns a
            // status of its own, e.g. FE00): part of the ping, not a message; text SDS (type 4) still counts
            if (!pingHex.empty() && sdsrFromTarget && sdsrAi != 12 &&
                std::chrono::steady_clock::now() - pingSentAt < std::chrono::seconds(20)) { return; }
            if (msg.on) { handleRx(s); }
            return;
        }
        if (s.rfind("+CTSDSR:", 0) == 0) {
            auto f = pei::fields(after("+CTSDSR:"));
            sdsrNext = true;
            sdsrFromTarget = f.size() >= 2 && (pingCalled.empty() || f[1] == pingCalled || pei::ssiOf(f[1]) == pei::ssiOf(pingCalled));
            // <AI service>, [<calling>], [<type>], <called>, <type>, <length> (6.13.3)
            sdsrAi = f.size() >= 1 ? atoi(f[0].c_str()) : -1;
            sdsrCalling = f.size() >= 2 ? f[1] : std::string();
            sdsrCalled = f.size() >= 4 ? f[3] : std::string();
            return;
        }
        if (s.rfind("+CMGS:", 0) == 0) {
            auto f = pei::fields(after("+CMGS:"));
            if (!f.empty() && f[0].size() && f[0][0] == '(') {
                // test command reply: (..),(<min>-<max> bits); the longest SDS the radio takes
                std::string v = after("+CMGS:");
                size_t q = v.rfind('-'), e = v.rfind(')');
                if (q != std::string::npos && e != std::string::npos && e > q) {
                    int mx = atoi(v.substr(q + 1, e - q - 1).c_str());
                    if (mx >= 64 && mx <= 4096) { maxSdsBits = mx; }
                }
                return;
            }
            if (msgStage == MS_WAIT) {
                // 4 sent on the air interface (third field: the message reference the radio used), 5 failed
                if (f.size() >= 2 && !f[1].empty()) {
                    int stv = atoi(f[1].c_str());
                    int ref = f.size() >= 3 && !f[2].empty() ? atoi(f[2].c_str()) : -1;
                    jobDone(stv == 4, ref, stv == 4 ? "" : "failed on the air interface");
                }
                return;
            }
            if (f.size() >= 2 && !f[1].empty() && pingStage != PS_IDLE) {
                // delivery report: 4 sent on the air interface, 5 failed (6.17.51)
                int stv = atoi(f[1].c_str());
                if (stv == 5) { finishPing(pei::PING_FAILED, NAN); }
                else if (stv == 4) { pingAirOk = true; }
            }
            return;
        }
        if (s.rfind("+CTSP:", 0) == 0) {
            std::string v = after("+CTSP:");
            if (!v.empty() && v[0] == '(') { return; }   // test command reply
            ctspNow.clear();
            ctspLine(v);
            ctspNext = true;
            return;
        }
        if (ctspNext && s != "OK" && s.rfind("+", 0) != 0) {
            ctspLine(s);
            return;
        }
        if (s.rfind("+CTSDS:", 0) == 0) {
            std::string v = after("+CTSDS:");
            if (!v.empty() && v[0] != '(') { ctsdsSaved = v; }
            return;
        }
        if (s == "OK") {
            if (pending == "AT+CMGS") { pingAccepted = true; jobAccepted = true; }
            if (pending == "AT+CTSP?") { ctspRead = true; }
            pending.clear();
            cnumfNext = false;
            ctspNext = false;
            return;
        }
        if (s == "ERROR" || s.rfind("+CME ERROR:", 0) == 0) {
            if (pending == "AT+GPSPOS?") {
                // "not supported" while the receiver has no fix: no position, not a fault
                st.gpsAnswered = true;
                st.gps.valid = false;
            }
            else if (pending.rfind("AT+CTSP=", 0) == 0) {}   // an entry the radio does not take: not shown
            else if (!pending.empty()) { st.lastError = pending + ": " + s; }   // not the answer to the bare CR
            if (msgStage == MS_WAIT && pending == "AT+CMGS") { jobDone(false, -1, s); }
            else if (msgStage == MS_SETUP && pending.rfind("AT+CTSDS=", 0) == 0) { jobSetupFailed = true; }
            else if (pending == "AT+CMGS" || (pending.rfind("AT+CTSDS=", 0) == 0 && pingStage != PS_IDLE)) { finishPing(pei::PING_FAILED, NAN); }
            if (pending == "AT+CTSP?") { ctspRead = true; ctspNow.clear(); }
            pending.clear();
            cnumfNext = false;
            ctspNext = false;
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

    // a line for the AT console (called with mtx held)
    void consoleAdd(const std::string& l) {
        char tb[16];
        auto now = std::chrono::system_clock::now();
        time_t tt = std::chrono::system_clock::to_time_t(now);
        int ms = (int)(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
        struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &tt);
#else
        localtime_r(&tt, &lt);
#endif
        snprintf(tb, sizeof(tb), "%02d:%02d:%02d.%03d ", lt.tm_hour, lt.tm_min, lt.tm_sec, ms);
        consoleLog.push_back(tb + l);
        while (consoleLog.size() > 500) { consoleLog.pop_front(); }
        consoleVer++;
    }

    // a ping has ended (called with mtx held)
    void finishPing(int result, double ms) {
        if (pingStage == PS_IDLE) { return; }
        pingStage = PS_IDLE;
        st.pingActive = false;
        st.pingSeq++;
        st.pingLast = result;
        st.pingLastMs = ms;
        switch (result) {
        case pei::PING_OK: st.pingOk++; break;
        case pei::PING_NO_ECHO: st.pingNoEcho++; break;
        case pei::PING_FAILED: st.pingFailed++; break;
        default: st.pingSentOnly++; break;
        }
        restoreCtsds = true;
    }

    // ---- messenger (all called with mtx held) ----
    struct Job {
        uint32_t msgId = 0;
        int part = 0;
        std::string called;
        std::string hex;
        int bits = 0;
    };
    int nextRef() {
        refCounter = refCounter % 255 + 1;   // 1..255
        return refCounter;
    }
    pei::ChatMsg* findMsg(uint32_t id) {
        for (auto it = msgs.rbegin(); it != msgs.rend(); ++it) { if (it->id == id) { return &*it; } }
        return nullptr;
    }
    void addMsg(const pei::ChatMsg& m) {
        msgs.push_back(m);
        if (msgs.size() > 5000) { msgs.erase(msgs.begin(), msgs.begin() + (long)(msgs.size() - 5000)); }
        msgVer++;
    }
    void failMsg(uint32_t id, const std::string& why) {
        pei::ChatMsg* m = findMsg(id);
        if (m && m->state != pei::M_FAILED) { m->state = pei::M_FAILED; m->note = why; msgVer++; }
    }
    int countQueued() {
        std::set<uint32_t> ids;
        for (auto& j : outbox) { ids.insert(j.msgId); }
        return (int)ids.size();
    }
    // the radio's answer to the part under way: sent (ref: reference the radio used) or failed
    void jobDone(bool ok, int ref, const std::string& why) {
        if (msgStage != MS_WAIT) { return; }
        pei::ChatMsg* m = findMsg(cur.msgId);
        if (ok) {
            if (m) {
                if (ref >= 0 && cur.part < (int)m->refs.size()) { m->refs[cur.part] = ref; }
                m->partsAir++;
                if (m->partsAir >= m->parts && m->state == pei::M_SENDING) { m->state = pei::M_SENT; }
                msgVer++;
            }
        }
        else {
            failMsg(cur.msgId, why);
            // the other parts of the message are not sent
            for (auto it = outbox.begin(); it != outbox.end();) { if (it->msgId == cur.msgId) { it = outbox.erase(it); } else { ++it; } }
        }
        msgStage = MS_IDLE;
        bool more = !outbox.empty() && outbox.front().msgId == cur.msgId;
        if (!more) { restoreCtsds = true; ctspCheck = true; }   // the radio may have changed its +CTSP entry
        st.msgQueued = countQueued();
    }
    void ctspLine(const std::string& v) {
        auto f = pei::fields(v);
        if (f.size() >= 3 && !f[0].empty() && isdigit((unsigned char)f[0][0])) { ctspNow[{ atoi(f[1].c_str()), atoi(f[2].c_str()) }] = atoi(f[0].c_str()); }
    }
    // a received SDS (data line of +CTSDSR)
    void handleRx(const std::string& hex) {
        std::vector<uint8_t> d;
        if (!sds::fromHex(hex, d)) { return; }
        sds::Rx r = sds::parse(sdsrAi, d, msg.hmdPid);
        std::string own = pei::ssiOf(st.itsi);
        std::string calling = pei::ssiOf(sdsrCalling), called = pei::ssiOf(sdsrCalled);
        if (r.what == sds::RX_REPORT || r.what == sds::RX_ACK || r.what == sds::RX_SHORT_REPORT) {
            int status = r.what == sds::RX_SHORT_REPORT ? (r.status == 2 ? 0 : r.status == 3 ? 2 : 64) : r.status;
            for (auto it = msgs.rbegin(); it != msgs.rend(); ++it) {
                if (!it->out || it->group || (it->peer != calling && !calling.empty())) { continue; }
                bool hit = false;
                for (int x : it->refs) { if (x == r.ref) { hit = true; } }
                if (!hit) { continue; }
                it->deliveryStatus = status;
                if (sds::statusSuccess(status)) {
                    if (sds::statusConsumed(status)) { it->state = pei::M_CONSUMED; }
                    else if (status == 0 || status == 6) {
                        it->partsDelivered++;
                        if (it->partsDelivered >= it->parts && it->state != pei::M_CONSUMED) { it->state = pei::M_DELIVERED; }
                    }
                }
                else if (!sds::statusTemporary(status)) { it->state = pei::M_FAILED; it->note = "delivery status " + std::to_string(status); }
                msgVer++;
                return;
            }
            return;
        }
        double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (r.what == sds::RX_PART) {
            sds::Rx whole;
            if (!rx.add(calling, r, now, whole)) { return; }
            whole.group = r.group;
            r = whole;
        }
        if (r.what == sds::RX_INVALID) { return; }
        // our own message to a group the radio is in (or to all) comes back: already shown as sent
        if (!own.empty() && calling == own && !called.empty() && called != own) { return; }
        pei::ChatMsg m;
        m.id = ++msgIds;
        m.out = false;
        m.ai = sdsrAi;
        m.group = !called.empty() && !own.empty() && called != own;
        m.peer = m.group ? called : calling;
        m.from = calling;
        m.pid = r.pid;
        m.immediate = r.immediate;
        m.hasText = r.hasText;
        m.text = r.text;
        m.coding = r.coding;
        m.stamp = r.stamp;
        m.bytes = r.payload.size() ? r.payload.size() : r.bytes;
        m.parts = r.total > 1 ? r.total : 1;
        if (r.what == sds::RX_STATUS) { m.value = r.status; m.pid = -1; }
        m.state = pei::M_RECEIVED;
        m.t = (int64_t)std::time(nullptr);
        addMsg(m);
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
            if (waiting && (!busy() || now - sentAt > std::chrono::seconds(consoleWait ? 10 : 3))) {
                waiting = false;
                sent("");   // timeout: forget the command
                std::lock_guard<std::mutex> l2(mtx);
                if (consoleActive) { consoleActive = false; consoleAdd("-- no final result code within 10 s"); }
                consoleWait = false;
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
            // SDS ping (only when switched on, registered, and nothing else under way)
            {
                std::unique_lock<std::mutex> lck(mtx);
                bool reg = st.regStat == 1 || st.regStat == 5;
                // switched off: a ping not yet sent is dropped (one already sent is still followed)
                if (!ping.on && pingStage == PS_SETUP) { pingStage = PS_IDLE; st.pingActive = false; restoreCtsds = true; }
                if (pingStage == PS_IDLE && msgStage == MS_IDLE && ping.on && reg && !waiting && queue.empty() && now - lastPing >= std::chrono::seconds(ping.intervalS)) {
                    std::string called = ping.target.empty() ? pei::ssiOf(st.itsi) : ping.target;
                    if (!called.empty()) {
                        lastPing = now;
                        pingCalled = called;
                        st.pingTarget = called;
                        char hx[8];
                        snprintf(hx, sizeof(hx), "%04X", ping.value & 0xffff);
                        pingHex = hx;
                        pingEcho = ping.target.empty() || pei::ssiOf(called) == pei::ssiOf(st.itsi);
                        pingAccepted = pingAirOk = false;
                        pingStage = PS_SETUP;
                        st.pingActive = true;
                        lck.unlock();
                        if (ctsdsSaved.empty()) { queue.push_back("AT+CTSDS?"); }
                        queue.push_back(std::string("AT+CTSDS=13,") + (called.size() > 8 ? "1" : "0"));
                    }
                }
                else if (pingStage == PS_SETUP && !waiting && queue.empty()) {
                    // the first line, a pause, then the data with CtrlZ on its own
                    lck.unlock();
                    sent("AT+CMGS");
                    if (!writeAll("AT+CMGS=" + pingCalled + ",16\r\n")) { setError("Cannot write to the radio"); running = false; break; }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    writeAll(pingHex);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                    writeAll("\x1a");
                    std::lock_guard<std::mutex> l2(mtx);
                    pingSentAt = clk::now();
                    pingStage = PS_WAIT;
                    sentAt = pingSentAt;
                    waiting = true;
                }
                else if (pingStage == PS_WAIT && now - pingSentAt > std::chrono::seconds(10)) {
                    // no echo within 10 s: sent (air interface) without echo, or nothing at all
                    if (!pingEcho && (pingAccepted || pingAirOk)) { finishPing(pei::PING_SENT, NAN); }
                    else if (pingAirOk || pingAccepted) { finishPing(pei::PING_NO_ECHO, NAN); }
                    else { finishPing(pei::PING_FAILED, NAN); }
                }
                else if (pingStage == PS_WAIT && !pingEcho && pingAirOk) {
                    finishPing(pei::PING_SENT, NAN);   // another address: no echo expected
                }
                if (restoreCtsds && pingStage == PS_IDLE && msgStage == MS_IDLE) {
                    restoreCtsds = false;
                    if (!ctsdsSaved.empty()) { queue.push_back("AT+CTSDS=" + ctsdsSaved); }
                }
            }
            // messenger: +CTSP and the messages to send
            {
                std::unique_lock<std::mutex> lck(mtx);
                bool reg = st.regStat == 1 || st.regStat == 5;
                if (ctspCheck && !waiting && queue.empty() && msgStage == MS_IDLE && pingStage == PS_IDLE) {
                    ctspCheck = false;
                    ctspRead = false;
                    if (msg.on && !cmgsTested) { cmgsTested = true; queue.push_back("AT+CMGS=?"); }
                    queue.push_back("AT+CTSP?");
                }
                else if (ctspRead) {
                    ctspRead = false;
                    if (msg.on) {
                        // everything of SDS (2) and SDS-TL (3) to the PEI as well (2 = both), also what the radio changed
                        if (!ctspHaveSaved) { ctspSaved = ctspNow; ctspHaveSaved = true; }
                        for (auto& kv : ctspNow) {
                            if ((kv.first.first == 2 || kv.first.first == 3) && kv.second != 2) {
                                queue.push_back("AT+CTSP=2," + std::to_string(kv.first.first) + "," + std::to_string(kv.first.second));
                            }
                        }
                        st.msgReady = true;
                    }
                    else if (ctspHaveSaved) {
                        // back to the values read when the messenger was switched on
                        for (auto& kv : ctspSaved) {
                            auto a = ctspNow.find(kv.first);
                            if ((kv.first.first == 2 || kv.first.first == 3) && (a == ctspNow.end() || a->second != kv.second)) {
                                queue.push_back("AT+CTSP=" + std::to_string(kv.second) + "," + std::to_string(kv.first.first) + "," + std::to_string(kv.first.second));
                            }
                        }
                        ctspHaveSaved = false;
                        st.msgReady = false;
                    }
                }
                if (msgStage == MS_IDLE && msg.on && st.msgReady && reg && pingStage == PS_IDLE && !waiting && queue.empty() && !ctspCheck && !outbox.empty()) {
                    cur = outbox.front();
                    outbox.pop_front();
                    pei::ChatMsg* m = findMsg(cur.msgId);
                    if (m && m->state != pei::M_FAILED) {
                        if (m->state == pei::M_QUEUED) { m->state = pei::M_SENDING; msgVer++; }
                        jobAccepted = jobSetupFailed = false;
                        msgStage = MS_SETUP;
                        if (ctsdsSaved.empty()) { queue.push_back("AT+CTSDS?"); }
                        queue.push_back(std::string("AT+CTSDS=12,") + (cur.called.size() > 8 ? "1" : "0") + ",0,0,0");
                    }
                    st.msgQueued = countQueued();
                }
                else if (msgStage == MS_SETUP && !waiting && queue.empty()) {
                    if (jobSetupFailed) { msgStage = MS_WAIT; jobDone(false, -1, "AT+CTSDS refused"); }
                    else {
                        // like the ping: the first line, a pause, the data, CtrlZ on its own
                        std::string called = cur.called, hex = cur.hex;
                        int bits = cur.bits;
                        lck.unlock();
                        sent("AT+CMGS");
                        if (!writeAll("AT+CMGS=" + called + "," + std::to_string(bits) + "\r\n")) { setError("Cannot write to the radio"); running = false; break; }
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                        writeAll(hex);
                        std::this_thread::sleep_for(std::chrono::milliseconds(300));
                        writeAll("\x1a");
                        std::lock_guard<std::mutex> l2(mtx);
                        jobSentAt = clk::now();
                        msgStage = MS_WAIT;
                        sentAt = jobSentAt;
                        waiting = true;
                    }
                }
                else if (msgStage == MS_WAIT && now - jobSentAt > std::chrono::seconds(15)) {
                    // no report of the radio: accepted counts as sent
                    if (jobAccepted) { jobDone(true, -1, ""); }
                    else { jobDone(false, -1, "no answer of the radio"); }
                }
            }
            // AT console: one command when nothing else is under way
            if (!waiting && queue.empty()) {
                std::lock_guard<std::mutex> l2(mtx);
                if (!consoleQ.empty() && pingStage == PS_IDLE && msgStage == MS_IDLE) {
                    consoleSending = consoleQ.front();
                    consoleQ.pop_front();
                    queue.push_back(consoleSending);
                }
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
                {
                    std::lock_guard<std::mutex> l2(mtx);
                    if (!consoleSending.empty() && cmd == consoleSending) {
                        consoleSending.clear();
                        consoleActive = consoleWait = true;
                        consoleAdd(">> " + cmd);
                    }
                }
                if (!writeAll(cmd + "\r")) {
                    setError("Cannot write to the radio");
                    running = false;
                    break;
                }
                sentAt = clk::now();
                waiting = true;
            }
        }
        // stopped while the messenger had changed +CTSP: write the old values back (no answers awaited)
        std::vector<std::string> back;
        {
            std::lock_guard<std::mutex> lck(mtx);
            if (ctspHaveSaved) {
                for (auto& kv : ctspSaved) {
                    if (kv.first.first == 2 || kv.first.first == 3) {
                        back.push_back("AT+CTSP=" + std::to_string(kv.second) + "," + std::to_string(kv.first.first) + "," + std::to_string(kv.first.second));
                    }
                }
                ctspHaveSaved = false;
            }
        }
        for (auto& c : back) {
            if (!writeAll(c + "\r")) { break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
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
    // SDS ping
    enum { PS_IDLE, PS_SETUP, PS_WAIT };
    PingConfig ping;
    int pingStage = PS_IDLE;
    std::string pingCalled, pingHex, ctsdsSaved;
    bool pingEcho = true, pingAccepted = false, pingAirOk = false, restoreCtsds = false;
    bool sdsrNext = false, sdsrFromTarget = false;
    std::chrono::steady_clock::time_point pingSentAt, lastPing;
    // messenger
    enum { MS_IDLE, MS_SETUP, MS_WAIT };
    MsgConfig msg;
    int msgStage = MS_IDLE;
    std::deque<Job> outbox;
    Job cur;
    bool jobAccepted = false, jobSetupFailed = false;
    std::chrono::steady_clock::time_point jobSentAt;
    std::vector<pei::ChatMsg> msgs;
    uint64_t msgVer = 0;
    uint32_t msgIds = 0;
    int refCounter = 0, concatRef = 0;
    int maxSdsBits = 1184;   // until +CMGS=? says otherwise
    bool cmgsTested = false;
    int sdsrAi = -1;
    std::string sdsrCalling, sdsrCalled;
    sds::Reassembler rx;
    // +CTSP entries: (service layer1, layer2) -> profile
    std::map<std::pair<int, int>, int> ctspNow, ctspSaved;
    bool ctspCheck = false, ctspRead = false, ctspNext = false, ctspHaveSaved = false;
    // AT console
    std::deque<std::string> consoleQ, consoleLog;
    std::string consoleSending;
    bool consoleActive = false;
    std::atomic<bool> consoleWait { false };
    uint64_t consoleVer = 0;
};
