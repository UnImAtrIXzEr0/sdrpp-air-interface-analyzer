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

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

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
            if (!pending.empty()) { st.lastError = pending + ": " + s; }   // not the answer to the bare CR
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

#ifdef _WIN32
    HANDLE h = INVALID_HANDLE_VALUE;

    bool openPort(const std::string& port, int baud) {
        std::string path = "\\\\.\\" + port;
        h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) {
            setError("Cannot open " + port + " (in use or not present)");
            return false;
        }
        DCB dcb;
        ZeroMemory(&dcb, sizeof(dcb));
        dcb.DCBlength = sizeof(dcb);
        GetCommState(h, &dcb);
        dcb.BaudRate = baud;
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        SetCommState(h, &dcb);
        COMMTIMEOUTS to;
        ZeroMemory(&to, sizeof(to));
        to.ReadIntervalTimeout = 50;
        to.ReadTotalTimeoutConstant = 200;
        to.WriteTotalTimeoutConstant = 1000;
        SetCommTimeouts(h, &to);
        return true;
    }

    int readSome(char* buf, int n) {
        DWORD got = 0;
        if (!ReadFile(h, buf, n, &got, NULL)) { return -1; }
        return (int)got;
    }

    bool writeAll(const std::string& s) {
        DWORD put = 0;
        return WriteFile(h, s.data(), (DWORD)s.size(), &put, NULL) && put == (DWORD)s.size();
    }

    void closePort() {
        if (h != INVALID_HANDLE_VALUE) {
            CloseHandle(h);
            h = INVALID_HANDLE_VALUE;
        }
    }
#else
    int fd = -1;

    static speed_t baudConst(int b) {
        switch (b) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: return B9600;
        }
    }

    bool openPort(const std::string& port, int baud) {
        fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            int e = errno;
            if (e == EACCES) {
                setError("No permission for " + port + ". Add your user to the 'dialout' group (sudo usermod -aG dialout $USER) and log in again.");
            }
            else {
                setError("Cannot open " + port + ": " + strerror(e));
            }
            return false;
        }
        struct termios tio;
        if (tcgetattr(fd, &tio) == 0) {
            cfmakeraw(&tio);
            cfsetispeed(&tio, baudConst(baud));
            cfsetospeed(&tio, baudConst(baud));
            tio.c_cflag |= (CLOCAL | CREAD);
            tcsetattr(fd, TCSANOW, &tio); // without effect on USB ports, harmless
        }
        return true;
    }

    int readSome(char* buf, int n) {
        struct pollfd p = { fd, POLLIN, 0 };
        int r = poll(&p, 1, 200);
        if (r <= 0) { return r; }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { return -1; }
        ssize_t got = read(fd, buf, n);
        if (got < 0 && (errno == EAGAIN || errno == EINTR)) { return 0; }
        return (int)got;
    }

    bool writeAll(const std::string& s) {
        size_t off = 0;
        for (int tries = 0; off < s.size() && tries < 50; tries++) {
            ssize_t w = write(fd, s.data() + off, s.size() - off);
            if (w > 0) { off += (size_t)w; continue; }
            if (w < 0 && errno != EAGAIN && errno != EINTR) { return false; }
            struct pollfd p = { fd, POLLOUT, 0 };
            poll(&p, 1, 20);
        }
        return off == s.size();
    }

    void closePort() {
        if (fd >= 0) {
            close(fd);
            fd = -1;
        }
    }
#endif

    void run() {
        using clk = std::chrono::steady_clock;
        // A bare CR first: clears whatever is left in the radio's input buffer
        // (otherwise the first command is answered with a syntax error).
        std::deque<std::string> queue = { "", "AT+GCAP", "AT+CREG=2", "AT+CREG?", "AT+CTOM?", "AT+CTBCT?", "AT+CNUMF?" };
        auto lastPoll = clk::now();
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
};
