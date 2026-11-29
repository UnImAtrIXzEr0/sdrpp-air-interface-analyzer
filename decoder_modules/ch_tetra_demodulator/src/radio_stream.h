#pragma once
// Measurement stream of a TETRA radio (optional, beside the PEI): some radios
// send what they measure on the air interface (received level, C1, serving
// carrier) as a binary data stream on a second USB serial port, switched on
// in the radio's test mode. There is no published specification; the format
// below is what the radio itself sends and was found by observing that
// stream (frames, escaping and check byte verified on every frame of the
// recordings). Everything that is not understood yet is ignored.
//
//  - Host -> radio:  ESC 'P' <command> ESC 'S'
//    Radio -> host:  ESC 'S' <data> ESC 'P'
//    An ESC (0x1B) inside a frame is sent as ESC, (byte XOR 0xFF).
//  - Data frames: 'B' <sequence> <type> ... <check byte>; the check byte is a
//    CRC-8 (polynomial 0x01, start value 0) over the bytes from the sequence
//    number up to the byte before the check byte.
//  - Type 'L' (about once per second): 6 header bytes, then records of 8 bytes
//    (id, type, value; the last 4 bytes a signed 32 bit big-endian number):
//    id 0x09 received level in dBm, id 0x10 path loss criterion C1 in dB,
//    id 0x07 serving carrier (lower 12 bits carrier number, bits 12-15 band).
//  - Info replies 'G' 'q' 0 0 0 0 <id> <data>: id 0x00 ISSI, 0x01 serial
//    number, 0x02 model, 0x08 software version, 0x12 codeplug version.
//
// Nothing that is sent here makes the radio transmit.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "serial_port.h"

struct RadioStreamState {
    bool running = false;     // port open
    bool streaming = false;   // a valid data frame within the last 3 s
    uint32_t frames = 0;      // valid data frames since connect
    uint32_t crcErrors = 0;   // data frames with a wrong check byte
    uint32_t seqGaps = 0;     // jumps of the sequence number (frames lost)
    bool haveLevel = false;   // rssiDbm / c1 valid (from the last 'L' frame)
    int rssiDbm = 0;          // received level of the serving cell, dBm
    int c1 = 0;               // path loss criterion C1, dB
    int carrier = -1;         // serving carrier number, -1 unknown
    int band = -1;            // frequency band (100 MHz steps), -1 unknown
    double ageS = 1e9;        // seconds since the last valid data frame
    // identity of the radio (info replies)
    uint32_t issi = 0;
    std::string serial, model, software, codeplug;

    // carrier frequency as the radio states it (band * 100 MHz + carrier * 25 kHz), 0 unknown
    double carrierMHz() const {
        if (carrier < 0 || band < 1 || band > 9) { return 0.0; }
        return band * 100.0 + carrier * 0.025;
    }

    bool hasIdentity() const { return !serial.empty() || !model.empty() || !software.empty(); }

    // "model ..., serial ..., software ..., codeplug ..., ISSI ..." (known parts only)
    std::string identityText() const {
        std::string t;
        auto add = [&](const char* k, const std::string& v) {
            if (v.empty()) { return; }
            if (!t.empty()) { t += ", "; }
            t += k;
            t += " ";
            t += v;
        };
        add("model", model);
        add("serial", serial);
        add("software", software);
        add("codeplug", codeplug);
        if (issi) { add("ISSI", std::to_string(issi)); }
        return t;
    }
};

namespace rstream {
    inline uint8_t crc8(const uint8_t* d, size_t n) {
        uint8_t c = 0;
        for (size_t i = 0; i < n; i++) {
            c ^= d[i];
            for (int b = 0; b < 8; b++) { c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x01) : (uint8_t)(c << 1); }
        }
        return c;
    }

    // ESC 'P' <cmd> ESC 'S', with ESC in the command escaped
    inline std::string command(const std::vector<uint8_t>& cmd) {
        std::string s = "\x1bP";
        for (uint8_t b : cmd) {
            if (b == 0x1b) { s += '\x1b'; s += (char)(b ^ 0xff); }
            else { s += (char)b; }
        }
        s += "\x1bS";
        return s;
    }

    inline int32_t be32(const uint8_t* p) {
        return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3]);
    }

    // printable part of a text field (ends at the first NUL)
    inline std::string text(const uint8_t* p, size_t n) {
        std::string s;
        for (size_t i = 0; i < n && p[i] != 0; i++) {
            if (p[i] >= 0x20 && p[i] < 0x7f) { s += (char)p[i]; }
        }
        return s;
    }
}

class RadioMeasStream {
public:
    ~RadioMeasStream() { stop(); }

    bool start(const std::string& port) {
        stop();
        {
            std::lock_guard<std::mutex> lck(mtx);
            error.clear();
            st = RadioStreamState();
            lastFrame = std::chrono::steady_clock::time_point();
            inFrame = escPending = false;
            buf.clear();
            havePrevSeq = false;
        }
        if (!sp.open(port, 115200)) {
            setError(sp.error());
            return false;
        }
        running = true;
        worker = std::thread(&RadioMeasStream::run, this);
        return true;
    }

    void stop() {
        running = false;
        if (worker.joinable()) { worker.join(); }
        sp.close();
    }

    bool isRunning() { return running.load(); }

    std::string getError() {
        std::lock_guard<std::mutex> lck(mtx);
        return error;
    }

    RadioStreamState get() {
        std::lock_guard<std::mutex> lck(mtx);
        RadioStreamState s = st;
        s.running = running;
        if (lastFrame.time_since_epoch().count() != 0) {
            s.ageS = std::chrono::duration<double>(std::chrono::steady_clock::now() - lastFrame).count();
        }
        s.streaming = s.running && s.ageS < 3.0;
        if (!s.streaming) { s.haveLevel = false; }   // no stale level without the stream
        return s;
    }

    // ---- parsing (public for tests) ----
    void feed(const uint8_t* data, size_t len) {
        for (size_t i = 0; i < len; i++) {
            uint8_t c = data[i];
            if (escPending) {
                escPending = false;
                if (c == 'S') { inFrame = true; buf.clear(); }          // frame start (also after a lost end)
                else if (c == 'P') { if (inFrame) { frame(buf); } inFrame = false; }
                else if (inFrame) { buf.push_back((uint8_t)(c ^ 0xff)); }
                continue;
            }
            if (c == 0x1b) { escPending = true; continue; }
            if (inFrame) {
                if (buf.size() < 1024) { buf.push_back(c); }
                else { inFrame = false; }
            }
        }
    }

private:
    void frame(const std::vector<uint8_t>& f) {
        std::lock_guard<std::mutex> lck(mtx);
        if (f.size() >= 4 && f[0] == 'B') {
            if (rstream::crc8(f.data() + 1, f.size() - 2) != f.back()) { st.crcErrors++; return; }
            st.frames++;
            lastFrame = std::chrono::steady_clock::now();
            if (havePrevSeq && f[1] != (uint8_t)(prevSeq + 1)) { st.seqGaps++; }
            prevSeq = f[1];
            havePrevSeq = true;
            if (f[2] == 'L') { levels(f); }
            return;
        }
        if (f.size() >= 7 && f[0] == 'G' && f[1] == 'q') {
            const uint8_t* d = f.data() + 7;
            size_t n = f.size() - 7;
            switch (f[6]) {
            case 0x00: if (n >= 4) { st.issi = (uint32_t)rstream::be32(d) & 0xffffff; } break;
            case 0x01: st.serial = rstream::text(d, n); break;
            case 0x02: st.model = rstream::text(d, n); break;
            case 0x08: st.software = rstream::text(d, n); break;
            case 0x12: st.codeplug = rstream::text(d, n); break;
            default: break;
            }
        }
    }

    void levels(const std::vector<uint8_t>& f) {
        bool rssi = false, c1 = false;
        for (size_t k = 6; k + 8 <= f.size() - 1; k += 8) {
            const uint8_t* r = f.data() + k;
            int32_t v = rstream::be32(r + 4);
            if (r[0] == 0x09) { st.rssiDbm = v; rssi = true; }
            else if (r[0] == 0x10) { st.c1 = v; c1 = true; }
            else if (r[0] == 0x07) {
                st.carrier = (int)(v & 0xfff);
                st.band = (int)((v >> 12) & 0xf);
            }
        }
        // a level outside of what a receiver can see is not taken
        st.haveLevel = rssi && c1 && st.rssiDbm < 0 && st.rssiDbm > -150;
    }

    void setError(const std::string& e) {
        std::lock_guard<std::mutex> lck(mtx);
        error = e;
    }

    bool send(const std::vector<uint8_t>& cmd) {
        bool ok = sp.writeAll(rstream::command(cmd));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return ok;
    }

    // switches the stream on: the same order as observed at the radio
    bool startStream() {
        return send({ 'a', 0x03 }) && send({ 'g', 0x03 }) && send({ 'i', 0x01, 0x08 });
    }

    void run() {
        using clk = std::chrono::steady_clock;
        // identity first (stream off), then the stream
        static const std::vector<std::vector<uint8_t>> intro = {
            { 'a', 0x03 }, { 'g', 0x04 },
            { 'e', 'q', 0x00 }, { 'e', 'q', 0x01 }, { 'e', 'q', 0x02 }, { 'e', 'q', 0x08, 0x00 }, { 'e', 'q', 0x12, 0x00 },
            { 'a', 0x04 }
        };
        uint8_t rb[512];
        bool ok = true;
        for (auto& c : intro) {
            if (!running || !(ok = send(c))) { break; }
            int n = sp.readSome((char*)rb, sizeof(rb));
            if (n > 0) { feed(rb, (size_t)n); }
        }
        if (ok && running) { ok = startStream(); }
        auto lastStart = clk::now();
        while (running && ok) {
            int n = sp.readSome((char*)rb, sizeof(rb));
            if (n < 0) {
                setError("Radio disconnected");
                break;
            }
            if (n > 0) { feed(rb, (size_t)n); }
            // no data: switch on again (radio restarted, test mode set later), every 10 s
            if (!get().streaming && clk::now() - lastStart > std::chrono::seconds(10)) {
                ok = startStream();
                lastStart = clk::now();
            }
        }
        if (!ok) { setError("Cannot write to the radio"); }
        else { send({ 'g', 0x04 }); send({ 'a', 0x04 }); }   // stream off
        running = false;
    }

    std::atomic<bool> running { false };
    std::thread worker;
    SerialPort sp;
    std::mutex mtx;
    RadioStreamState st;
    std::string error;
    std::vector<uint8_t> buf;
    bool inFrame = false, escPending = false;
    bool havePrevSeq = false;
    uint8_t prevSeq = 0;
    std::chrono::steady_clock::time_point lastFrame;
};
