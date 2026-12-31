// Unit test of the M17 receiver (m17_phy.h, m17_rx.h, m17_link.h; M17 Protocol
// Specification 2.2.0): coding against the values of the specification (CRC test
// vectors, Golay generator rows, interleaver, address example), then a synthetic
// 4FSK channel at 144 kS/s with several transmissions: voice 3200 bit/s with META
// text, AES encrypted voice (not played), voice+data (Codec 2 1600), a late join
// from the LICH without LSF frame, lost frames, end marker, carrier offset and noise;
// then preamble, end marker, transmit filter, course and the EN 300 113 reference
// values (adjacent channel power of M17 itself checked independently with an FFT).
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "m17_link.h"

static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t encodeCall(const char* s) {
    static const char* al = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
    uint64_t v = 0;
    for (int i = (int)strlen(s) - 1; i >= 0; i--) { v = v * 40 + (uint64_t)(strchr(al, s[i]) - al); }
    return v;
}

// ---- synthetic transmitter: symbols -> RRC (alpha 0.5) -> FM at 144 kS/s ----
struct Tx {
    static constexpr int SPS = 30;   // 144 kS/s / 4800
    std::vector<float> rrc;
    std::vector<float> sym;          // symbol stream (0 = no signal)
    std::vector<bool> on;            // carrier on for this symbol
    double rampMs = 0.0;             // raised cosine ramp of the carrier on / off (0: switched hard)
    explicit Tx(int spanSyms = 8) {
        const int N = spanSyms * SPS + 1, m = N / 2;
        const double a = 0.5;
        double sum = 0;
        rrc.resize(N);
        for (int k = 0; k < N; k++) {
            double t = (double)(k - m) / SPS, v;
            if (std::fabs(t) < 1e-9) { v = 1.0 - a + 4.0 * a / M_PI; }
            else if (std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9) {
                v = a / std::sqrt(2.0) * ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a)));
            }
            else { v = (std::sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * std::cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - 16.0 * a * a * t * t)); }
            rrc[k] = (float)v;
            sum += v;
        }
        for (auto& v : rrc) { v = (float)(v / sum); }
    }
    void gap(int nsym) { for (int i = 0; i < nsym; i++) { sym.push_back(0); on.push_back(false); } }
    void add(const std::vector<int>& s) { for (int v : s) { sym.push_back((float)v); on.push_back(true); } }
    void word(uint16_t w) { auto s = m17::wordSymbols(w); add(std::vector<int>(s.begin(), s.end())); }
    void preamble(bool lsf) { std::vector<int> p; for (int i = 0; i < 192; i++) { p.push_back(((i & 1) == 0) == lsf ? +3 : -3); } add(p); }
    void eot() { for (int i = 0; i < 24; i++) { word(m17::EOT_WORD); } }
    void lsfFrame(const uint8_t l[30]) { word(m17::SYNC_LSF); add(m17::payloadSymbols(m17::encodeLsfFrame(l))); }
    void streamFrame(const uint8_t l[30], int cnt, uint16_t fn, const uint8_t pay[16]) {
        uint8_t lich[6];
        memcpy(lich, l + 5 * cnt, 5);
        lich[5] = (uint8_t)(cnt << 5);
        word(m17::SYNC_STREAM);
        add(m17::payloadSymbols(m17::encodeStreamFrame(lich, fn, pay)));
    }
    void bertFrame(const uint8_t* bits197) { word(m17::SYNC_BERT); add(m17::payloadSymbols(m17::encodeBertFrame(bits197))); }
    // calibration pattern (1.3): repeating +3 +3 -3 -3 (outer) or +1 +1 -1 -1
    void tone(bool outer, int nsym) { int v = outer ? 3 : 1; std::vector<int> p; for (int i = 0; i < nsym; i++) { p.push_back((i & 2) ? -v : v); } add(p); }
    // packet mode (2.9): single packet (data type specifier + data) + CRC in 25-byte frames;
    // skip: number of a frame not sent
    void packet(const std::vector<uint8_t>& data, int skip = -1) {
        std::vector<uint8_t> d = data;
        uint16_t c = m17::crc16(d.data(), d.size());
        d.push_back((uint8_t)(c >> 8));
        d.push_back((uint8_t)c);
        int nf = ((int)d.size() + 24) / 25;
        for (int f = 0; f < nf; f++) {
            uint8_t ch[25] = {};
            int nb = (std::min)(25, (int)d.size() - 25 * f);
            memcpy(ch, d.data() + 25 * f, (size_t)nb);
            bool last = f == nf - 1;
            if (f == skip) { lostFrame(); continue; }
            word(m17::SYNC_PACKET);
            add(m17::payloadSymbols(m17::encodePacketFrame(ch, last, last ? nb : f)));
        }
    }
    // frame period without a signal (lost frame)
    void lostFrame() { gap(192); }
    std::vector<std::complex<float>> render(double devPerUnit, double offsetHz, double snrDb, unsigned seed) {
        const int n = (int)sym.size() * SPS;
        std::vector<float> imp(n, 0.0f), env(n, 0.0f);
        for (size_t i = 0; i < sym.size(); i++) {
            imp[i * SPS] = sym[i] * (float)SPS;
            for (int k = 0; k < SPS; k++) { env[i * SPS + k] = on[i] ? 1.0f : 0.0f; }
        }
        if (rampMs > 0.0) {
            // ramps inside the carrier-on runs
            const int R = (int)(rampMs * 144.0);
            int i = 0;
            while (i < n) {
                if (env[i] == 0.0f) { i++; continue; }
                int j = i;
                while (j < n && env[j] != 0.0f) { j++; }
                for (int k = 0; k < R && i + k < j; k++) {
                    float w = (float)(0.5 - 0.5 * std::cos(M_PI * (k + 0.5) / R));
                    env[i + k] = (std::min)(env[i + k], w);
                    env[j - 1 - k] = (std::min)(env[j - 1 - k], w);
                }
                i = j;
            }
        }
        std::vector<std::complex<float>> x(n);
        double ph = 0;
        std::mt19937 rng(seed);
        std::normal_distribution<float> g(0.0f, 1.0f);
        // noise in 9 kHz for the given SNR (signal power 1)
        float sn = (float)std::sqrt(std::pow(10.0, -snrDb / 10.0) * 144000.0 / 9000.0 / 2.0);
        const int m = (int)rrc.size() / 2;
        for (int i = 0; i < n; i++) {
            float f = 0;
            for (int k = 0; k < (int)rrc.size(); k++) {
                int j = i - k + m;
                if (j >= 0 && j < n && imp[j] != 0.0f) { f += imp[j] * rrc[k]; }
            }
            ph += 2.0 * M_PI * (f * devPerUnit + offsetHz) / 144000.0;
            x[i] = std::polar(env[i], (float)ph) + std::complex<float>(g(rng) * sn, g(rng) * sn);
        }
        return x;
    }
};

static void makeLsf(uint8_t l[30], const char* src, const char* dst, uint16_t type, const uint8_t meta[14]) {
    uint64_t d = strcmp(dst, "@ALL") == 0 ? 0xFFFFFFFFFFFFull : encodeCall(dst), s = encodeCall(src);
    for (int i = 0; i < 6; i++) { l[i] = (uint8_t)(d >> (40 - 8 * i)); l[6 + i] = (uint8_t)(s >> (40 - 8 * i)); }
    l[12] = (uint8_t)(type >> 8);
    l[13] = (uint8_t)type;
    memcpy(l + 14, meta, 14);
    uint16_t c = m17::crc16(l, 28);
    l[28] = (uint8_t)(c >> 8);
    l[29] = (uint8_t)c;
}

int main() {
    // ---- coding against the specification ----
    CHECK(m17::crc16(nullptr, 0) == 0xFFFF, "CRC of the empty string 0xFFFF (Table 2.6)");
    CHECK(m17::crc16((const uint8_t*)"A", 1) == 0x206E, "CRC of \"A\" 0x206E");
    CHECK(m17::crc16((const uint8_t*)"123456789", 9) == 0x772B, "CRC of \"123456789\" 0x772B");
    {
        uint8_t b[256];
        for (int i = 0; i < 256; i++) { b[i] = (uint8_t)i; }
        CHECK(m17::crc16(b, 256) == 0x1C31, "CRC of bytes 0x00..0xFF 0x1C31");
    }
    // Golay generator matrix (D.1): row of the first data bit = check bits 11000111010, parity 1;
    // row of the last data bit = 10001110101, parity 1
    CHECK((m17::golayEncode(0x800) & 0xFFF) == 0xC75, "Golay row of data bit 11: 0xC75 (D.1)");
    CHECK((m17::golayEncode(0x001) & 0xFFF) == 0x8EB, "Golay row of data bit 0: 0x8EB (D.1)");
    {
        uint32_t d = 0;
        uint32_t cw = m17::golayEncode(0xA5C) ^ 0x800201;   // 3 bit errors
        int e = m17::golayDecode(cw, d);
        CHECK(e == 3 && d == 0xA5C, "Golay corrects 3 errors");
    }
    CHECK(m17::interleave(1) == 137 && m17::interleave(2) == 90 && m17::interleave(367) == 47, "interleaver (Table F)");
    CHECK(m17::decodeAddress(0x9fdd51) == "AB1CD", "address 0x9fdd51 = AB1CD (A.2)");
    CHECK(m17::decodeAddress(0xFFFFFFFFFFFFull) == "@ALL", "broadcast address");
    CHECK(m17::decodeAddress(0xEE6B28000001ull) == "#A", "hash address #A");
    {
        auto s = m17::wordSymbols(m17::SYNC_LSF);
        int want[8] = { +3, +3, +3, +3, -3, -3, +3, -3 };
        CHECK(memcmp(s.data(), want, sizeof(want)) == 0, "LSF sync burst symbols (Table 2.3)");
        auto e = m17::wordSymbols(0xB400);
        CHECK(e[0] == -1 && e[1] == -3 && e[2] == +3 && e[3] == +1, "dibit mapping 0xB4 -> -1 -3 +3 +1 (1.2)");
    }

    // ---- synthetic channel ----
    Tx tx;
    tx.gap(300);
    // A: voice 3200 with META text, 30 frames, end bit, EoT
    uint8_t metaText[14] = { 0x11 };
    memcpy(metaText + 1, "HELLO M17    ", 13);
    uint8_t lA[30], lB[30], lC[30], lD[30];
    uint16_t tVoice = 1 | (2 << 1) | (0 << 3) | (0 << 5) | (5 << 7);   // stream, voice, no encryption, META text, CAN 5
    makeLsf(lA, "TEST1", "ECHO", tVoice, metaText);
    std::vector<std::vector<uint8_t>> sentA;
    tx.preamble(true);
    tx.lsfFrame(lA);
    for (int i = 0; i < 30; i++) {
        uint8_t p[16];
        for (int k = 0; k < 16; k++) { p[k] = (uint8_t)(i * 7 + k); }
        sentA.push_back(std::vector<uint8_t>(p, p + 16));
        tx.streamFrame(lA, i % 6, (uint16_t)(i | (i == 29 ? 0x8000 : 0)), p);
    }
    tx.eot();
    tx.gap(400);
    // B: AES-128 encrypted voice: not played
    uint8_t nonce[14] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14 };
    makeLsf(lB, "TEST2", "@ALL", (uint16_t)(1 | (2 << 1) | (2 << 3) | (0 << 5)), nonce);
    tx.preamble(true);
    tx.lsfFrame(lB);
    for (int i = 0; i < 12; i++) { uint8_t p[16] = { (uint8_t)i }; tx.streamFrame(lB, i % 6, (uint16_t)(i | (i == 11 ? 0x8000 : 0)), p); }
    tx.eot();
    tx.gap(400);
    // C: voice + data (Codec 2 1600), 2 frames lost in the middle
    uint8_t noMeta[14] = {};
    makeLsf(lC, "TEST3", "ECHO", (uint16_t)(1 | (3 << 1)), noMeta);
    tx.preamble(true);
    tx.lsfFrame(lC);
    for (int i = 0; i < 18; i++) {
        uint8_t p[16] = { 0xC0, (uint8_t)i };
        if (i == 7 || i == 8) { tx.lostFrame(); continue; }
        tx.streamFrame(lC, i % 6, (uint16_t)(i | (i == 17 ? 0x8000 : 0)), p);
    }
    tx.eot();
    tx.gap(400);
    // D: late join: stream frames only (no preamble / LSF), from frame number 100
    makeLsf(lD, "TEST4", "M17-M17 C", tVoice & ~0x0780, noMeta);
    for (int i = 0; i < 24; i++) { uint8_t p[16] = { 0xD0, (uint8_t)i }; tx.streamFrame(lD, (100 + i) % 6, (uint16_t)((100 + i) | (i == 23 ? 0x8000 : 0)), p); }
    tx.eot();
    tx.gap(300);

    auto x = tx.render(800.0, 350.0, 25.0, 7);
    m17::Receiver rx;
    m17::Link link;
    std::vector<m17::Transmission> done;
    int voiceCalls = 0, voiceLost = 0, rate1600 = 0, voiceB = 0;
    std::vector<std::vector<uint8_t>> gotA;
    link.setEvents([&](const m17::Transmission& t, int k) { if (k == m17::Link::EV_END) { done.push_back(t); } });
    link.setVoice([&](const uint8_t* p, int rate) {
        const m17::Transmission& t = link.current();
        if (!p) { voiceLost++; return; }
        voiceCalls++;
        if (rate == 1600) { rate1600++; }
        if (t.lsfValid && m17::decodeAddress(t.lsf.src) == "TEST1") { gotA.push_back(std::vector<uint8_t>(p, p + 16)); }
        if (t.lsfValid && m17::decodeAddress(t.lsf.src) == "TEST2") { voiceB++; }
    });
    rx.setCallback([&](const m17::RxFrame& f) { link.onFrame(f, rx); });
    for (size_t i = 0; i < x.size(); i += 4096) { rx.process(x.data() + i, (int)std::min<size_t>(4096, x.size() - i)); }
    link.reset();

    CHECK(done.size() == 4, "4 transmissions (got %d)", (int)done.size());
    if (done.size() >= 4) {
        const m17::Transmission& a = done[0];
        CHECK(a.lsfValid && !a.lsfFromLich && m17::decodeAddress(a.lsf.src) == "TEST1" && m17::decodeAddress(a.lsf.dst) == "ECHO", "A: LSF TEST1 -> ECHO");
        CHECK(a.lsf.can == 5 && a.lsf.dataType == 2 && a.playable && a.codecRate == 3200, "A: CAN 5, voice, played at 3200 bit/s");
        CHECK(a.frames == 30 && a.lost == 0 && a.endReason == 1, "A: 30 frames, none lost, ended by the last frame (frames %d lost %d end %d)", a.frames, a.lost, a.endReason);
        CHECK(a.text == "HELLO M17" && a.textComplete, "A: META text \"%s\"", a.text.c_str());
        CHECK(gotA == sentA, "A: speech payloads as sent (%d)", (int)gotA.size());
        CHECK(std::fabs(a.freqHz() - 350.0) < 30.0, "A: carrier offset %.1f Hz (350)", a.freqHz());
        CHECK(std::fabs(a.devPerUnit() - 800.0) < 60.0, "A: deviation %.0f Hz per unit (800)", a.devPerUnit());
        CHECK(a.ber() < 0.01, "A: BER %.4f", a.ber());
        const m17::Transmission& b = done[1];
        CHECK(b.lsfValid && b.lsf.encType == 2 && !b.playable && voiceB == 0 && b.frames == 12, "B: AES encrypted, 12 frames, not played (3.1.2)");
        const m17::Transmission& c = done[2];
        CHECK(c.lsfValid && c.lsf.dataType == 3 && c.codecRate == 1600 && rate1600 == 16, "C: voice+data at 1600 bit/s (%d frames)", rate1600);
        CHECK(c.frames == 16 && c.lost == 2, "C: 16 frames, 2 lost (frames %d lost %d)", c.frames, c.lost);
        const m17::Transmission& d = done[3];
        CHECK(d.lsfFromLich && d.lsfValid && m17::decodeAddress(d.lsf.src) == "TEST4" && m17::decodeAddress(d.lsf.dst) == "M17-M17 C", "D: late join, LSF from the LICH: %s -> %s",
              m17::decodeAddress(d.lsf.src).c_str(), m17::decodeAddress(d.lsf.dst).c_str());
        CHECK(d.frames == 24 && d.endReason == 1, "D: 24 frames (got %d)", d.frames);
    }
    CHECK(voiceLost >= 2, "substitute audio for the lost frames (%d)", voiceLost);

    // ---- transmitter measurements (1.3, 1.5) on transmission A ----
    if (done.size() >= 1) {
        const m17::MeasResult& m = done[0].meas;
        CHECK(m.nFrames == 31, "meas: 31 frames measured (LSF + 30) (%d)", m.nFrames);
        CHECK(std::fabs(m.devOuter - 2400.0) < 24.0 && std::fabs(m.devInner - 800.0) < 8.0, "meas: deviation outer %.1f / inner %.1f Hz (2400 / 800)", m.devOuter, m.devInner);
        CHECK(std::fabs(m.carrierHz - 350.0) < 10.0, "meas: carrier %.1f Hz (350)", m.carrierHz);
        CHECK(m.fskErrPct < 3.0, "meas: FSK error %.2f %% at 25 dB SNR", m.fskErrPct);
        CHECK(m.rateValid && std::fabs(m.ratePpm) < 5.0, "meas: symbol rate %+.2f ppm (0)", m.ratePpm);
    }

    // ---- symbol rate +60 ppm, deviation +4 % (resampled input), BERT mode with 2 bit errors and a lost frame ----
    {
        uint8_t ref[32];
        {
            m17::Prbs9 g;
            for (int i = 0; i < 32; i++) { ref[i] = g.generate() ? 1 : 0; }
            uint32_t w = 0;
            for (int i = 0; i < 32; i++) { w = (w << 1) | ref[i]; }
            CHECK(w == 0x08C272ACu, "PRBS9: first 32 bits 0x%08X (0x08C272AC, G.1)", w);
        }
        Tx t2;
        t2.gap(300);
        t2.preamble(false);   // BERT preamble -3 +3 (Table 2.3)
        m17::Prbs9 g;
        const int NF = 60;
        for (int f = 0; f < NF; f++) {
            uint8_t b[m17::BERT_BITS];
            for (int i = 0; i < m17::BERT_BITS; i++) { b[i] = g.generate() ? 1 : 0; }
            if (f == 20) { b[50] ^= 1; b[120] ^= 1; }   // 2 bit errors in the contents
            if (f == 40) { t2.lostFrame(); continue; }   // one frame not sent
            t2.bertFrame(b);
        }
        t2.eot();
        t2.gap(300);
        auto y = t2.render(832.0, -120.0, 30.0, 5);   // 2496 / 832 Hz: +4 %
        // +60 ppm symbol rate: the signal read 60 ppm faster (linear interpolation)
        const double e = 60e-6;
        std::vector<std::complex<float>> z;
        for (double tt = 0.0; tt < (double)y.size() - 2; tt += 1.0 + e) {
            size_t i = (size_t)tt;
            float fr = (float)(tt - (double)i);
            z.push_back(y[i] * (1.0f - fr) + y[i + 1] * fr);
        }
        m17::Receiver r3;
        m17::Link l3;
        std::vector<m17::Transmission> d3;
        l3.setEvents([&](const m17::Transmission& t, int k) { if (k == m17::Link::EV_END) { d3.push_back(t); } });
        r3.setCallback([&](const m17::RxFrame& f) { l3.onFrame(f, r3); });
        r3.process(z.data(), (int)z.size());
        l3.reset();
        CHECK(d3.size() == 1, "BERT: one transmission (%d)", (int)d3.size());
        if (!d3.empty()) {
            const m17::Transmission& b = d3[0];
            CHECK(b.bert && b.frames == NF - 1 && b.endReason == 2, "BERT: %d frames, ended by EoT (%d)", b.frames, b.endReason);
            CHECK(b.bertSynced && b.bertErrors == 2 && b.bertResyncs == 0, "BERT: PRBS9 synchronised, %ld bit errors (2), resyncs %d", b.bertErrors, b.bertResyncs);
            long want = (long)(NF - 1) * m17::BERT_BITS - 18;
            CHECK(b.bertBits >= want - 20 && b.bertBits <= want, "BERT: %ld bits counted (%ld)", b.bertBits, want);
            const m17::MeasResult& m = b.meas;
            CHECK(std::fabs(m.devOuter - 2496.0) < 25.0 && std::fabs(m.devInner - 832.0) < 9.0, "meas: deviation outer %.1f / inner %.1f Hz (2496 / 832)", m.devOuter, m.devInner);
            CHECK(m.rateValid && std::fabs(m.ratePpm - 60.0) < 5.0, "meas: symbol rate %+.2f ppm (+60)", m.ratePpm);
            CHECK(std::fabs(m.carrierHz - (-120.0)) < 10.0, "meas: carrier %.1f Hz (-120)", m.carrierHz);
        }
    }

    // ---- packet mode (2.9, 3.3): SMS of 3 frames, APRS of 1 frame, a packet with a frame missing ----
    {
        uint32_t v = 0;
        const uint8_t e1[] = { 0xC2, 0x80 }, e2[] = { 0xF7, 0xBF, 0xBF, 0xBF }, bad[] = { 0xC1, 0xBF };
        CHECK(m17::decodeDataType(e1, 2, v) == 2 && v == 0x80 && m17::decodeDataType(e2, 4, v) == 4 && v == 0x1FFFFF && m17::decodeDataType(bad, 2, v) == 0,
              "data type specifier: C2 80 = 0x80, F7 BF BF BF = 0x1FFFFF, overlong C1 BF invalid (Table 3.19)");
        Tx t5;
        t5.gap(300);
        uint8_t lP[30], noMeta2[14] = {};
        makeLsf(lP, "TEST5", "DB0XYZ", (uint16_t)(0 | (3 << 7)), noMeta2);   // packet mode, CAN 3
        const char* sms = "Hallo M17, das ist eine SMS ueber mehr als zwei Rahmen.";
        std::vector<uint8_t> p1{ 0x05 };
        p1.insert(p1.end(), sms, sms + strlen(sms) + 1);
        t5.preamble(true); t5.lsfFrame(lP); t5.packet(p1); t5.eot(); t5.gap(300);
        const char* aprs = "!4903.50N/07201.75W-";
        std::vector<uint8_t> p2{ 0x02 };
        p2.insert(p2.end(), aprs, aprs + strlen(aprs));
        t5.preamble(true); t5.lsfFrame(lP); t5.packet(p2); t5.eot(); t5.gap(300);
        t5.preamble(true); t5.lsfFrame(lP); t5.packet(p1, 1); t5.eot(); t5.gap(300);
        auto y = t5.render(800.0, 150.0, 25.0, 13);
        m17::Receiver r5;
        m17::Link l5;
        std::vector<m17::Transmission> d5;
        l5.setEvents([&](const m17::Transmission& t, int k) { if (k == m17::Link::EV_END) { d5.push_back(t); } });
        r5.setCallback([&](const m17::RxFrame& f) { l5.onFrame(f, r5); });
        r5.process(y.data(), (int)y.size());
        l5.reset();
        CHECK(d5.size() == 3, "packets: 3 transmissions (%d)", (int)d5.size());
        if (d5.size() == 3) {
            const m17::Transmission& a = d5[0];
            CHECK(a.packet && a.pktComplete && a.pktCrcOk && a.pktTypeValid && a.pktType == 5 && a.pktText == sms && a.frames == 3,
                  "SMS: 3 frames, CRC ok, protocol 0x05, text \"%s\"", a.pktText.c_str());
            CHECK(m17::decodeAddress(a.lsf.src) == "TEST5" && a.lsf.can == 3, "SMS: LSF TEST5, CAN 3");
            const m17::Transmission& b = d5[1];
            CHECK(b.pktCrcOk && b.pktType == 2 && b.pktData == aprs && b.frames == 1, "APRS: 1 frame, protocol 0x02, \"%s\"", b.pktData.c_str());
            double la = 0, lo = 0;
            CHECK(m17::parseAprsPosition(b.pktData, la, lo) && std::fabs(la - 49.0583333) < 1e-6 && std::fabs(lo + 72.0291667) < 1e-6, "APRS position %.5f, %.5f (49.05833, -72.02917)", la, lo);
            const m17::Transmission& c = d5[2];
            CHECK(c.pktComplete && !c.pktCrcOk && c.pktText.empty(), "packet with a frame missing: not taken (CRC)");
        }
    }

    // ---- calibration tone (1.3): +3 +3 -3 -3 and +1 +1 -1 -1, 2 s each ----
    {
        for (int outer = 1; outer >= 0; outer--) {
            Tx t4;
            t4.gap(100);
            t4.tone(outer != 0, 9600);
            t4.gap(100);
            auto y = t4.render(800.0, 200.0, 30.0, 9);
            m17::Receiver r4;
            m17::ToneMeter tm;
            r4.setToneCallback([&](const m17::ToneBlock& b) { tm.add(b); });
            r4.process(y.data(), (int)y.size());
            const m17::ToneResult& t = tm.result();
            double nom = outer ? m17::TONE_OUTER_HZ : m17::TONE_INNER_HZ;
            CHECK(t.valid && t.outer == (outer != 0) && std::fabs(t.ampHz - nom) < 0.01 * nom, "tone %s: %.1f Hz peak (%.0f), %d blocks", outer ? "+3+3-3-3" : "+1+1-1-1", t.ampHz, nom, t.blocks);
            CHECK(std::fabs(t.carrierHz - 200.0) < 10.0 && t.rateValid && std::fabs(t.ratePpm) < 10.0, "tone: carrier %.1f Hz (200), rate %+.1f ppm (0)", t.carrierHz, t.ratePpm);
        }
    }

    // noise only: no transmission
    {
        Tx n;
        n.gap(48000 / 10 * 4);   // 4 s
        auto y = n.render(800.0, 0.0, -200.0, 3);
        for (auto& v : y) { v = std::complex<float>(0.0f, 0.0f); }
        std::mt19937 rng(11);
        std::normal_distribution<float> g(0.0f, 0.1f);
        for (auto& v : y) { v = std::complex<float>(g(rng), g(rng)); }
        m17::Receiver r2;
        m17::Link l2;
        int ev = 0;
        l2.setEvents([&](const m17::Transmission&, int k) { if (k == m17::Link::EV_START) { ev++; } });
        r2.setCallback([&](const m17::RxFrame& f) { l2.onFrame(f, r2); });
        r2.process(y.data(), (int)y.size());
        CHECK(ev == 0, "noise: no transmission (%d)", ev);
    }
    // ---- preamble (1.4.1), end marker (1.4.5), transmit filter (1.3), course, EN 300 113 reference ----
    {
        // run one channel; results by transmission id, with the ones that come later
        auto runAll = [](std::vector<std::complex<float>>& y, std::vector<m17::Transmission>& out) {
            m17::Receiver r;
            m17::Link l;
            l.setEvents([&](const m17::Transmission& t, int k) {
                if (k == m17::Link::EV_END) { out.push_back(t); }
                if (k == m17::Link::EV_LATE) { for (auto& o : out) { if (o.id == t.id) { o = t; } } }
            });
            r.setCallback([&](const m17::RxFrame& f) { l.onFrame(f, r); });
            r.setRfCallback([&](uint64_t id, const m17::RfResult& rr) { l.onRf(id, rr); });
            for (size_t i = 0; i < y.size(); i += 4096) { r.process(y.data() + i, (int)std::min<size_t>(4096, y.size() - i)); }
            l.reset();
        };
        uint8_t lE[30], noMeta2[14] = {};
        makeLsf(lE, "TEST5", "ECHO", (uint16_t)(1 | (2 << 1)), noMeta2);
        auto voice = [&](Tx& t, int nf) {
            t.lsfFrame(lE);
            for (int i = 0; i < nf; i++) { uint8_t p[16] = { 0xE0, (uint8_t)i }; t.streamFrame(lE, i % 6, (uint16_t)(i | (i == nf - 1 ? 0x8000 : 0)), p); }
        };
        // E: correct, RRC over 16 symbols, ramps of 5 ms; F: BERT preamble before an LSF, 100 symbols, no end marker
        Tx t6(16);
        t6.rampMs = 5.0;
        t6.gap(7200);                  // 1.5 s of noise: receiver noise measured
        t6.preamble(true);
        voice(t6, 60);
        t6.eot();
        t6.gap(4800);
        {
            std::vector<int> p;
            for (int i = 0; i < 100; i++) { p.push_back((i & 1) ? +3 : -3); }   // ends with +3 = first LSF sync symbol
            t6.add(p);
        }
        voice(t6, 30);
        t6.gap(4800);
        auto y6 = t6.render(800.0, 150.0, 90.0, 21);
        std::vector<m17::Transmission> d6;
        runAll(y6, d6);
        CHECK(d6.size() == 2, "E/F: 2 transmissions (%d)", (int)d6.size());
        if (d6.size() == 2) {
            const m17::Transmission& e = d6[0];
            const m17::Transmission& f = d6[1];
            CHECK(e.preValid && e.preSyms >= 192 - m17::PRE_SYMS_TOL && e.preSyms <= 192 && e.preLastOk, "E: preamble %d symbols, last symbol opposite to the sync burst (1.4.1)", e.preSyms);
            CHECK(std::fabs(e.preDevHz - 2400.0) < 24.0, "E: preamble deviation %.1f Hz (2400)", e.preDevHz);
            CHECK(e.eotChecked && e.eotSyms == 192, "E: end marker %d symbols (192, 1.4.5)", e.eotSyms);
            CHECK(f.preValid && f.preSyms >= 100 - m17::PRE_SYMS_TOL && f.preSyms <= 100 && !f.preLastOk, "F: preamble %d symbols, wrong pattern", f.preSyms);
            CHECK(f.eotChecked && f.eotSyms == 0, "F: no end marker (%d)", f.eotSyms);
            const m17::FilterResp& h = e.meas.filt;
            CHECK(h.valid && std::fabs(h.passDevDb) < 0.2, "E: transmit filter %.2f dB from the ideal RRC at %.0f Hz (1.3: 0.5 dB)", h.passDevDb, h.passAtHz);
            CHECK(!h.stopLimited && h.stopDb < -40.0, "E: stopband %.1f dB at %.0f Hz, noise of the estimate %.1f dB", h.stopDb, h.stopAtHz, h.noiseDb);
            CHECK((int)e.meas.trace.size() == 61 && std::fabs(e.meas.trace[30].carrierHz - 150.0) < 5.0, "E: course of 61 frames, carrier %.1f Hz", e.meas.trace.empty() ? 0.0 : e.meas.trace[30].carrierHz);
            CHECK(e.meas.settleValid && std::fabs(e.meas.settleHz) < 3.0, "E: settling %.1f Hz (0)", e.meas.settleHz);
            const m17::RfResult& rf = e.rf;
            CHECK(rf.frames == 61 && rf.floorValid, "E: adjacent channel power over %d frames, receiver noise measured", rf.frames);
            printf("   E: ACP %.1f / %.1f / %.1f / %.1f dBc, floor %.1f / %.1f dBc, switching on %.1f / %.1f, off %.1f / %.1f dBc (floor %.1f)\n",
                   rf.acpDbc[0], rf.acpDbc[1], rf.acpDbc[2], rf.acpDbc[3], rf.floorDbc[1], rf.floorDbc[2], rf.onDbc[0], rf.onDbc[1], rf.offDbc[0], rf.offDbc[1], rf.transFloorDbc);
            // M17 itself (4FSK +-2400 Hz, RRC alpha 0.5): about -49.5 dBc in the adjacent
            // channel through the annex C filter (independent FFT check of the same signal)
            CHECK(std::fabs(rf.acpAdj() + 49.5) < 1.5 && rf.acpAlt() < -80.0, "E: adjacent %.1f (-49.5), alternate %.1f dBc", rf.acpAdj(), rf.acpAlt());
            CHECK(rf.onValid && rf.offValid && rf.modPeakValid && rf.trans() < rf.modPeakDbc + 3.0, "E: transients with 5 ms ramps %.1f dBc, peaks of the modulation alone %.1f dBc", rf.trans(), rf.modPeakDbc);
            CHECK(f.rf.onValid && f.rf.offValid, "F: switching on and off found");
        }
        // G: the same switched hard (no ramp): transients well above
        Tx t7(16);
        t7.gap(7200);
        t7.preamble(true);
        voice(t7, 30);
        t7.eot();
        t7.gap(4800);
        auto y7 = t7.render(800.0, 150.0, 90.0, 22);
        std::vector<m17::Transmission> d7;
        runAll(y7, d7);
        if (d7.size() == 1 && d6.size() == 2) {
            CHECK(d7[0].rf.transValid() && d7[0].rf.trans() > d6[0].rf.trans() + 10.0, "G: switched hard %.1f dBc against %.1f with ramps", d7[0].rf.trans(), d6[0].rf.trans());
        }
        else { CHECK(false, "G: one transmission (%d)", (int)d7.size()); }
        // H: RRC over 8 symbols only (truncated): stopband above -40 dB
        Tx t8(4);
        t8.gap(300);
        t8.preamble(true);
        voice(t8, 50);
        t8.eot();
        t8.gap(300);
        auto y8 = t8.render(800.0, 0.0, 45.0, 23);
        std::vector<m17::Transmission> d8;
        runAll(y8, d8);
        if (!d8.empty()) {
            const m17::FilterResp& h = d8[0].meas.filt;
            CHECK(h.valid && h.stopDb > -40.0 && !h.stopLimited, "H: RRC over 4 symbols: stopband %.1f dB at %.0f Hz (fails 1.3)", h.stopDb, h.stopAtHz);
        }
        else { CHECK(false, "H: one transmission"); }
    }
    // ---- end of a stream and TYPE (2.8, 3.1.2, 3.2.5, draft 3.0.0) ----
    {
        uint8_t none[14] = {}, l1[30], l2[30];
        std::vector<m17::Transmission> d;
        int played = 0;
        auto run = [&](Tx& t, double snr, unsigned seed) {
            d.clear();
            played = 0;
            auto y = t.render(800.0, 0.0, snr, seed);
            m17::Receiver r;
            m17::Link lk;
            lk.setEvents([&](const m17::Transmission& x, int k) { if (k == m17::Link::EV_END) { d.push_back(x); } });
            lk.setVoice([&](const uint8_t* p, int) { if (p) { played++; } });
            r.setCallback([&](const m17::RxFrame& f) { lk.onFrame(f, r); });
            for (size_t i = 0; i < y.size(); i += 4096) { r.process(y.data() + i, (int)std::min<size_t>(4096, y.size() - i)); }
            lk.reset();
        };
        auto frames = [](Tx& t, const uint8_t* l, int first, int n, bool last) {
            for (int i = first; i < first + n; i++) {
                uint8_t p[16];
                for (int k = 0; k < 16; k++) { p[k] = (uint8_t)(i * 31 + k * 7); }
                t.streamFrame(l, i % 6, (uint16_t)(i | (last && i == first + n - 1 ? 0x8000 : 0)), p);
            }
        };
        auto src = [&](size_t i) { return i < d.size() && d[i].lsfValid ? m17::decodeAddress(d[i].lsf.src) : std::string("?"); };
        makeLsf(l1, "TEST1", "@ALL", 0x0005, none);
        makeLsf(l2, "TEST2", "@ALL", 0x0005, none);
        // aborted without an end bit, the next one starts within 240 ms; 192 symbols: on the frame timing of the first
        for (int gap : { 20, 96, 192, 500 }) {
            Tx t;
            t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 20, false);
            t.gap(gap); t.preamble(true); t.lsfFrame(l2); frames(t, l2, 0, 24, true); t.eot(); t.gap(600);
            run(t, 25.0, 3);
            CHECK(d.size() == 2 && src(0) == "TEST1" && d[0].frames == 20 && d[0].endReason == 4 && src(1) == "TEST2" && !d[1].lsfFromLich && d[1].frames == 24 && d[1].lost == 0,
                  "I: new LSF %.0f ms after an aborted stream ends it", gap / 4.8);
        }
        // the same on the frame timing, LSF of the second one not received
        {
            Tx t;
            t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 20, false);
            t.gap(192 * 3); frames(t, l2, 0, 24, true); t.eot(); t.gap(600);
            run(t, 25.0, 4);
            CHECK(d.size() == 2 && d[0].frames == 20 && src(1) == "TEST2", "I: another stream without its LSF is no part of the first (%d, %s)", (int)d.size(), src(1).c_str());
        }
        // preamble and LSF burst in the contents of a frame that can be read
        {
            Tx t;
            t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 20, true); t.eot(); t.gap(600);
            const size_t at = 200 + 192 * 12 + 60;
            for (int i = 0; i < 16; i++) { t.sym[at + i] = (i & 1) ? -3.0f : 3.0f; }
            const auto w = m17::wordSymbols(m17::SYNC_LSF);
            for (int i = 0; i < 8; i++) { t.sym[at + 16 + i] = (float)w[i]; }
            run(t, 25.0, 5);
            CHECK(d.size() == 1 && d[0].frames == 20 && d[0].lost == 0, "I: LSF burst in the contents is ignored");
        }
        // noise after an aborted stream does not hold it (6 frame periods)
        {
            int late = 0;
            for (unsigned s = 0; s < 12; s++) {
                Tx t;
                t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 8, false); t.gap(192 * 16);
                run(t, 20.0, s);
                if (d.empty() || d[0].lost > 7) { late++; }
            }
            CHECK(late <= 2, "I: end 240 ms after an aborted stream, noise behind it (%d of 12 later)", late);
        }
        // signed stream: authentication frame and signature
        {
            Tx t;
            makeLsf(l1, "TEST1", "@ALL", 0x0805, none);
            t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 20, false);
            const uint16_t fn[5] = { 0x7FFB, 0x7FFC, 0x7FFD, 0x7FFE, 0xFFFF };
            for (int i = 0; i < 5; i++) { uint8_t p[16] = { 0x5A, (uint8_t)i }; t.streamFrame(l1, (20 + i) % 6, fn[i], p); }
            t.eot(); t.gap(600);
            run(t, 25.0, 6);
            CHECK(d.size() == 1 && d[0].frames == 25 && d[0].lost == 0 && d[0].endReason == 1 && played == 20, "J: signature frames received, not played, none lost (lost %d, played %d)", d.empty() ? -1 : d[0].lost, played);
        }
        // packet with an encryption type: discarded
        {
            Tx t;
            makeLsf(l1, "TEST1", "@ALL", (uint16_t)(2 << 3), none);
            t.gap(200); t.preamble(true); t.lsfFrame(l1); t.packet({ 0x05, 'H', 'I', 0 }); t.eot(); t.gap(600);
            run(t, 25.0, 7);
            CHECK(d.size() == 1 && d[0].pktCrcOk && d[0].pktDiscarded && d[0].pktText.empty() && d[0].pktData.empty(), "K: packet with an encryption type discarded");
        }
        // TYPE of the draft 3.0.0
        struct { uint16_t type; bool play, stream; int enc, sub, can; } T[] = {
            { 0x2000, true, true, 0, 3, 0 }, { 0x2015, true, true, 0, 1, 5 }, { 0x2205, false, true, 1, 0, 5 }, { 0x2CF7, false, true, 2, 2, 7 },
            { 0x2E07, false, true, 3, 3, 7 }, { 0x1005, false, true, 0, 3, 5 }, { 0x3005, false, true, 0, 3, 5 }, { 0xF003, false, false, 0, 3, 3 } };
        for (const auto& c : T) {
            makeLsf(l1, "TEST1", "@ALL", c.type, none);
            m17::Lsf x;
            x.parse(l1);
            bool ok = x.draft3 && x.stream == c.stream && x.encType == c.enc && x.encSub == c.sub && x.can == c.can;
            if (c.stream) {
                Tx t;
                t.gap(200); t.preamble(true); t.lsfFrame(l1); frames(t, l1, 0, 8, true); t.eot(); t.gap(600);
                run(t, 25.0, 8);
                ok = ok && d.size() == 1 && d[0].frames == 8 && played == (c.play ? 8 : 0);
            }
            CHECK(ok, "L: draft 3.0.0 TYPE %04X %s", c.type, c.play ? "played" : "not played");
        }
    }
    printf("%s\n", fails ? "M17 test FAILED" : "M17 test passed");
    return fails ? 1 : 0;
}
