// Unit test of the C4FM (System Fusion) receiver (ysf_phy.h, ysf_rx.h, ysf_link.h; Yaesu
// Amateur Radio Digital Standards 1.02): channel coding against a FICH received from a
// radio, then synthetic signals at 144 kS/s in all data types, wide and narrow, with
// deviation, carrier, clock, switching and adjacent channel power set to known values.
//   test_ysf              the checks
//   test_ysf vd2|vw <file>  writes a transmission as cf32, 144 kS/s (program tests)
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "ysf_link.h"

using namespace ysf;
static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static bool near(double a, double b, double t) { return std::fabs(a - b) <= t; }
using cf = std::complex<float>;
static std::mt19937 rnd(7);

// ---- transmitter: RRC (alpha 0.2), FM, raised cosine power ramps ----
struct Tx {
    double outer = 2700.0, carrier = 0.0, clockPpm = 0.0, rampMs = 2.0;
    double posScale = 1.0;
    double seconds = 0.0, snrDb = 60.0, amp = 0.1;
    std::vector<int> s;               // symbols, one after the other
    double start = 1.5;               // s
    std::vector<std::pair<int, int>> mute;   // symbols [from, to) not sent (fading)
    std::vector<cf> make(unsigned seed) const {
        const int64_t n = (int64_t)(seconds * 144000.0);
        const double T = 30.0 * (1.0 - clockPpm * 1e-6), t0 = start * 144000.0;
        std::vector<float> f(n, 0.0f), e(n, 0.0f);
        const int Q = 20, H = 20 * 30;
        std::vector<float> tab(2 * H * Q + 1);
        for (size_t i = 0; i < tab.size(); i++) {
            const double t = (double)((int64_t)i - H * Q) / (Q * 30.0), a = 0.2;
            tab[i] = (float)(std::fabs(t) < 1e-9 ? 1.0 - a + 4.0 * a / M_PI
                             : std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9 ? a / std::sqrt(2.0) * ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a)))
                             : (std::sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * std::cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - 16.0 * a * a * t * t)));
        }
        for (size_t q = 0; q < s.size(); q++) {
            const double c = t0 + (double)q * T;
            for (int64_t m = (int64_t)std::ceil(c - H); m <= (int64_t)std::floor(c + H); m++) {
                if (m >= 0 && m < n) { f[m] += (float)(s[q] * outer / 3.0) * tab[(size_t)std::llround((m - c + H) * Q)]; }
            }
        }
        const double on = t0 - 0.5 * T, off = t0 + ((double)s.size() - 0.5) * T, r = (std::max)(rampMs * 144.0, 1e-3);
        for (int64_t m = 0; m < n && !s.empty(); m++) {
            const double d = m < on ? on - m : m > off ? m - off : 0.0;
            e[m] = d < r ? (float)(0.5 + 0.5 * std::cos(M_PI * d / r)) : 0.0f;
        }
        for (const auto& u : mute) { for (int64_t m = (int64_t)(t0 + u.first * T); m < (int64_t)(t0 + u.second * T); m++) { e[m] = 0.0f; } }
        // snrDb: carrier to noise in 12.5 kHz
        std::mt19937 rng(seed);
        std::normal_distribution<float> nd(0.0f, (float)(amp * std::sqrt(0.5 * std::pow(10.0, -snrDb / 10.0) * 144.0 / 12.5)));
        std::vector<cf> x(n);
        double ph = 0.0;
        for (int64_t i = 0; i < n; i++) {
            ph += 2.0 * M_PI * (f[i] * (f[i] > 0.0f ? posScale : 1.0) + carrier) / 144000.0;
            x[i] = cf((float)(amp * e[i] * std::cos(ph)) + nd(rng), (float)(amp * e[i] * std::sin(ph)) + nd(rng));
        }
        return x;
    }
};

// ---- frames ----
static std::string pad(const std::string& s, size_t n) { std::string o = s; o.resize(n, ' '); return o; }
struct Call {
    std::string dest = "**********", src = "N0CALL", down, up, rem = "";   // rem: 20 characters
    int cm = 0, mr = 0, sc = 0, dt = DT_VD2;
    bool narrow = false, voip = false;
    std::string csd(int k) const { return k == 0 ? pad(dest, 10) + pad(src, 10) : k == 1 ? pad(down, 10) + pad(up, 10) : pad(rem, 20); }
};
static std::vector<uint8_t> lastVoice;                 // vocoder bits of the last frame sent
static void add(Tx& tx, const Fich& f, const uint8_t* payload) {
    uint8_t b[960];
    for (int i = 0; i < 40; i++) { b[i] = SYNC_WORD >> (39 - i) & 1; }
    encodeFich(f, b + 40);
    memcpy(b + 240, payload, 720);
    for (int i = 0; i < 480; i++) { tx.s.push_back(symbolOf(b[2 * i], b[2 * i + 1])); }
}
static void put(uint8_t* p, int at, int piece, int step, const std::string& data) {
    uint8_t a[360];
    const int bytes = (int)data.size(), total = 2 * (bytes * 8 + 20);
    encodeDch((const uint8_t*)data.data(), bytes, a);
    for (int i = 0; i < total; i++) { p[at + i / piece * step + i % piece] = a[i]; }
}
static void header(Tx& tx, const Call& c, int fi) {
    uint8_t p[720];
    put(p, 0, 72, 144, c.csd(0));
    put(p, 72, 72, 144, c.csd(1));
    add(tx, Fich::make(fi, c.cm, 0, 0, c.narrow, c.mr, c.voip, c.dt, c.sc), p);
}
static bool silent = false;
static void comm(Tx& tx, const Call& c, int fn, int ft) {
    uint8_t p[720];
    for (auto& v : p) { v = silent ? 0 : rnd() & 1; }
    if (c.dt == DT_VD1) {
        put(p, 0, 72, 144, fn < 3 ? c.csd(fn) : pad("text", 20));
        lastVoice.clear();
        for (int i = 0; i < 5; i++) { lastVoice.insert(lastVoice.end(), p + 144 * i + 72, p + 144 * i + 144); }
    }
    else if (c.dt == DT_VD2) {
        put(p, 0, 40, 144, fn < 6 ? c.csd(fn / 2).substr(10 * (fn % 2), 10) : pad("text", 10));
        lastVoice.clear();
        for (int i = 0; i < 5; i++) {
            uint8_t v[49];
            for (auto& b : v) { b = silent ? 0 : rnd() & 1; }
            encodeVch2(v, p + 144 * i + 40);
            lastVoice.insert(lastVoice.end(), v, v + 49);
        }
    }
    else if (c.dt == DT_VOICE) {
        if (ft == 1 && fn == 0) { put(p, 0, 360, 360, c.csd(2)); }
        lastVoice.assign(p, p + 720);
    }
    else {
        for (int k = 0; k < 2; k++) { const int nr = 2 * fn + k; put(p, 72 * k, 72, 144, nr < 3 ? c.csd(nr) : pad("data", 20)); }
    }
    add(tx, Fich::make(FI_COMM, c.cm, fn, ft, c.narrow, c.mr, c.voip, c.dt, c.sc), p);
}
static void call(Tx& tx, const Call& c, int frames, bool head = true, bool term = true) {
    tx.outer *= c.narrow ? 0.5 : 1.0;
    if (head) { header(tx, c, FI_HEADER); }
    for (int i = 0; i < frames; i++) {
        if (c.dt == DT_VOICE) { comm(tx, c, i < 2 ? i : 0, i < 2 ? 1 : 0); }
        else { const int n = c.dt == DT_VD1 ? 4 : c.dt == DT_VD2 ? 7 : 5; comm(tx, c, i % n, n - 1); }
    }
    if (term) { header(tx, c, FI_TERM); }
    tx.seconds = (std::max)(tx.seconds, tx.start + tx.s.size() / 4800.0 + 1.0);
}

struct Run {
    std::vector<Transmission> done;
    int voice[3] = {}, lostVoice = 0;
    std::vector<uint8_t> last;
};
static Run run(const std::vector<cf>& x) {
    Run r;
    auto link = std::make_unique<Link>();
    link->setEvents([&](const Transmission& t, int kind) {
        if (kind == Link::EV_END) { r.done.push_back(t); }
        if (kind == Link::EV_LATE) { for (auto& d : r.done) { if (d.id == t.id) { d = t; } } }
    });
    link->setVoice([&](const Transmission&, VoiceKind k, const uint8_t* b, int n) {
        if (!b) { r.lostVoice += n; return -1; }
        r.voice[k] += n;
        r.last.assign(b, b + n * voiceBits(k));
        return -1;
    });
    for (size_t i = 0; i < x.size(); i += 2880) { link->process(&x[i], (int)(std::min)((size_t)2880, x.size() - i)); }
    link->reset();
    for (const auto& t : r.done) {
        const auto& m = t.meas;
        printf("  tx dt %d frames %d lost %d ber %ld/%ld '%s' > '%s' end %d | dev %.1f/%.1f f %.1f acc %.2f %% rate %.2f+-%.2f filt %.2f stop %.1f noise %.1f | peak +%.0f -%.0f n%.0f over %d/%d | acp %.1f %.1f %.1f %.1f floor %.1f on %d %.1f off %d %.1f mod %.1f\n",
               t.fich.dt(), t.frames, t.lost, t.bitErrors, t.bitsTotal, t.source().c_str(), t.destination().c_str(), t.endReason, m.devOuter, m.devInner, m.carrierHz, m.fskErrPct, m.ratePpm, m.rateSdPpm,
               m.filt.passDevDb, m.filt.stopDb, m.filt.noiseDb, t.peakPos, t.peakNeg, t.peakNoise, t.peakOver, t.peakFrames, t.rf.acpDbc[0], t.rf.acpDbc[1], t.rf.acpDbc[2], t.rf.acpDbc[3], t.rf.floorDbc[1],
               t.rf.onValid, (std::max)(t.rf.onDbc[0], t.rf.onDbc[1]), t.rf.offValid, (std::max)(t.rf.offDbc[0], t.rf.offDbc[1]), t.rf.modPeakDbc);
    }
    return r;
}

static void coding() {
    // CRC of 4.5: remainder property, whitening sequence of PN(9,5) with a period of 511
    int ones = 0;
    for (int i = 0; i < 511; i++) { ones += whiteBit(i); }
    static const uint8_t w0[16] = { 1, 0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 1, 1, 1 };
    bool ok = ones == 256;
    for (int i = 0; i < 16; i++) { ok = ok && whiteBit(i) == w0[i]; }
    CHECK(ok, "whitening PN(9,5): start and balance");
    // header FICH as sent by a radio (FTM-400D, V/D mode type 2)
    static const char* air = "213D38A4BE3121FC3123CF8280E0944BB300767C4FDC230728";
    const Fich f = Fich::make(FI_HEADER, 0, 0, 6, false, 0, false, DT_VD2, 0);
    uint8_t a[200];
    Fich g;
    g.v = 0x20060200u;
    encodeFich(g, a);
    int bad = 0;
    for (int i = 0; i < 200; i++) { bad += a[i] != (uint8_t)((air[i / 4] <= '9' ? air[i / 4] - '0' : air[i / 4] - 'A' + 10) >> (3 - i % 4) & 1); }
    CHECK(bad == 0 && g.fi() == FI_HEADER && g.dt() == DT_VD2 && !g.narrow() && g.ft() == f.ft(), "FICH of a radio coded alike (%d differences)", bad);
    int wrong = 0;
    for (int i = 0; i < 200; i++) {
        float s[200];
        const Fich r = Fich::make((int)(rnd() % 4), 3, (int)(rnd() % 8), (int)(rnd() % 8), rnd() & 1, (int)(rnd() % 3), rnd() & 1, (int)(rnd() % 4), (int)(rnd() % 128));
        encodeFich(r, a);
        for (int k = 0; k < 10; k++) { a[rnd() % 200] ^= 1; }
        for (int k = 0; k < 200; k++) { s[k] = a[k] ? 1.0f : -1.0f; }
        Fich q;
        if (!decodeFich(s, q) || q.v != r.v) { wrong++; }
    }
    CHECK(wrong <= 16, "FICH with 10 wrong bits of 200 (%d of 200 not decoded)", wrong);
    for (int bytes : { 10, 20 }) {
        wrong = 0;
        for (int i = 0; i < 200; i++) {
            uint8_t d[20], e[20], c[360];
            float s[360];
            for (auto& v : d) { v = (uint8_t)rnd(); }
            encodeDch(d, bytes, c);
            const int n = 2 * (bytes * 8 + 20);
            for (int k = 0; k < n / 40; k++) { c[rnd() % n] ^= 1; }
            for (int k = 0; k < n; k++) { s[k] = c[k] ? 1.0f : -1.0f; }
            if (!decodeDch(s, bytes, e) || memcmp(d, e, bytes)) { wrong++; }
        }
        CHECK(wrong <= 10, "data channel of %d bytes with 2.5 %% wrong bits (%d of 200 not decoded)", bytes, wrong);
    }
    uint8_t v[49], c[104], r[49];
    for (auto& b : v) { b = rnd() & 1; }
    encodeVch2(v, c);
    c[0] ^= 1; c[50] ^= 1;
    const int e = decodeVch2(c, r);
    CHECK(memcmp(v, r, 27) == 0 && e >= 1, "V/D mode type 2 speech: majority of the repeated bits (%d errors)", e);
}

int main(int argc, char** argv) {
    if (argc > 2) {
        silent = true;
        Tx tx;
        tx.carrier = 120.0; tx.snrDb = 45.0;
        Call c;
        c.down = "RPT-DL"; c.up = "RPT-UL"; c.rem = "R0001R0002     E0001";
        c.dt = !strcmp(argv[1], "vw") ? DT_VOICE : DT_VD2;
        c.mr = c.dt == DT_VOICE ? 0 : 1;
        call(tx, c, 60);
        auto x = tx.make(3);
        FILE* f = fopen(argv[2], "wb");
        if (!f) { return 1; }
        fwrite(x.data(), sizeof(cf), x.size(), f);
        fclose(f);
        return 0;
    }
    coding();
    {
        Tx tx;
        tx.outer = 2700.0 * 1.03; tx.carrier = 300.0; tx.clockPpm = 4.0;
        Call c;
        c.down = "RPT-DL"; c.up = "RPT-UL"; c.rem = "R0001R0002     E0001"; c.mr = 1; c.sc = 42;
        call(tx, c, 60);
        const Run r = run(tx.make(1));
        CHECK(r.done.size() == 1 && r.done[0].frames == 62 && r.done[0].lost == 0 && r.done[0].endReason == 1 && r.done[0].header && r.done[0].bitErrors == 0, "V/D mode type 2: one transmission of 62 frames without bit errors");
        if (r.done.size() == 1) {
            const auto& t = r.done[0];
            CHECK(t.source() == "N0CALL" && t.destination() == "*" && t.csd.down == "RPT-DL" && t.csd.up == "RPT-UL" && t.csd.rem[1] == "R0002" && t.csd.rem[2].empty() && t.csd.rem[3] == "E0001" && t.fich.downlink() && t.fich.sc() == 42 && !t.fich.sqlOff(), "call signs, repeater, IDs, squelch code");
            CHECK(r.voice[V_AMBE49] == 300 && r.last == lastVoice && t.dataBytes == 80, "speech frames as sent (%d), %d bytes of data", r.voice[V_AMBE49], t.dataBytes);
            const auto& m = t.meas;
            CHECK(near(m.devOuter, 2781, 4) && near(m.devInner, 927, 3) && near(m.carrierHz, 300, 2), "deviation +3 %%: %.1f / %.1f Hz, carrier %.1f Hz", m.devOuter, m.devInner, m.carrierHz);
            CHECK(m.rateValid && near(m.ratePpm, 4.0, 0.3), "symbol rate +4 ppm: %.2f +- %.2f", m.ratePpm, m.rateSdPpm);
            CHECK(m.fskErrPct < 1.0 && std::fabs(m.filt.passDevDb) < 0.1, "modulation accuracy %.2f %%, transmit filter %.2f dB", m.fskErrPct, m.filt.passDevDb);
        }
    }
    {
        Tx tx;
        tx.snrDb = 75.0;
        Call c;
        c.dt = DT_VOICE; c.rem = "               E0002"; c.dest = "N0DEST"; c.cm = 3;
        call(tx, c, 60);
        Run r = run(tx.make(2));
        CHECK(r.done.size() == 1 && r.voice[V_IMBE144] == 2 + 59 * 5 && r.last == lastVoice && r.done[0].destination() == "N0DEST" && r.done[0].csd.rem[3] == "E0002", "voice FR mode with sub header");
        if (r.done.size() == 1) {
            const auto& t = r.done[0];
            CHECK(near(t.peak(), 5030.0, 80.0) && t.peakOver > 0 && t.peakOver < 20, "ideal transmitter: largest deviation %.0f Hz, above 4950 Hz in %d of %d frames", t.peak(), t.peakOver, t.peakFrames);
            CHECK(near(t.rf.acpAdj(), ACP_IDEAL_WIDE, 1.0) && t.rf.acpAlt() < -68.0, "adjacent channel of ideal wide C4FM %.1f dBc", t.rf.acpAdj());
            CHECK(t.rf.onValid && t.rf.offValid && t.rf.trans() < t.rf.modPeakDbc + 3.0, "ramps of 2 ms: nothing above the modulation (%.1f, modulation %.1f dBc)", t.rf.trans(), t.rf.modPeakDbc);
        }
        tx.rampMs = 0.0;
        r = run(tx.make(3));
        CHECK(r.done.size() == 1 && r.done[0].rf.trans() > r.done[0].rf.modPeakDbc + 3.0, "hard switching found: %.1f dBc", r.done.empty() ? 0.0 : r.done[0].rf.trans());
    }
    {
        Tx tx;
        tx.snrDb = 85.0;
        Call c;
        c.dt = DT_VD1; c.narrow = true;
        call(tx, c, 40);
        const Run r = run(tx.make(4));
        CHECK(r.done.size() == 1 && r.voice[V_AMBE72] == 200 && r.last == lastVoice && r.done[0].fich.narrow() && r.done[0].source() == "N0CALL", "V/D mode type 1, narrow");
        if (r.done.size() == 1) {
            const auto& t = r.done[0];
            CHECK(near(t.meas.devOuter, 1350, 3) && near(t.meas.devInner, 450, 2), "narrow: %.1f / %.1f Hz", t.meas.devOuter, t.meas.devInner);
            CHECK(near(t.rf.acpAdj(), ACP_IDEAL_NARROW, 2.5), "adjacent channel of ideal narrow C4FM %.1f dBc", t.rf.acpAdj());
        }
    }
    {
        // radio ID mode, data; two transmissions in a row, the second without the end of the first
        Tx tx;
        Call c;
        c.dt = DT_DATA; c.cm = 1; c.dest = "ABCDEVWXYZ";
        call(tx, c, 5, true, false);
        Call d;
        d.src = "N1CALL";
        call(tx, d, 8);
        const Run r = run(tx.make(5));
        CHECK(r.done.size() == 2 && r.done[0].dataBytes == 7 * 20 && r.done[0].source() == "VWXYZ" && r.done[0].destination() == "ABCDE" && r.done[0].endReason == 3 && r.done[1].source() == "N1CALL", "data FR mode with radio IDs, next transmission without a terminator");
    }
    {
        // late entry, fading over 2 frames, no terminator
        Tx tx;
        tx.carrier = -900.0;
        Call c;
        call(tx, c, 30, false, false);
        tx.mute.push_back({ 480 * 12 + 100, 480 * 14 + 100 });
        const Run r = run(tx.make(6));
        CHECK(r.done.size() == 1 && !r.done[0].header && r.done[0].endReason == 2 && r.done[0].source() == "N0CALL" && r.done[0].frames >= 27 && r.done[0].lost >= 5, "late entry, fading, signal lost (%d frames)", r.done.empty() ? 0 : r.done[0].frames);
        CHECK(!r.done.empty() && near(r.done[0].meas.carrierHz, -900, 5), "carrier -900 Hz");
        Tx w;
        w.snrDb = 8.0;
        call(w, c, 40);
        const Run q = run(w.make(7));
        CHECK(q.done.size() == 1 && q.done[0].source() == "N0CALL" && q.done[0].bitErrors > 0 && q.done[0].frames > 35, "8 dB C/N: received, bit error rate %.2f %%", q.done.empty() ? 0.0 : 100.0 * q.done[0].ber());
        Tx z;
        z.seconds = 8.0; z.snrDb = 0.0;
        CHECK(run(z.make(8)).done.empty(), "nothing found in noise");
    }
    printf("%d failures\n", fails);
    return fails ? 1 : 0;
}
