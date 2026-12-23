// Unit test of the P25 phase 1 receiver (p25_phy.h, p25_rx.h, p25_rf.h, p25_link.h;
// TIA-102.BAAA-A, limits TIA-102.CAAB-D, methods TIA-102.CAAA-E): codes against the matrices and examples of the
// standard, then synthetic signals at 144 kS/s with deviation, carrier, clock, filter,
// switching and adjacent channel power set to known values.
//   test_p25              the checks
//   test_p25 voice|tone <file>  writes a transmission as cf32, 144 kS/s (program tests)
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "p25_link.h"

using namespace p25;
static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static bool near(double a, double b, double t) { return std::fabs(a - b) <= t; }
using cf = std::complex<float>;
static std::mt19937 rnd(7);

// ---- transmitter: raised cosine and shaping filter (9.3, 9.4), FM; CQPSK (9.5) ----
struct Tx {
    double outer = DEV_OUTER, carrier = 0.0, clockPpm = 0.0, rampMs = 2.0;
    double snrDb = 60.0, amp = 0.1, seconds = 0.0, start = 1.5;
    double pullHz = 0.0, pullMs = 3.0;      // frequency offset at switching on, falls as exp(-t / pullMs)
    double offPullHz = 0.0, offMs = 6.0;    // carrier pulled in the last offMs before switching off
    bool shaping = true, cqpsk = false;
    std::vector<int> s;
    std::vector<std::pair<int, int>> mute;  // symbols [from, to) not sent (fading)
    std::vector<cf> make(unsigned seed) const {
        const int64_t n = (int64_t)(seconds * 144000.0);
        const double T = 30.0 * (1.0 - clockPpm * 1e-6), t0 = start * 144000.0;
        const int Q = 20, H = 20 * 30;
        // pulse: inverse Fourier integral of the filter, 1 / 4800 s per symbol
        std::vector<float> tab(2 * H * Q + 1);
        for (int i = 0; i <= H * Q; i++) {
            const double t = (double)i / (Q * 144000.0);
            double v = 0.0;
            for (int g = 0; g < 1000; g++) { const double f = (g + 0.5) * 2.88; v += (shaping && !cqpsk ? txFilter(f) : raisedCosine(f)) * std::cos(2.0 * M_PI * f * t); }
            tab[H * Q + i] = tab[H * Q - i] = (float)(2.0 * v * 2.88 / 4800.0);
        }
        std::vector<float> e(n, 0.0f);
        std::vector<cf> b(n, cf(0, 0));
        double phi = 0.0;
        for (size_t q = 0; q < s.size(); q++) {
            const double c = t0 + (double)q * T;
            phi += s[q] * M_PI / 4.0;
            const cf a = cqpsk ? cf((float)std::cos(phi), (float)std::sin(phi)) : cf((float)(s[q] * outer / 3.0), 0.0f);
            for (int64_t m = (int64_t)std::ceil(c - H); m <= (int64_t)std::floor(c + H); m++) {
                if (m >= 0 && m < n) { b[m] += a * tab[(size_t)std::llround((m - c + H) * Q)]; }
            }
        }
        const double on = t0 - 0.5 * T, off = t0 + ((double)s.size() - 0.5) * T, r = (std::max)(rampMs * 144.0, 1e-3);
        for (int64_t m = 0; m < n && !s.empty(); m++) {
            const double d = m < on ? on - m : m > off ? m - off : 0.0;
            e[m] = d < r ? (float)(0.5 + 0.5 * std::cos(M_PI * d / r)) : 0.0f;
        }
        for (const auto& u : mute) { for (int64_t m = (int64_t)(t0 + u.first * T); m < (int64_t)(t0 + u.second * T); m++) { e[m] = 0.0f; } }
        std::mt19937 rng(seed);
        std::normal_distribution<float> nd(0.0f, (float)(amp * std::sqrt(0.5 * std::pow(10.0, -snrDb / 10.0) * 144.0 / 12.5)));
        std::vector<cf> x(n);
        double ph = 0.0;
        for (int64_t i = 0; i < n; i++) {
            double f = carrier + (cqpsk ? 0.0 : b[i].real());
            if (pullHz != 0.0 && i > on - r) { f += pullHz * std::exp(-(i - on + r) / (pullMs * 144.0)); }
            if (offPullHz != 0.0 && i > off + r - offMs * 144.0) { f += offPullHz; }
            ph += 2.0 * M_PI * f / 144000.0;
            cf v((float)std::cos(ph), (float)std::sin(ph));
            if (cqpsk) { v *= b[i]; }
            x[i] = v * (float)(amp * e[i]) + cf(nd(rng), nd(rng));
        }
        return x;
    }
};

// ---- data units ----
struct Call {
    int nac = 0x293, status = 2;                  // status dibit: 2 unknown, 1 / 3 repeater
    int algid = ALG_CLEAR, kid = 0;
    LinkControl lc;
    Call() { lc.lcf = 0; lc.dest = 10200; lc.src = 1234567; }
};
static std::vector<uint8_t> lastVoice;
static bool silent = false;
static void unit(Tx& tx, const Call& c, int duid) {
    const int N = unitSyms(duid);
    std::vector<uint8_t> b(2 * N, 0);
    for (int i = 0; i < 48; i++) { b[i] = SYNC_WORD >> (47 - i) & 1; }
    const uint64_t w = encodeNid(c.nac, duid);
    for (int i = 0; i < 64; i++) { b[NID_AT + i] = w >> (63 - i) & 1; }
    uint8_t info[120] = {};
    if (duid == DU_HDR) { Header h; h.algid = c.algid; h.kid = c.kid; h.tgid = c.lc.group() ? (int)c.lc.dest : 0; h.write(info); encodeWord(W_HEADER, info, b.data()); }
    if (duid == DU_TERMLC || duid == DU_LDU1) { c.lc.write(info); encodeWord(duid == DU_LDU1 ? W_LC : W_TERMLC, info, b.data()); }
    if (duid == DU_LDU2) { putBits(info + 72, 8, c.algid); putBits(info + 80, 16, c.kid); encodeWord(W_ES, info, b.data()); }
    if (duid == DU_LDU1 || duid == DU_LDU2) {
        lastVoice.clear();
        for (int f = 0; f < 9; f++) {
            for (int i = 0; i < 144; i++) { b[voiceAt(f) + i] = silent ? 0 : rnd() & 1; }
            lastVoice.insert(lastVoice.end(), b.begin() + voiceAt(f), b.begin() + voiceAt(f) + 144);
        }
        for (int k = 0; k < 2; k++) { putBits(&b[LSD_AT + 16 * k], 16, CYC16.encode(rnd() & 255)); }
    }
    if (duid == DU_PDU || duid == DU_TSBK) { for (int i = BODY_AT; i < BODY_AT + 196; i++) { b[i] = rnd() & 1; } }
    for (int i = 0, k = 0; i < N; i++) {
        if (i % STATUS_EVERY == STATUS_EVERY - 1) { tx.s.push_back(symbolOf(c.status >> 1, c.status & 1)); }
        else { tx.s.push_back(symbolOf(b[k], b[k + 1])); k += 2; }
    }
}
static void call(Tx& tx, const Call& c, int ldus, bool head = true, int term = DU_TERM) {
    if (head) { unit(tx, c, DU_HDR); }
    for (int i = 0; i < ldus; i++) { unit(tx, c, i % 2 ? DU_LDU2 : DU_LDU1); }
    if (term >= 0) { unit(tx, c, term); }
    tx.seconds = tx.start + tx.s.size() / 4800.0 + 1.2;
}

struct Run {
    std::vector<Transmission> done;
    int voice = 0, lostVoice = 0;
    std::vector<uint8_t> last;
    ToneResult tone[2];
};
static Run run(const std::vector<cf>& x, double rfHz = 435e6) {
    Run r;
    auto link = std::make_unique<Link>();
    link->setFrequency(rfHz);
    link->setEvents([&](const Transmission& t, int kind) {
        if (kind == Link::EV_END) { r.done.push_back(t); }
        if (kind == Link::EV_LATE) { for (auto& d : r.done) { if (d.id == t.id) { d = t; } } }
    });
    link->setVoice([&](const Transmission&, const uint8_t* b, int n) {
        if (!b) { r.lostVoice += n; return -1; }
        r.voice += n;
        r.last.assign(b, b + n * 144);
        return -1;
    });
    link->setTone([&](bool high, const ToneResult& t) { r.tone[high] = t; });
    for (size_t i = 0; i < x.size(); i += 2880) { link->process(&x[i], (int)(std::min)((size_t)2880, x.size() - i)); }
    link->reset();
    for (const auto& t : r.done) {
        const auto& m = t.meas;
        printf("  tx kind %d nac %03X units %d lost %d ber %ld/%ld tg %ld src %u alg %d rpt %d cqpsk %d end %d | dev %.1f/%.1f f %.1f fid %.2f %% rate %.2f+-%.2f filt %.2f stop %.1f noise %.1f | acpr %.1f %.1f floor %.1f | on %d %.0f %.0f off %d %.0f\n",
               t.kind, t.nac, t.units, t.lost, t.bitErrors, t.bitsTotal, t.group(), t.lc.src, t.algid, t.repeater(), t.cqpsk(), t.endReason, m.devOuter, m.devInner, m.carrierHz, m.fskErrPct, m.ratePpm, m.rateSdPpm,
               m.filt.passDevDb, m.filt.stopDb, m.filt.noiseDb, t.rf.acprDb[0], t.rf.acprDb[1], t.rf.floor(), t.rf.onValid, t.rf.t1.worst(), t.rf.t2.worst(), t.rf.offValid, t.rf.t3.worst());
    }
    return r;
}

static void coding() {
    // rows of the generator matrices of 5.9 (octal)
    auto row = [](int n, int k, int at, std::initializer_list<int> want) {
        uint8_t c[36] = {};
        c[at] = 1;
        rsEncode(c, n, k);
        int i = k, bad = 0;
        for (int v : want) { bad += c[i++] != v; }
        return bad == 0;
    };
    CHECK(row(24, 12, 0, { 062, 044, 003, 025, 014, 016, 027, 003, 053, 004, 036, 047 }) && row(24, 12, 7, { 024, 022, 071, 056, 021, 035, 073, 042, 057, 074, 043, 076 })
          && row(24, 16, 0, { 051, 045, 067, 015, 064, 067, 052, 012 }) && row(24, 16, 12, { 062, 063, 074, 070, 005, 027, 037, 046 })
          && row(36, 20, 0, { 074, 037, 034, 006, 002, 007, 044, 064, 026, 014, 026, 044, 054, 013, 077, 005 })
          && row(36, 20, 19, { 034, 035, 002, 023, 021, 027, 022, 033, 064, 042, 005, 073, 051, 046, 073, 060 }), "Reed-Solomon codes: rows of the matrices of 5.9");
    CHECK(CYC16.encode(0x41) == 0x411E, "low speed data code: example of 5.6");
    bool par = true;
    for (int d : { DU_HDR, DU_TERM, DU_LDU1, DU_LDU2, DU_PDU, DU_TERMLC }) { par = par && (int)(encodeNid(0, d) & 1) == (d == DU_LDU1 || d == DU_LDU2); }
    CHECK(par, "network identifier: parity bits of table 8-4");
    int dmin = 99;
    for (int i = 1; i < 65536; i++) { dmin = (std::min)(dmin, popcount64(encodeNid(i >> 4, i & 15) >> 1)); }
    CHECK(dmin == 23, "network identifier: least distance %d", dmin);
    int g = 99, s = 99;
    for (uint32_t i = 1; i < 4096; i++) { g = (std::min)(g, dmr::Code<12, 12>::popcount(GOLAY24.encode(i))); }
    for (uint32_t i = 1; i < 64; i++) { s = (std::min)(s, dmr::Code<6, 12>::popcount(GOLAY18.encode(i))); }
    CHECK(g == 8 && s == 8, "Golay codes: least distance %d, %d", g, s);
    int wrong = 0, false_ = 0;
    for (int i = 0; i < 400; i++) {
        const WordKind k = (WordKind)(i % 4);
        uint8_t info[120], got[120], b[2 * LDU_SYMS] = {}, sent[2 * LDU_SYMS];
        for (auto& v : info) { v = rnd() & 1; }
        encodeWord(k, info, b);
        memcpy(sent, b, sizeof(b));
        const int ne = wordBits(k) / 40;
        std::vector<int> at;
        while ((int)at.size() < ne) { const int p = (int)(rnd() % wordBits(k)); if (std::find(at.begin(), at.end(), p) == at.end()) { at.push_back(p); b[wordAt(k, p)] ^= 1; } }
        const int e = decodeWord(k, b, got);
        if (e < 0) { wrong++; }
        else if (e != ne || memcmp(info, got, 6 * wordK(k)) || memcmp(b, sent, sizeof(b))) { false_++; }
    }
    CHECK(wrong <= 4 && false_ == 0, "words with 2.5 %% wrong bits (%d of 400 not decoded, %d wrong)", wrong, false_);
}

static void tone(Tx& tx, int level, double sec) { for (int i = 0; i < (int)(sec * 1200.0); i++) { for (int k : { 1, 1, -1, -1 }) { tx.s.push_back(k * level); } } tx.seconds = tx.start + tx.s.size() / 4800.0 + 1.0; }

int main(int argc, char** argv) {
    if (argc > 2) {
        silent = true;
        Tx tx;
        tx.carrier = 120.0; tx.snrDb = 80.0;
        if (!strcmp(argv[1], "tone")) { tone(tx, 3, 4.0); tone(tx, 1, 4.0); }
        else { Call c; call(tx, c, 40); }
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
        tx.outer = DEV_OUTER * 1.03; tx.carrier = 300.0; tx.clockPpm = 6.0; tx.snrDb = 80.0;
        Call c;
        c.lc.emergency = true;
        call(tx, c, 30, true, DU_TERMLC);
        const Run r = run(tx.make(1));
        CHECK(r.done.size() == 1 && r.done[0].units == 32 && r.done[0].lost == 0 && r.done[0].endReason == 1 && r.done[0].header && r.done[0].bitErrors == 0, "speech: one transmission of 32 data units without bit errors");
        if (r.done.size() == 1) {
            const auto& t = r.done[0];
            const auto& m = t.meas;
            CHECK(t.nac == 0x293 && t.group() == 10200 && t.lc.src == 1234567 && t.lc.emergency && t.clear() && !t.repeater() && !t.cqpsk(), "access code, talk group, unit, emergency, not encrypted, a radio");
            CHECK(r.voice == 270 && r.last == lastVoice, "speech frames as sent (%d)", r.voice);
            CHECK(near(m.devOuter, 1854, 3) && near(m.devInner, 618, 2) && near(m.carrierHz, 300, 2), "deviation +3 %%: %.1f / %.1f Hz, carrier %.1f Hz", m.devOuter, m.devInner, m.carrierHz);
            CHECK(m.rateValid && near(m.ratePpm, 6.0, 0.3), "symbol rate +6 ppm: %.2f +- %.2f", m.ratePpm, m.rateSdPpm);
            CHECK(m.fskErrPct < 0.6 && std::fabs(m.filt.passDevDb) < 0.1, "error magnitude %.2f %%, transmit filter %.2f dB", m.fskErrPct, m.filt.passDevDb);
            CHECK(t.rf.onValid && t.rf.offValid && std::fabs(t.rf.t1.worst()) < TRANS_MOD_HZ && std::fabs(t.rf.t2.worst()) < TRANS_MOD_HZ && std::fabs(t.rf.t3.worst()) < TRANS_MOD_HZ, "clean switching: %.0f, %.0f, %.0f Hz", t.rf.t1.worst(), t.rf.t2.worst(), t.rf.t3.worst());
        }
    }
    {
        // ideal transmitter behind a repeater: adjacent channel; without the shaping filter
        Tx tx;
        tx.snrDb = 95.0; tx.carrier = -400.0;
        Call c;
        c.status = 1;
        c.lc.lcf = 3; c.lc.dest = 7654321;
        call(tx, c, 14);
        Run r = run(tx.make(2), 145e6);
        CHECK(r.done.size() == 1 && r.done[0].repeater() && r.done[0].group() == -1 && r.done[0].lc.dest == 7654321, "repeater, call between units");
        CHECK(r.done.size() == 1 && near(r.done[0].rf.acpr(), ACPR_IDEAL_DB, 1.0) && r.done[0].rf.floorValid && r.done[0].rf.floor() > 85.0, "adjacent channel of an ideal transmitter %.1f dB", r.done.empty() ? 0.0 : r.done[0].rf.acpr());
        CHECK(r.done.size() == 1 && r.done[0].rf.times.t1 == 5.0, "times of 30 .. 300 MHz");
        tx.shaping = false;
        r = run(tx.make(2));
        CHECK(r.done.size() == 1 && r.done[0].meas.fskErrPct > 3.0 && near(r.done[0].meas.filt.passDevDb, 20.0 * std::log10(sinc4800(1900.0)), 0.1), "shaping filter missing: error magnitude %.1f %%, filter %.2f dB", r.done.empty() ? 0.0 : r.done[0].meas.fskErrPct, r.done.empty() ? 0.0 : r.done[0].meas.filt.passDevDb);
        tx.shaping = true; tx.snrDb = 45.0;
        r = run(tx.make(2));
        CHECK(r.done.size() == 1 && r.done[0].rf.acpr() < r.done[0].rf.floor() + ACPR_LIMITED_DB && r.done[0].rf.acpr() < ACPR_DB, "noise of the receiver told: %.1f dB", r.done.empty() ? 0.0 : r.done[0].rf.floor());
    }
    {
        // synthesiser settling and pulled when switched off
        Tx tx;
        tx.pullHz = 16000.0; tx.pullMs = 8.0; tx.offPullHz = -9000.0;
        Call c;
        call(tx, c, 8, false);
        c.nac = 0x123;
        // first data units are lost to the offset: the header late, so without one nothing is analysed
        const Run r = run(tx.make(4));
        CHECK(r.done.size() == 1 && !r.done[0].rf.onValid && r.done[0].rf.offValid && near(r.done[0].rf.t3.worst(), -9000, 1900), "switching off pulled by -9 kHz: %.0f Hz", r.done.empty() ? 0.0 : r.done[0].rf.t3.worst());
        Tx p;
        p.pullHz = 14000.0; p.pullMs = 6.0;
        p.s.assign(400, 1);
        for (size_t i = 0; i < p.s.size(); i++) { p.s[i] = i % 2 ? 1 : -1; }       // 83 ms in front of the header
        call(p, c, 8);
        const Run q = run(p.make(5));
        // 14 kHz falling with 6 ms: middle of the peaks over the first 0.8 ms 13 kHz, 10 ms later
        // 2.6 kHz; the low deviation pattern itself leaves the middle at 0
        CHECK(q.done.size() == 1 && q.done[0].rf.onValid && near(q.done[0].rf.t1.worst(), 12900, 900) && near(q.done[0].rf.t2.worst(), 2430, 700), "switching on: %.0f Hz in t1, %.0f Hz in t2", q.done.empty() ? 0.0 : q.done[0].rf.t1.worst(), q.done.empty() ? 0.0 : q.done[0].rf.t2.worst());
        CHECK(q.done.size() == 1 && near(q.done[0].rf.t1.worst(1000.0) - q.done[0].rf.t1.worst(), 1000, 1), "against the assigned frequency 1 kHz lower");
        // standard low deviation pattern, nothing pulled: the middle stays on the carrier (t1 with the half symbol at the start)
        p.pullHz = 0.0; p.snrDb = 80.0;
        p.s.clear();
        for (int i = 0; i < 400; i++) { p.s.push_back(i % 4 < 2 ? 1 : -1); }
        call(p, c, 8);
        const Run l = run(p.make(6));
        CHECK(l.done.size() == 1 && l.done[0].rf.onValid && std::fabs(l.done[0].rf.t1.worst()) < 500 && std::fabs(l.done[0].rf.t2.worst()) < 100, "low deviation pattern: %.0f Hz in t1, %.0f Hz in t2", l.done.empty() ? 0.0 : l.done[0].rf.t1.worst(), l.done.empty() ? 0.0 : l.done[0].rf.t2.worst());
    }
    {
        // encrypted, next transmission without a terminator
        Tx tx;
        Call c;
        c.algid = 0x84; c.kid = 77;
        call(tx, c, 6, true, -1);
        Call d;
        d.lc.src = 42;
        call(tx, d, 5);
        const Run r = run(tx.make(6));
        CHECK(r.done.size() == 2 && r.done[0].encrypted() && r.done[0].kid == 77 && r.done[0].endReason == 3 && r.done[1].lc.src == 42 && r.done[1].clear(), "encrypted call, next transmission without a terminator");
    }
    {
        // late entry, fading over 2 data units, no terminator
        Tx tx;
        tx.carrier = -900.0;
        Call c;
        call(tx, c, 16, false, -1);
        tx.mute.push_back({ 864 * 6 + 300, 864 * 8 + 300 });
        const Run r = run(tx.make(7));
        CHECK(r.done.size() == 1 && !r.done[0].header && r.done[0].endReason == 2 && r.done[0].lc.src == 1234567 && r.done[0].clear() && r.done[0].units >= 13 && r.done[0].lost >= 2, "late entry, fading, signal lost (%d data units, %d lost)", r.done.empty() ? 0 : r.done[0].units, r.done.empty() ? 0 : r.done[0].lost);
        CHECK(!r.done.empty() && near(r.done[0].meas.carrierHz, -900, 5), "carrier -900 Hz");
        Tx w;
        w.snrDb = 9.0;
        call(w, c, 16);
        const Run q = run(w.make(8));
        CHECK(q.done.size() == 1 && q.done[0].lc.src == 1234567 && q.done[0].bitErrors > 0 && q.done[0].units == 18 && !q.done[0].cqpsk() && q.done[0].meas.valid(), "9 dB C/N: received, bit error rate %.2f %%", q.done.empty() ? 0.0 : 100.0 * q.done[0].ber());
    }
    {
        // packets, trunking control channel
        Tx tx;
        Call c;
        for (int i = 0; i < 6; i++) { unit(tx, c, DU_PDU); }
        tx.seconds = tx.start + tx.s.size() / 4800.0 + 1.5;
        Run r = run(tx.make(9));
        CHECK(r.done.size() == 1 && r.done[0].kind == K_DATA && r.done[0].units == 6 && r.done[0].endReason == 2, "data packets (%d)", r.done.empty() ? 0 : r.done[0].units);
        Tx t;
        for (int i = 0; i < 20; i++) { unit(t, c, DU_TSBK); }
        t.seconds = t.start + t.s.size() / 4800.0 + 1.5;
        r = run(t.make(10));
        CHECK(r.done.size() == 1 && r.done[0].kind == K_TRUNK && r.done[0].units == 20, "trunking control channel");
    }
    {
        // deviation test patterns
        Tx tx;
        tone(tx, 3, 1.5);
        tone(tx, 1, 1.5);
        tx.outer = DEV_OUTER * 0.95; tx.carrier = 200.0;
        const Run r = run(tx.make(11));
        CHECK(r.done.empty() && r.tone[1].valid && near(r.tone[1].pos, 0.95 * TONE_HIGH_HZ, 10) && near(r.tone[1].neg, 0.95 * TONE_HIGH_HZ, 10) && near(r.tone[1].carrierHz, 200, 3), "high deviation pattern %.0f / %.0f Hz", r.tone[1].pos, r.tone[1].neg);
        CHECK(r.tone[0].valid && near(r.tone[0].pos, 0.95 * TONE_LOW_HZ, 6) && near(r.tone[0].neg, 0.95 * TONE_LOW_HZ, 6), "low deviation pattern %.0f / %.0f Hz", r.tone[0].pos, r.tone[0].neg);
    }
    {
        Tx tx;
        tx.cqpsk = true;
        Call c;
        c.status = 3;
        call(tx, c, 12);
        const Run r = run(tx.make(12));
        CHECK(!r.done.empty() && r.done[0].cqpsk() && !r.done[0].meas.valid(), "CQPSK told, not measured");
        Tx z;
        z.seconds = 8.0; z.snrDb = 0.0;
        CHECK(run(z.make(13)).done.empty(), "nothing found in noise");
    }
    printf("%d failures\n", fails);
    return fails ? 1 : 0;
}
