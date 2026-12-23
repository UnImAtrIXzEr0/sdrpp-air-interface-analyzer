// Unit test of the NXDN receiver (nxdn_phy.h, nxdn_rx.h, nxdn_rf.h, nxdn_link.h; NXDN TS 1-A
// 1.3, limits NXDN TS 2-A 1.1): codes, then synthetic signals at 144 kS/s in both rates with
// deviation, carrier, clock, filter, switching and adjacent channel power set to known values.
//   test_nxdn              the checks
//   test_nxdn voice|voice96|tone <file>  writes a transmission as cf32, 144 kS/s (program tests)
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "nxdn_link.h"

using namespace nxdn;
static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static bool near(double a, double b, double t) { return std::fabs(a - b) <= t; }
using cf = std::complex<float>;
static std::mt19937 rnd(7);

// ---- transmitter: root raised cosine and shaping filter (3.4), FM ----
struct Tx {
    int rate = 0;
    double dev = 1.0, carrier = 0.0, clockPpm = 0.0, rampMs = 2.0;
    double snrDb = 60.0, amp = 0.1, seconds = 0.0, start = 1.5;     // C/N in the channel spacing
    double pullHz = 0.0, pullMs = 3.0;      // frequency offset at switching on, falls as exp(-t / pullMs)
    double offPullHz = 0.0, offMs = 6.0;    // carrier pulled in the last offMs before switching off
    bool shaping = true;
    std::vector<int> s;
    std::vector<std::pair<int, int>> mute;  // symbols [from, to) not sent (fading)
    explicit Tx(int r) : rate(r) {}
    void finish(double tail = 1.2) { seconds = start + s.size() / SYM_RATE[rate] + tail; }
    std::vector<cf> make(unsigned seed) const {
        const int64_t n = (int64_t)(seconds * 144000.0);
        const double sp = 144000.0 / SYM_RATE[rate], T = sp * (1.0 - clockPpm * 1e-6), t0 = start * 144000.0;
        const int Q = 20, H = 20 * (int)sp;
        // pulse: inverse Fourier integral of the filter
        std::vector<float> tab(2 * H * Q + 1);
        for (int i = 0; i <= H * Q; i++) {
            const double t = (double)i / (Q * sp);        // symbols
            double v = 0.0;
            for (int g = 0; g < 600; g++) { const double f = (g + 0.5) * 4.8; v += (shaping ? txFilter(f) : fsk4::rrcIdeal(f, ALPHA)) * std::cos(2.0 * M_PI * f / 4800.0 * t); }
            tab[H * Q + i] = tab[H * Q - i] = (float)(2.0 * v * 4.8 / 4800.0);
        }
        std::vector<float> e(n, 0.0f), b(n, 0.0f);
        for (size_t q = 0; q < s.size(); q++) {
            const double c = t0 + (double)q * T, a = s[q] * dev * DEV_OUTER[rate] / 3.0;
            for (int64_t m = (int64_t)std::ceil(c - H); m <= (int64_t)std::floor(c + H); m++) {
                if (m >= 0 && m < n) { b[m] += (float)a * tab[(size_t)std::llround((m - c + H) * Q)]; }
            }
        }
        const double on = t0 - 0.5 * T, off = t0 + ((double)s.size() - 0.5) * T, r = (std::max)(rampMs * 144.0, 1e-3);
        for (int64_t m = 0; m < n && !s.empty(); m++) {
            const double d = m < on ? on - m : m > off ? m - off : 0.0;
            e[m] = d < r ? (float)(0.5 + 0.5 * std::cos(M_PI * d / r)) : 0.0f;
        }
        for (const auto& u : mute) { for (int64_t m = (int64_t)(t0 + u.first * T); m < (int64_t)(t0 + u.second * T); m++) { e[m] = 0.0f; } }
        std::mt19937 rng(seed);
        std::normal_distribution<float> nd(0.0f, (float)(amp * std::sqrt(0.5 * std::pow(10.0, -snrDb / 10.0) * 144000.0 / SPACING[rate])));
        std::vector<cf> x(n);
        double ph = 0.0;
        for (int64_t i = 0; i < n; i++) {
            double f = carrier + b[i];
            if (pullHz != 0.0 && i > on - r) { f += pullHz * std::exp(-(i - on + r) / (pullMs * 144.0)); }
            if (offPullHz != 0.0 && i > off + r - offMs * 144.0) { f += offPullHz; }
            ph += 2.0 * M_PI * f / 144000.0;
            x[i] = cf((float)std::cos(ph), (float)std::sin(ph)) * (float)(amp * e[i]) + cf(nd(rng), nd(rng));
        }
        return x;
    }
};

// ---- frames ----
struct Call {
    int ran = 17;
    bool outbound = false;
    CallInfo c;
    Call(int rate) { c.type = CT_CONFERENCE; c.mode = rate ? 2 : 0; c.src = 1234; c.dst = 501; c.cipher = 0; }
};
static std::vector<uint8_t> lastVoice;
static bool silent = false;
struct Frame {
    int d[FRAME_SYMS] = {};
    explicit Frame(int lich) {
        for (int i = 0; i < SYNC_SYMS; i++) { d[i] = SYNC[i]; }
        encodeLich(lich, d + LICH_AT);
        for (int i = BODY_AT; i < FRAME_SYMS; i++) { d[i] = symbolOf(rnd() & 1, rnd() & 1); }
    }
    void bits(int at, const uint8_t* b, int n) { for (int i = 0; i < n / 2; i++) { d[at + i] = symbolOf(b[2 * i], b[2 * i + 1]); } }
    void channel(const Coding& k, int at, const uint8_t* info) { uint8_t a[MAX_AIR]; encode(k, info, a); bits(at, a, k.air()); }
    void send(Tx& tx) const { for (int i = 0; i < FRAME_SYMS; i++) { tx.s.push_back(i >= LICH_AT && scramble()[i - LICH_AT] ? -d[i] : d[i]); } }
};
static int lich(int rf, int fc, int option, bool out) { return rf << 5 | fc << 3 | option << 1 | (out ? 1 : 0); }
static void sacch(Frame& f, const Call& c, int structure, const uint8_t* b18) {
    uint8_t info[26] = {};
    putBits(info, 2, (uint32_t)structure); putBits(info + 2, 6, (uint32_t)c.ran);
    memcpy(info + 8, b18, 18);
    f.channel(C_SACCH, BODY_AT, info);
}
// both halves FACCH1 with a message, SACCH alone
static void signalling(Tx& tx, const Call& c, int msg) {
    Frame f(lich(RF_RDCH, FC_SACCH_NS, 0, c.outbound));
    uint8_t idle[18] = {}, m[80] = {};
    putBits(idle, 8, M_IDLE);
    sacch(f, c, 0, idle);
    c.c.write(m, msg);
    for (int h = 0; h < 2; h++) { f.channel(C_FACCH1, BODY_AT + 30 + 72 * h, m); }
    f.send(tx);
}
static void preamble(Tx& tx) {
    for (int i = 0; i < 12; i++) { for (int k : { 3, 3, -3, -3 }) { tx.s.push_back(k); } }
    tx.s.insert(tx.s.end(), PREAMBLE, PREAMBLE + 12);
}
// superframes of speech; stolen: FACCH1 in the first half of the first frame
static void speech(Tx& tx, const Call& c, int frames, int from = 0, bool steal = false) {
    uint8_t m[80] = {};
    c.c.write(m, M_VCALL);
    for (int i = from; i < from + frames; i++) {
        const bool st = steal && i == from;
        Frame f(lich(RF_RDCH, FC_SACCH_SF, st ? 1 : 3, c.outbound));
        sacch(f, c, 3 - i % 4, m + 18 * (i % 4));
        lastVoice.assign(288, 0);
        for (auto& v : lastVoice) { v = silent ? 0 : rnd() & 1; }
        f.bits(BODY_AT + 30, lastVoice.data(), 288);
        if (st) { f.channel(C_FACCH1, BODY_AT + 30, m); }
        f.send(tx);
        if (tx.rate && c.c.mode == 2) {
            // half rate speech at 9600 bit/s: every other frame carries none
            Frame g(lich(RF_RDCH, FC_IDLE, 0, c.outbound));
            uint8_t idle[80] = {};
            putBits(idle, 8, M_IDLE);
            sacch(g, c, 0, idle);
            for (int h = 0; h < 2; h++) { g.channel(C_FACCH1, BODY_AT + 30 + 72 * h, idle); }
            g.send(tx);
        }
    }
}
static void call(Tx& tx, const Call& c, int frames, bool head = true, bool term = true) {
    if (head) { preamble(tx); signalling(tx, c, M_VCALL); }
    speech(tx, c, frames);
    if (term) { signalling(tx, c, M_TX_REL); }
    tx.finish();
}

struct Run {
    std::vector<Transmission> done;
    int voice = 0, lostVoice = 0;
    std::vector<uint8_t> last;
    ToneResult tone[2][2];
    fsk4::EyeData eye;
};
static Run run(const std::vector<cf>& x, double rfHz = 435e6) {
    Run r;
    auto link = std::make_unique<Link>();
    link->setFrequency(rfHz);
    link->setEvents([&](const Transmission& t, int kind) {
        if (kind == Link::EV_END) { r.done.push_back(t); link->eye(r.eye); }
        if (kind == Link::EV_LATE) { for (auto& d : r.done) { if (d.id == t.id) { d = t; } } }
    });
    link->setVoice([&](const Transmission& t, const uint8_t* b, int n) {
        if (!b) { r.lostVoice += n; return -1; }
        r.voice += n;
        r.last.insert(r.last.end(), b, b + n * (t.fullRate() ? 144 : 72));
        return -1;
    });
    link->setTone([&](int rate, bool high, const ToneResult& t) { r.tone[rate][high] = t; });
    for (size_t i = 0; i < x.size(); i += 2880) { link->process(&x[i], (int)(std::min)((size_t)2880, x.size() - i)); }
    link->reset();
    for (const auto& t : r.done) {
        const auto& m = t.meas;
        printf("  tx rate %d kind %d ran %d frames %d lost %d ber %ld/%ld %d -> %d type %d mode %d ciph %d out %d end %d t %.3f-%.3f | dev %.1f/%.1f f %.1f err %.2f %% rate %.2f+-%.2f filt %.2f stop %.1f noise %.1f | acpr %.1f %.1f floor %.1f etsi %.1f %.1f floor %.1f | on %d %.0f %.0f off %d %.0f\n",
               t.rate, t.kind, t.ran, t.frames, t.lost, t.bitErrors, t.bitsTotal, t.call.src, t.call.dst, t.call.type, t.call.mode, t.call.cipher, t.outbound, t.endReason, t.startT, t.endT, m.devOuter, m.devInner, m.carrierHz, m.fskErrPct, m.ratePpm, m.rateSdPpm,
               m.filt.passDevDb, m.filt.stopDb, m.filt.noiseDb, t.rf.acprDb[0], t.rf.acprDb[1], t.rf.floor(), t.rf.etsiDb[0], t.rf.etsiDb[1], t.rf.etsiFloorDb, t.rf.onValid, t.rf.t1Hz, t.rf.t2Hz, t.rf.offValid, t.rf.t3Hz);
    }
    return r;
}

static void coding() {
    int n = 0;
    for (int v : scramble()) { n = n * 2 + v; if (n >= 1 << 9) { break; } }
    CHECK(scramble()[0] == 0 && scramble()[2] == 1 && scramble()[5] == 1 && scramble()[6] == 1 && scramble()[7] == 1 && scramble()[8] == 0, "scrambler begins with its initial value");
    int wrong = 0, falseOk = 0, bad = 0;
    const Coding* all[] = { &C_SACCH, &C_FACCH1, &C_UDCH, &C_CAC, &C_LONGCAC, &C_SHORTCAC };
    for (const Coding* c : all) {
        int k = 0;
        for (int i = 0; i < 2 * c->coded(); i++) { k += (i % 2 ? c->p2 : c->p1)[i / 2 % strlen(c->p1)] == '1'; }
        bad += k != c->air();
    }
    CHECK(bad == 0, "bits after puncturing: 60, 144, 348, 300, 252, 252");
    for (int i = 0; i < 600; i++) {
        const Coding& c = *all[i % 6];
        uint8_t info[MAX_CODED], got[MAX_CODED], air[MAX_AIR], sent[MAX_AIR];
        float soft[MAX_AIR];
        for (auto& v : info) { v = rnd() & 1; }
        encode(c, info, air);
        const int ne = c.air() / 60;
        for (int j = 0; j < c.air(); j++) { soft[j] = air[j] ? 1.0f : -1.0f; }
        std::vector<int> at;
        while ((int)at.size() < ne) { const int p = (int)(rnd() % c.air()); if (std::find(at.begin(), at.end(), p) == at.end()) { at.push_back(p); soft[p] = -soft[p]; } }
        const int e = decode(c, soft, got, sent);
        if (e < 0) { wrong++; }
        else if (e != ne || memcmp(info, got, c.info) || memcmp(air, sent, c.air())) { falseOk++; }
    }
    CHECK(wrong <= 12 && falseOk <= 1, "control channels with 1.7 %% wrong bits (%d of 600 not decoded, %d wrong)", wrong, falseOk);
}
static void tone(Tx& tx, int level, double sec) { for (int i = 0; i < (int)(sec * SYM_RATE[tx.rate] / 4.0); i++) { for (int k : { 1, 1, -1, -1 }) { tx.s.push_back(k * level); } } tx.finish(1.0); }

int main(int argc, char** argv) {
    if (argc > 2) {
        silent = true;
        Tx tx(strcmp(argv[1], "voice") ? 1 : 0);
        tx.carrier = 120.0; tx.snrDb = 80.0;
        if (!strcmp(argv[1], "tone")) { tone(tx, 3, 4.0); tone(tx, 1, 4.0); }
        else { Call c(tx.rate); if (tx.rate) { c.c.mode = 3; } call(tx, c, tx.rate ? 180 : 90); }
        auto x = tx.make(3);
        FILE* f = fopen(argv[2], "wb");
        if (!f) { return 1; }
        fwrite(x.data(), sizeof(cf), x.size(), f);
        fclose(f);
        return 0;
    }
    coding();
    const char* name[2] = { "4800 bit/s", "9600 bit/s" };
    for (int q = 0; q < 2; q++) {
        printf("%s\n", name[q]);
        const double D = DEV_OUTER[q];
        {
            Tx tx(q);
            tx.dev = 1.03; tx.carrier = 200.0; tx.clockPpm = 6.0; tx.snrDb = 80.0;
            Call c(q);
            c.c.emergency = true;
            if (q) { c.c.mode = 3; }
            call(tx, c, q ? 80 : 40);
            const int N = q ? 80 : 40;
            const Run r = run(tx.make(1));
            CHECK(r.done.size() == 1 && r.done[0].rate == q && r.done[0].frames == N + 2 && r.done[0].lost == 0 && r.done[0].endReason == 1 && r.done[0].bitErrors == 0, "speech: one transmission of %d frames without bit errors", N + 2);
            if (r.done.size() == 1) {
                const auto& t = r.done[0];
                const auto& m = t.meas;
                CHECK(t.ran == 17 && t.call.valid && t.call.src == 1234 && t.call.dst == 501 && t.call.group() && t.call.emergency && t.clear() && !t.outbound && t.kind == K_VOICE && t.fullRate() == (q == 1), "access number, units, emergency, not encrypted, a radio");
                CHECK(r.voice == N * (q ? 2 : 4) && r.last.size() == (size_t)N * 288 && std::equal(lastVoice.begin(), lastVoice.end(), r.last.end() - 288), "speech frames as sent (%d)", r.voice);
                CHECK(near(m.devOuter, 1.03 * D, 0.002 * D) && near(m.devInner, 1.03 * D / 3, 0.002 * D) && near(m.carrierHz, 200, 2), "levels +3 %%: %.1f / %.1f Hz, carrier %.1f Hz", m.devOuter, m.devInner, m.carrierHz);
                CHECK(m.rateValid && near(m.ratePpm, 6.0, 0.4), "symbol rate +6 ppm: %.2f +- %.2f", m.ratePpm, m.rateSdPpm);
                CHECK(m.fskErrPct < 0.8 && std::fabs(m.filt.passDevDb) < 0.15 && m.nSym >= FSK_MIN_SYMS, "FSK error %.2f %%, transmit filter %.2f dB", m.fskErrPct, m.filt.passDevDb);
                CHECK(t.rf.onValid && t.rf.offValid && std::fabs(t.rf.t1Hz) < TRANS_T2_HZ[q] && std::fabs(t.rf.t2Hz) < TRANS_T2_HZ[q] && std::fabs(t.rf.t3Hz) < TRANS_T2_HZ[q] && t.rf.times.t1 == 10.0, "clean switching: %.0f, %.0f, %.0f Hz", t.rf.t1Hz, t.rf.t2Hz, t.rf.t3Hz);
                CHECK(near(t.endT - t.startT, (N + 2) * (q ? 0.04 : 0.08), 0.01) && near(m.trace.back().t, (N + 1) * (q ? 0.04 : 0.08), 0.01), "duration %.2f s", t.endT - t.startT);
                double s = 0, w = 0;
                for (int i = 0; i < fsk4::EyeData::BINS; i++) { const double f = fsk4::EyeData::HMIN + (i + 0.5) * fsk4::EyeData::HBIN; if (f > D * 0.67) { s += r.eye.hist[i]; w += r.eye.hist[i] * f; } }
                CHECK(s > 0 && near(w / s, 1.03 * D, 40.0) && r.eye.nTr > 0 && std::fabs(r.eye.tr[0][10]) < 1.1 * D && std::fabs(r.eye.tr[0][10]) > 0.3 * D, "eye diagram and histogram in true frequencies (%.0f Hz)", s > 0 ? w / s : 0.0);
            }
        }
        {
            // ideal transmitter, outbound: adjacent channel; without the shaping filter; +10 %
            Tx tx(q);
            tx.snrDb = 95.0; tx.carrier = -150.0;
            Call c(q);
            c.outbound = true;
            c.c.type = CT_INDIVIDUAL; c.c.dst = 65000;
            if (q) { c.c.mode = 3; }
            call(tx, c, q ? 48 : 24);
            Run r = run(tx.make(2), 145e6);
            const bool ok = r.done.size() == 1;
            CHECK(ok && r.done[0].outbound && !r.done[0].call.group() && r.done[0].call.dst == 65000 && r.voice == 96, "repeater, individual call");
            CHECK(ok && near(r.done[0].rf.acpr(), ACPR_IDEAL_DB[q], 1.5) && r.done[0].rf.floorValid && r.done[0].rf.floor() > 85.0, "adjacent channel of an ideal transmitter %.1f dB, ETSI %.1f dB", ok ? r.done[0].rf.acpr() : 0.0, ok ? r.done[0].rf.etsi() : 0.0);
            CHECK(ok && r.done[0].rf.etsi() > 60.0 && r.done[0].rf.etsiFloorDb > 80.0 && r.done[0].rf.times.t1 == 5.0, "ETSI value, times of 30 .. 174 MHz");
            tx.shaping = false;
            r = run(tx.make(2));
            CHECK(r.done.size() == 1 && r.done[0].meas.fskErrPct > 3.0 && near(r.done[0].meas.filt.passDevDb, -20.0 * std::log10(sincT(1900.0)), 0.15) && near(r.done[0].meas.filt.passAtHz, q ? 1900 : 950, 1), "shaping filter missing: FSK error %.1f %%, filter %.2f dB", r.done.empty() ? 0.0 : r.done[0].meas.fskErrPct, r.done.empty() ? 0.0 : r.done[0].meas.filt.passDevDb);
            tx.shaping = true; tx.snrDb = 45.0;
            r = run(tx.make(2));
            CHECK(r.done.size() == 1 && r.done[0].rf.acpr() < r.done[0].rf.floor() + ACPR_LIMITED_DB && r.done[0].rf.acpr() < ACPR_DB, "noise of the receiver told: %.1f dB", r.done.empty() ? 0.0 : r.done[0].rf.floor());
        }
        {
            // synthesiser settling and pulled when switched off
            const double S = q ? 1.0 : 0.5;
            Tx p(q);
            p.pullHz = 14000.0 * S; p.pullMs = 6.0; p.offPullHz = -8000.0 * S;
            for (int i = 0; i < 100; i++) { p.s.push_back(i % 2 ? 1 : -1); }
            Call c(q);
            call(p, c, 16);
            const Run r = run(p.make(5));
            const bool ok = r.done.size() == 1;
            // falling with 6 ms: mean over the first millisecond 12.9 kHz, 10 ms later 2.43 kHz
            CHECK(ok && r.done[0].rf.onValid && near(r.done[0].rf.t1Hz, 12900 * S, 1300 * S) && near(r.done[0].rf.t2Hz, 2430 * S, 1200 * S), "switching on: %.0f Hz in t1, %.0f Hz in t2", ok ? r.done[0].rf.t1Hz : 0.0, ok ? r.done[0].rf.t2Hz : 0.0);
            CHECK(ok && r.done[0].rf.offValid && near(r.done[0].rf.t3Hz, -8000 * S, 3000 * S), "switching off pulled: %.0f Hz", ok ? r.done[0].rf.t3Hz : 0.0);
        }
        {
            // encrypted, next transmission without a release
            Tx tx(q);
            Call c(q);
            c.c.cipher = 3; c.c.key = 21;
            call(tx, c, 12, true, false);
            Call d(q);
            d.ran = 3; d.c.src = 42;
            call(tx, d, 12);
            const Run r = run(tx.make(6));
            CHECK(r.done.size() == 2 && r.done[0].encrypted() && r.done[0].call.key == 21 && r.done[0].endReason == 3 && r.done[0].call.mode == (q ? 2 : 0) && r.done[1].call.src == 42 && r.done[1].clear() && r.done[1].ran == 3, "encrypted call, next transmission without a release");
        }
        {
            // late entry, fading over 2 frames, frame stealing, no release
            Tx tx(q);
            tx.carrier = -300.0;
            Call c(q);
            if (q) { c.c.mode = 3; }
            speech(tx, c, 20, 2);
            speech(tx, c, 20, 22, true);
            tx.finish(1.5);
            tx.mute.push_back({ 192 * 12 + 60, 192 * 14 + 60 });
            const Run r = run(tx.make(7));
            const bool ok = r.done.size() == 1;
            CHECK(ok && r.done[0].endReason == 2 && r.done[0].call.src == 1234 && r.done[0].clear() && r.done[0].frames >= 37 && r.done[0].lost >= 2 && r.lostVoice >= (q ? 4 : 8), "late entry, fading, stealing, signal lost (%d frames, %d lost)", ok ? r.done[0].frames : 0, ok ? r.done[0].lost : 0);
            CHECK(ok && near(r.done[0].meas.carrierHz, -300, 5), "carrier -300 Hz");
            Tx w(q);
            w.snrDb = 11.0;
            call(w, c, 40);
            const Run v = run(w.make(8));
            CHECK(v.done.size() == 1 && v.done[0].call.src == 1234 && v.done[0].frames >= 38 && v.done[0].meas.valid(), "11 dB C/N: received, bit error rate %.2f %%", v.done.empty() ? 0.0 : 100.0 * v.done[0].ber());
        }
        {
            // data call, control channel of a repeater, access to it
            Tx tx(q);
            Call c(q);
            for (int i = 0; i < 12; i++) {
                Frame f(lich(RF_RDCH, FC_UDCH, 3, false));
                uint8_t info[184] = {};
                putBits(info + 2, 6, 17);
                if (i == 0) { c.c.write(info + 8, M_DCALL); } else { putBits(info + 8, 8, 0x0B); for (int j = 16; j < 184; j++) { info[j] = rnd() & 1; } }
                f.channel(C_UDCH, BODY_AT, info);
                f.send(tx);
            }
            tx.finish(1.5);
            Run r = run(tx.make(9));
            CHECK(r.done.size() == 1 && r.done[0].kind == K_DATA && r.done[0].frames == 12 && r.done[0].call.src == 1234 && r.done[0].meas.nFrames == 12, "data call (%d)", r.done.empty() ? 0 : r.done[0].frames);
            Tx t(q);
            for (int i = 0; i < 30; i++) {
                Frame f(lich(RF_RCCH, 0, 0, true));
                uint8_t info[152];
                for (auto& v : info) { v = rnd() & 1; }
                putBits(info + 2, 6, 9);
                f.channel(C_CAC, BODY_AT, info);
                f.send(t);
                for (int j = 0; j < 12; j++) { t.s[t.s.size() - 12 + j] = PREAMBLE[j]; }
            }
            t.finish(1.5);
            r = run(t.make(10));
            CHECK(r.done.size() == 1 && r.done[0].kind == K_CONTROL && r.done[0].frames == 30 && r.done[0].ran == 9 && r.done[0].meas.valid() && r.done[0].meas.fskErrPct < 1.0, "control channel of a repeater");
            Tx a(q);
            {
                Frame f(lich(RF_RCCH, 3, 0, false));
                uint8_t info[104] = {};
                putBits(info + 2, 6, 9);
                f.channel(C_SHORTCAC, BODY_AT, info);
                f.send(a);
                a.s.resize(a.s.size() - 48);
                a.finish(1.5);
            }
            r = run(a.make(11));
            CHECK(r.done.size() == 1 && r.done[0].kind == K_CONTROL && r.done[0].frames == 1 && !r.done[0].meas.valid(), "access to a control channel, not measured");
        }
        {
            // deviation test patterns
            Tx tx(q);
            tone(tx, 3, 3.0);
            tone(tx, 1, 3.0);
            tx.dev = 0.95; tx.carrier = 200.0; tx.clockPpm = -8.0;
            const Run r = run(tx.make(11));
            const ToneResult &h = r.tone[q][1], &l = r.tone[q][0];
            const double tol = 0.004 * TONE_HIGH_HZ[q];
            CHECK(r.done.empty() && h.valid && near(h.pos, 0.95 * TONE_HIGH_HZ[q], tol) && near(h.neg, 0.95 * TONE_HIGH_HZ[q], tol) && near(h.carrierHz, 200, 3), "high deviation pattern %.0f / %.0f Hz", h.pos, h.neg);
            CHECK(l.valid && near(l.pos, 0.95 * TONE_LOW_HZ[q], tol) && near(l.neg, 0.95 * TONE_LOW_HZ[q], tol), "low deviation pattern %.0f / %.0f Hz", l.pos, l.neg);
            CHECK(h.rateValid && near(h.ratePpm, -8.0, 0.5) && l.rateValid && near(l.ratePpm, -8.0, 1.0), "symbol rate -8 ppm: %.2f +- %.2f, %.2f +- %.2f", h.ratePpm, h.rateSdPpm, l.ratePpm, l.rateSdPpm);
            CHECK(!r.tone[1 - q][0].valid && !r.tone[1 - q][1].valid, "no pattern of the other rate");
        }
    }
    {
        // a transmission of either rate after the other
        Tx a(0), b(1);
        call(a, Call(0), 8);
        call(b, Call(1), 8);
        auto x = a.make(12);
        const auto y = b.make(13);
        x.insert(x.end(), y.begin(), y.end());
        const Run r = run(x);
        CHECK(r.done.size() == 2 && r.done[0].rate == 0 && r.done[1].rate == 1, "4800, then 9600 bit/s");
        Tx z(1);
        z.seconds = 20.0; z.snrDb = 0.0;
        CHECK(run(z.make(14)).done.empty(), "nothing found in noise");
    }
    printf("%d failures\n", fails);
    return fails ? 1 : 0;
}
