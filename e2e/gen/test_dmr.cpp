// Unit test of the DMR receiver (dmr_phy.h, dmr_rx.h, dmr_link.h, dmr_rf.h; ETSI TS 102
// 361-1 V2.7.1, TS 102 361-2 V2.5.1): block codes against the tables of the standard
// (idle message of annex D.2 with its coded matrix, generator matrices), then synthetic
// 4FSK signals at 144 kS/s: base station with a call in one slot and idle in the other,
// mobile station in time slots with ramps, encrypted call, late entry, control block,
// test tone, deviation / carrier / clock / frequency course / ramps set to known values.
//   test_dmr            the checks
//   test_dmr rec <file>   checks with a recording as cf32, 144 kS/s
//   test_dmr bs|ms <file> writes a repeater or a radio as cf32, 144 kS/s (program tests)
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "dmr_link.h"

using namespace dmr;
static int fails = 0;
#define CHECK(c, ...) do { if (c) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } else { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static bool near(double a, double b, double t) { return std::fabs(a - b) <= t; }

using cf = std::complex<float>;
// ---- transmitter: symbols on a grid of 30 samples, RRC (alpha 0.2), FM, power ramps ----
struct Tx {
    static constexpr int SPS = 30, SPAN = 40;
    double unit = 648.0;             // Hz per symbol unit
    double carrier = 0.0;
    double posScale = 1.0;           // deviation to the positive side (asymmetric modulator)
    double rampMs = 1.0;             // raised cosine, outside the 27.5 ms
    double clockPpm = 0.0;
    double courseHz = 0.0;           // frequency drift over the burst: +-courseHz linear
    double droopDb = 0.0;            // power at the end of the burst against its start
    bool notch = false;              // power dip inside the ramp
    struct B { double at; std::vector<int> s; bool burst; };   // at: symbol 0 in symbols
    std::vector<B> list;
    void burst(double at, const uint8_t* bits, int nBits = BURST_BITS, bool b = true) {
        B x; x.at = at; x.burst = b; x.s.resize(nBits / 2);
        bitsToSymbols(bits, nBits / 2, x.s.data());
        list.push_back(x);
    }
    std::vector<cf> make(double seconds, double snrDb, unsigned seed, double amp = 0.1) const {
        const int64_t n = (int64_t)(seconds * 144000.0);
        std::vector<float> f(n, 0.0f), e(n, 0.0f);
        const double T = SPS * (1.0 - clockPpm * 1e-6);
        // ideal RRC, normalised to 1 at 0 Hz: samples of the pulse
        auto pulse = [](double t) {
            const double a = 0.2;
            if (std::fabs(t) < 1e-9) { return 1.0 - a + 4.0 * a / M_PI; }
            if (std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9) { return a / std::sqrt(2.0) * ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) + (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a))); }
            return (std::sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * std::cos(M_PI * t * (1.0 + a))) / (M_PI * t * (1.0 - 16.0 * a * a * t * t));
        };
        // table of the pulse, 1/20 sample
        const int Q = 20, H = SPAN / 2 * SPS;
        std::vector<float> tab((size_t)(2 * H * Q + 1));
        for (size_t i = 0; i < tab.size(); i++) { tab[i] = (float)pulse((double)((int64_t)i - H * Q) / (Q * SPS)); }
        for (const B& b : list) {
            for (size_t q = 0; q < b.s.size(); q++) {
                const double c = (b.at + (double)q) * T;
                for (int64_t m = (int64_t)std::ceil(c - H); m <= (int64_t)std::floor(c + H); m++) {
                    if (m < 0 || m >= n) { continue; }
                    f[m] += (float)(b.s[q] * unit) * tab[(size_t)std::llround((m - c + H) * Q)];
                }
            }
            const double on = (b.at - 0.5) * T, off = (b.at + (double)b.s.size() - 0.5) * T, r = b.burst ? rampMs * 144.0 : 0.0;
            for (int64_t m = (int64_t)(on - r); m <= (int64_t)(off + r); m++) {
                if (m < 0 || m >= n) { continue; }
                double g = 1.0;
                if (m < on) { g = 0.5 + 0.5 * std::cos(M_PI * (on - m) / r); if (notch && on - m > 0.6 * r && on - m < 0.75 * r) { g *= 0.3; } }
                else if (m > off) { g = 0.5 + 0.5 * std::cos(M_PI * (m - off) / r); }
                else { g = std::pow(10.0, -droopDb * (m - on) / (off - on) / 20.0); }
                e[m] = (std::max)(e[m], (float)g);
                if (b.burst && m >= on && m <= off) { f[m] += (float)(courseHz * (2.0 * (m - on) / (off - on) - 1.0)); }
            }
        }
        std::mt19937 rng(seed);
        // snrDb: carrier to noise in 12.5 kHz
        std::normal_distribution<float> nd(0.0f, (float)(amp * std::sqrt(0.5 * std::pow(10.0, -snrDb / 10.0) * 144.0 / 12.5)));
        std::vector<cf> x(n);
        double ph = 0.0;
        for (int64_t i = 0; i < n; i++) {
            double v = f[i];
            if (v > 0.0) { v *= posScale; }
            ph += 2.0 * M_PI * (v + carrier) / 144000.0;
            x[i] = cf((float)(amp * e[i] * std::cos(ph)) + nd(rng), (float)(amp * e[i] * std::sin(ph)) + nd(rng));
        }
        return x;
    }
};

// ---- contents ----
static std::mt19937 rnd(7);
static void randomBits(uint8_t* b, int n) { for (int i = 0; i < n; i++) { b[i] = rnd() & 1; } }
static Lc voiceLc(int flco, uint32_t src, uint32_t dst, int opt = 0) {
    Lc l;
    l.o[0] = (uint8_t)flco; l.o[2] = (uint8_t)opt;
    for (int i = 0; i < 3; i++) { l.o[3 + i] = (uint8_t)(dst >> (16 - 8 * i)); l.o[6 + i] = (uint8_t)(src >> (16 - 8 * i)); }
    return l;
}
static void lcBurst(const Lc& l, bool term, int cc, uint64_t sync, uint8_t* bits) {
    uint8_t info[96], tx[196];
    fullLcBits(l, term ? MASK_TLC : MASK_VLC, info);
    bptcEncode(info, tx);
    dataBurst(tx, cc, term ? DT_TLC : DT_VLC, sync, bits);
}
static void csbkBurst(int op, uint32_t dst, uint32_t src, int cc, uint64_t sync, uint8_t* bits) {
    uint8_t info[96] = {}, tx[196];
    info[0] = 1;
    putBits(info + 2, 6, (uint32_t)op);
    putBits(info + 32, 24, dst);
    putBits(info + 56, 24, src);
    putBits(info + 80, 16, (uint32_t)(crcCcitt(info, 80) ^ MASK_CSBK));
    bptcEncode(info, tx);
    dataBurst(tx, cc, DT_CSBK, sync, bits);
}
// voice superframe burst i (0..5) with the embedded link control
// speech frames: random bits, or a silent frame of the vocoder without bit errors
static bool silentVoice = false;
static void voiceB(int i, const Lc& l, int cc, uint64_t sync, uint8_t* bits) {
    uint8_t v[216], lb[72], e[128], nul[32] = {};
    randomBits(v, 216);
    if (silentVoice) {
        static const uint8_t f[9] = { 0xB9, 0xE8, 0x81, 0x52, 0x61, 0x73, 0x00, 0x2A, 0x6B };
        for (int k = 0; k < 216; k++) { v[k] = f[k / 8 % 9] >> (7 - k % 8) & 1; }
    }
    if (i == 0) { voiceBurst(v, sync, bits); return; }
    l.toBits(lb);
    embLcEncode(lb, e);
    static const int lcss[6] = { 0, 1, 3, 3, 2, 0 };
    voiceBurstEmb(v, cc, 0, lcss[i], i < 5 ? e + 32 * (i - 1) : nul, bits);
}
static void aliasLcs(const char* t, std::vector<Lc>& out) {   // 7 bit characters
    const int len = (int)strlen(t);
    uint8_t b[28 * 8] = {};
    putBits(b, 2, 0); putBits(b + 2, 5, (uint32_t)len);
    for (int i = 0; i < len; i++) { putBits(b + 7 + 7 * i, 7, (uint32_t)t[i]); }
    for (int k = 0; k * 56 < 7 + 7 * len; k++) {
        Lc l; l.o[0] = (uint8_t)(4 + k);
        for (int i = 0; i < 7; i++) { l.o[2 + i] = (uint8_t)takeBits(b + 56 * k + 8 * i, 8); }
        out.push_back(l);
    }
}
// call of a mobile station: header, superframes, terminator; every second slot
static double msCall(Tx& tx, double at, const Lc& l, int frames, int cc, int src, bool header = true, bool term = true, const std::vector<Lc>* emb = nullptr) {
    uint8_t b[264];
    if (header) { lcBurst(l, false, cc, SYNC_DATA[src], b); tx.burst(at, b); at += 288; }
    for (int f = 0; f < frames; f++) {
        const Lc& le = emb && f % 2 ? (*emb)[(size_t)(f / 2) % emb->size()] : l;
        for (int i = 0; i < 6; i++) { voiceB(i, le, cc, SYNC_VOICE[src], b); tx.burst(at, b); at += 288; }
    }
    if (term) { lcBurst(l, true, cc, SYNC_DATA[src], b); tx.burst(at, b); at += 288; }
    return at;
}
static void idleBurst(int cc, uint8_t* b) {
    uint8_t info[96], t[196];
    std::mt19937 r(5);
    for (auto& v : info) { v = r() & 1; }
    bptcEncode(info, t);
    dataBurst(t, cc, DT_IDLE, SYNC_DATA[SRC_BS], b);
}
// base station, continuous: CACH + burst in every slot; the call in slot 2, slot 1 idle
static void bsStream(Tx& tx, double at, int slots, const Lc& l, int callFrom, int frames, int cc, const std::vector<Lc>* emb = nullptr) {
    for (int s = 0; s < slots; s++) {
        uint8_t b[24 + 264];
        randomBits(b, 24);
        const int tc = s & 1;
        const uint32_t w = HAM7.encode((uint32_t)(0 << 3 | tc << 2 | 0));
        for (int i = 0; i < 7; i++) { b[TACT_POS[i]] = w >> (6 - i) & 1; }
        const int k = s / 2 - callFrom;
        if (tc == 0 || k < 0 || k > frames * 6 + 1) { idleBurst(cc, b + 24); }
        else if (k == 0) { lcBurst(l, false, cc, SYNC_DATA[SRC_BS], b + 24); }
        else if (k == frames * 6 + 1) { lcBurst(l, true, cc, SYNC_DATA[SRC_BS], b + 24); }
        else {
            const int f = (k - 1) / 6;
            voiceB((k - 1) % 6, emb && f % 2 ? (*emb)[(size_t)(f / 2) % emb->size()] : l, cc, SYNC_VOICE[SRC_BS], b + 24);
        }
        tx.burst(at + 144.0 * s, b, 288, false);
    }
}

struct Run {
    std::vector<Transmission> done;
    int played = 0, muted = 0;
    ToneResult tone;
    TxMeas m;
    std::vector<uint8_t> lastVoice;
};
static Run run(const std::vector<cf>& x) {
    Run r;
    auto link = std::make_unique<Link>();
    link->setEvents([&](const Transmission& t, int kind) { if (kind == Link::EV_END) { r.done.push_back(t); } });
    link->setVoice([&](const Transmission&, const uint8_t* b, bool play) { (play ? r.played : r.muted)++; r.lastVoice.assign(b, b + 216); return -1; });
    link->setTone([&](const ToneResult& t) { r.tone = t; });
    for (size_t i = 0; i < x.size(); i += 2880) { link->process(&x[i], (int)(std::min)((size_t)2880, x.size() - i)); }
    r.m = link->measured();
    link->reset();
    return r;
}
static void show(const Run& r) {
    for (const auto& t : r.done) {
        printf("  tx src %d slot %d kind %d cc %d %u>%u enc %d alias '%s' bursts %d lost %d ber %.4f end %d dev %.1f f %.1f\n", t.src, t.slot, t.kind, t.cc, t.lc.src(), t.lc.dst(), t.encrypted, t.alias.c_str(), t.bursts, t.lost, t.ber(), t.endReason, t.devHz(), t.freqHz());
    }
    const auto& m = r.m.meas;
    const auto& b = r.m.rf;
    printf("  meas n %d dev %.1f/%.1f carrier %.1f fsk %.2f%% rate %.2f+-%.2f ppm | filt pass %.2f stop %.1f noise %.1f\n", m.nFrames, m.devOuter, m.devInner, m.carrierHz, m.fskErrPct, m.ratePpm, m.rateSdPpm, m.filt.passDevDb, m.filt.stopDb, m.filt.noiseDb);
    printf("  rf acp %.1f %.1f %.1f %.1f floor %.1f trans on %.1f off %.1f mod %.1f | pwr in %.2f..%.2f ramp %.2f out %.1f floor %.1f | tp %.3f td %.3f mono %d%d f %.0f/%.0f v%d | course %.1f at %.1f (%d)\n",
           b.rf.acpDbc[0], b.rf.acpDbc[1], b.rf.acpDbc[2], b.rf.acpDbc[3], b.rf.floorDbc[1], b.rf.onDbc[0], b.rf.offDbc[0], b.rf.modPeakDbc, b.inMin, b.inMax, b.rampMax, b.outMax, b.floorDb,
           b.rampMs[0], b.rampMs[1], b.monotonic[0], b.monotonic[1], b.rampFreqHz[0], b.rampFreqHz[1], b.rampFreqValid, b.courseMax, b.courseAtMs, b.courseValid);
}

static void coding() {
    // idle message of annex D.2: its coded matrix, figure D.1
    static const char* mat[13] = { "000111111110100", "100000111101101", "111110001011101", "110011001000101", "000100101000111", "111011010001101", "111100111110010",
                                   "001101100011101", "010100100010101", "010011100100011", "101100111101100", "001000010000100", "010010101110110" };
    uint8_t info[96], tx[196], back[96];
    int k = 0;
    for (int r = 0; r < 9; r++) { for (int c = 0; c < 11; c++) { if (r || c > 2) { info[k++] = mat[r][c] - '0'; } } }
    bptcEncode(info, tx);
    int bad = 0;
    for (int r = 0; r < 13; r++) { for (int c = 0; c < 15; c++) { bad += tx[((1 + 15 * r + c) * 181) % 196] != mat[r][c] - '0'; } }
    CHECK(bad == 0, "BPTC(196,96): idle message coded as figure D.1 (%d differences)", bad);
    int wrong = 0;
    for (int i = 0; i < 300; i++) {
        uint8_t e[196];
        memcpy(e, tx, 196);
        for (int j = 0; j < 3; j++) { e[1 + rnd() % 195] ^= 1; }
        int n = 0;
        const bool ok = bptcDecode(e, back, n);
        if (!ok || memcmp(back, info, 96)) { wrong++; }
    }
    CHECK(wrong <= 9, "BPTC(196,96): 3 errors corrected (%d of 300 not)", wrong);
    static const uint8_t g[9][3] = { { 0x1C, 0xBC, 0xFD }, { 0x89, 0x31, 0x08 }, { 0xAD, 0x41, 0x36 }, { 0x7D, 0x71, 0x16 }, { 0xF3, 0xA6, 0x3A }, { 0x08, 0x83, 0x7B }, { 0x3F, 0x6F, 0x02 }, { 0x6C, 0x0D, 0xA7 }, { 0x0E, 0x38, 0x40 } };
    bool ok = true;
    for (int i = 0; i < 9; i++) { uint8_t d[9] = {}; d[i] = 1; ok = ok && rs129(d) == ((uint32_t)g[i][0] << 16 | g[i][1] << 8 | g[i][2]); }
    CHECK(ok, "RS(12,9): generator matrix table B.18");
    auto dmin = [](auto code, int K) { int m = 99; for (uint32_t i = 1; i < (1u << K); i++) { m = (std::min)(m, code.popcount(code.encode(i))); } return m; };
    CHECK(dmin(GOLAY20, 8) == 8 && dmin(QR16, 7) == 6 && dmin(HAM13, 9) == 3 && dmin(HAM15, 11) == 3 && dmin(HAM16, 11) == 4 && dmin(HAM7, 4) == 3,
          "minimum distances: Golay 8, QR 6, Hamming 3 3 4 3");
    Lc l = voiceLc(0, 2621234, 26299, 0x40);
    uint8_t lb[72], e[128], lr[72];
    l.toBits(lb);
    embLcEncode(lb, e);
    int rowErr = 0;
    for (int c = 0; c < 16; c++) { int p = 0; for (int r = 0; r < 8; r++) { p ^= e[8 * c + r]; } rowErr += p; }
    int n = 0;
    for (int i = 40; i < 44; i++) { e[i] ^= 1; }   // 4 bits in a row
    ok = embLcDecode(e, lr, n) && memcmp(lb, lr, 72) == 0;
    CHECK(rowErr == 0 && ok && n == 4, "embedded link control: column parity, burst of 4 errors corrected (%d)", n);
    for (int s = 0; s < 4; s++) { int a[24], b[24], d = 0; syncSymbols(SYNC_VOICE[s], a); syncSymbols(SYNC_DATA[s], b); for (int i = 0; i < 24; i++) { d += a[i] + b[i] != 0 || std::abs(a[i]) != 3; } if (d) { ok = false; } }
    CHECK(ok, "SYNC: data is the symbolwise inverse of voice, outer symbols only");
    std::vector<Lc> al;
    aliasLcs("TEST Alias 12345", al);
    Alias a;
    for (const Lc& x : al) { a.add(x); }
    CHECK(a.text() == "TEST Alias 12345", "talker alias, 7 bit: '%s'", a.text().c_str());
}

int main(int argc, char** argv) {
    std::vector<Lc> al;
    aliasLcs("TEST A1BC", al);
    if (argc > 2) {
        if (!strcmp(argv[1], "rec")) {
            // recordings/dmr_sample.wav (from SDR++Brown) as cf32: speech in time slot 1 of
            // the TDMA direct mode; 16 kS/s, too narrow for the burst mask and the
            // adjacent channel
            std::vector<cf> x(1 << 21);
            FILE* f = fopen(argv[2], "rb");
            if (!f) { return 1; }
            x.resize(fread(x.data(), sizeof(cf), x.size(), f) + 72000);
            fclose(f);
            std::mt19937 g(1);
            std::normal_distribution<float> n(0.0f, 1e-4f);
            for (cf& v : x) { v += cf(n(g), n(g)); }
            const Run r = run(x);
            show(r);
            CHECK(r.done.size() == 1 && r.done[0].src == SRC_DM1 && r.done[0].slot == 1 && r.done[0].cc == 1, "recording: one transmission, direct mode slot 1, colour code 1");
            if (r.done.size() == 1) {
                const Transmission& t = r.done[0];
                CHECK(t.kind == K_VOICE && t.lcValid && t.lc.dst() == 0xFFFFFF && !t.encrypted && t.voiceBursts >= 78 && r.played >= 70, "recording: clear speech to all, %d bursts", t.voiceBursts);
                CHECK(t.bitErrors == 0 && t.bitsTotal > 1500, "recording: %ld errors in %ld bits", (long)t.bitErrors, (long)t.bitsTotal);
            }
            CHECK(near(r.m.meas.devOuter, 1890.0, 10.0) && near(r.m.meas.devInner, 631.0, 6.0) && r.m.meas.fskErrPct < 1.5, "recording: deviation %.0f / %.0f Hz, FSK error %.2f %%", r.m.meas.devOuter, r.m.meas.devInner, r.m.meas.fskErrPct);
            return fails ? 1 : 0;
        }
        // program tests: 1 s noise, base station 6 s with a call in slot 2
        Tx tx;
        tx.carrier = 120.0;
        silentVoice = true;
        if (!strcmp(argv[1], "bs")) { bsStream(tx, 4800, 200, voiceLc(0, 1234567, 91), 10, 14, 3, &al); }
        else { msCall(tx, 4800, voiceLc(0, 1234567, 9), 14, 1, SRC_MS, true, true, &al); }
        auto x = tx.make(8.0, 45.0, 3);
        FILE* f = fopen(argv[2], "wb");
        fwrite(x.data(), sizeof(cf), x.size(), f);
        fclose(f);
        return 0;
    }
    coding();
    {
        Tx tx;
        tx.carrier = 300.0; tx.unit = 648.0 * 1.03; tx.clockPpm = 5.0;
        bsStream(tx, 4800, 260, voiceLc(0, 2621234, 26299), 12, 12, 7, &al);
        const Run r = run(tx.make(9.2, 45.0, 1));
        show(r);
        CHECK(r.done.size() == 1, "base station: one call (%d)", (int)r.done.size());
        if (!r.done.empty()) {
            const auto& t = r.done[0];
            CHECK(t.src == SRC_BS && t.slot == 2 && t.cc == 7 && t.kind == K_VOICE && t.lc.src() == 2621234 && t.lc.dst() == 26299 && t.lc.group(), "slot 2, colour code 7, ID, talk group");
            CHECK(t.alias == "TEST A1BC" && t.endReason == 1 && t.voiceBursts == 72 && t.bitErrors == 0, "alias, terminator, 72 voice bursts, no bit errors");
        }
        CHECK(r.played == 72 && r.muted == 0, "speech of all bursts (%d)", r.played);
        const auto& m = r.m.meas;
        CHECK(near(m.devOuter, 1944 * 1.03, 4) && near(m.devInner, 648 * 1.03, 3), "deviation +3 %%: %.1f / %.1f Hz", m.devOuter, m.devInner);
        CHECK(near(m.carrierHz, 300, 3), "carrier +300 Hz: %.1f", m.carrierHz);
        CHECK(m.rateValid && near(m.ratePpm, 5.0, 1.0), "clock +5 ppm: %.2f", m.ratePpm);
        CHECK(!r.m.rf.powerValid, "no burst mask for the continuous base station");
    }
    {
        Tx tx;
        tx.carrier = -400.0; tx.clockPpm = -3.0;
        msCall(tx, 4800, voiceLc(3, 1234567, 7654321), 12, 1, SRC_MS);
        const Run r = run(tx.make(7.0, 62.0, 2));
        show(r);
        CHECK(r.done.size() == 1 && r.done[0].src == SRC_MS && r.done[0].slot == 0 && !r.done[0].lc.group() && r.done[0].lc.src() == 1234567 && r.done[0].endReason == 1 && r.done[0].bitErrors == 0, "mobile station: private call");
        const auto& m = r.m.meas;
        const auto& b = r.m.rf;
        CHECK(near(m.devOuter, 1944, 3) && near(m.devInner, 648, 2) && near(m.carrierHz, -400, 3) && near(m.ratePpm, -3, 1.0) && m.fskErrPct < 0.7, "mobile station: %.1f / %.1f Hz, %.1f Hz, %.2f ppm, FSK error %.2f %%", m.devOuter, m.devInner, m.carrierHz, m.ratePpm, m.fskErrPct);
        CHECK(b.powerValid && near(b.inMin, 0, 0.15) && near(b.inMax, 0, 0.15) && b.rampMax < 0.1 && b.sides[0] > 60 && b.sides[1] > 60, "power in the slot flat: %.2f .. %.2f dB", b.inMin, b.inMax);
        CHECK(near(b.outMax, b.floorDb, 1.5), "outside only noise: %.1f dB, noise %.1f dB", b.outMax, b.floorDb);
        // raised cosine 1.0 ms in amplitude: from -30 dB to -6 dB 0.385 ms
        CHECK(b.rampValid[0] && near(b.rampMs[0], 0.386, 0.03) && near(b.rampMs[1], 0.386, 0.03) && b.monotonic[0] && b.monotonic[1], "ramps %.3f / %.3f ms, monotonic", b.rampMs[0], b.rampMs[1]);
        CHECK(near(b.rf.acpAdj(), -57.0, 1.5) && b.rf.acpAlt() < -58.0, "adjacent channel %.1f dBc", b.rf.acpAdj());
        CHECK(b.courseValid && std::fabs(b.courseMax) < 8.0, "frequency course flat: %.1f Hz", b.courseMax);
    }
    {
        // faults: droop, asymmetric deviation, frequency drift, hard switching, dip in the ramp
        Tx tx;
        tx.droopDb = 5.0; tx.courseHz = 150.0; tx.rampMs = 0.08;
        msCall(tx, 4800, voiceLc(0, 1, 2, 0x40), 6, 1, SRC_DM2);
        const Run r = run(tx.make(4.0, 60.0, 4));
        show(r);
        const auto& b = r.m.rf;
        CHECK(r.done.size() == 1 && r.done[0].slot == 2 && r.done[0].encrypted && r.played == 0 && r.muted == 36, "direct mode slot 2, encrypted: not played");
        CHECK(b.inMax > 1.8 && b.inMin < -2.2, "power droop 5 dB: %.2f .. %.2f dB", b.inMin, b.inMax);
        CHECK(near(std::fabs(b.courseMax), 145, 12), "frequency drift +-150 Hz: %.1f", b.courseMax);
        CHECK(b.rampMs[0] < 0.10 && b.rampMs[1] < 0.10, "hard switching: %.3f / %.3f ms", b.rampMs[0], b.rampMs[1]);
        CHECK(b.rf.trans() > -45.0, "transients of the hard switching %.1f dBc", b.rf.trans());
        tx.list.clear(); tx.rampMs = 1.4; tx.notch = true; tx.droopDb = 0.0; tx.courseHz = 0.0;
        msCall(tx, 4800, voiceLc(0, 1, 2), 3, 1, SRC_DM1);
        const Run q = run(tx.make(2.5, 60.0, 5));
        CHECK(q.done.size() == 1 && q.done[0].slot == 1 && !q.m.rf.monotonic[0] && q.m.rf.monotonic[1], "dip in the ramp found (on %d, off %d)", !q.m.rf.monotonic[0], !q.m.rf.monotonic[1]);
    }
    {
        // two mobile stations in both slots, 12 dB apart; late entry without header; weak signal
        Tx a, b;
        a.carrier = 200.0; b.carrier = -300.0; b.clockPpm = 2.0;
        msCall(a, 4800, voiceLc(0, 111, 9), 8, 1, SRC_MS);
        msCall(b, 4800 + 144, voiceLc(0, 222, 8), 8, 1, SRC_MS, false, false);
        auto x = a.make(4.5, 40.0, 6), y = b.make(4.5, 300.0, 7, 0.025);
        for (size_t i = 0; i < x.size(); i++) { x[i] += y[i]; }
        const Run r = run(x);
        show(r);
        bool f1 = false, f2 = false;
        for (const auto& t : r.done) {
            if (t.lc.src() == 111) { f1 = t.voiceBursts == 48 && near(t.meas.carrierHz, 200, 4) && t.rf.sides[1] <= 3; }
            if (t.lc.src() == 222) { f2 = t.voiceBursts == 48 && near(t.meas.carrierHz, -300, 6) && t.endReason == 2; }
        }
        printf("  f1 %d f2 %d\n", f1, f2);
        CHECK(r.done.size() == 2 && f1 && f2, "two mobile stations in both slots, 12 dB apart, one without header");
        CHECK(r.played == 48 + 48 - 4, "late entry: speech from the 5th burst on (%d)", r.played);
        Tx w;
        msCall(w, 4800, voiceLc(0, 333, 9), 10, 1, SRC_MS);
        const Run q = run(w.make(5.0, 9.0, 8));
        show(q);
        CHECK(q.done.size() == 1 && q.done[0].lc.src() == 333 && q.done[0].bitErrors > 0, "9 dB C/N: call received, bit error rate %.2f %%", q.done.empty() ? 0.0 : 100.0 * q.done[0].ber());
    }
    {
        Tx tx;
        uint8_t b[264];
        for (int i = 0; i < 4; i++) { csbkBurst(0x3D, 77, 88, 2, SYNC_DATA[SRC_MS], b); tx.burst(4800 + 288 * i, b); }
        const Run r = run(tx.make(2.0, 40.0, 9));
        uint32_t s = 0, d = 0; bool g = true;
        CHECK(r.done.size() == 1 && r.done[0].kind == K_CONTROL && r.done[0].csbko == 0x3D && r.done[0].addresses(s, d, g) && s == 88 && d == 77 && r.done[0].bursts == 4, "control blocks of a mobile station");
        const Run z = run(Tx().make(6.0, 0.0, 10));
        CHECK(z.done.empty() && !z.m.valid && !z.tone.valid, "nothing found in noise");
    }
    {
        // test signal +3 +3 -3 -3, positive side 5 % larger
        Tx tx;
        tx.carrier = 500.0; tx.posScale = 1.05;
        std::vector<uint8_t> bits;
        for (int i = 0; i < 9600; i++) { bits.push_back((i & 3) > 1); bits.push_back(1); }
        tx.burst(2400, bits.data(), (int)bits.size(), false);
        Run r = run(tx.make(3.0, 40.0, 11));
        // the mean moves with the asymmetry: (1.05 - 1) * 2749 / pi = 43.8 Hz
        printf("  tone +%.1f -%.1f carrier %.1f h2 %.2f blocks %d %.2f s\n", r.tone.pos, r.tone.neg, r.tone.carrierHz, r.tone.h2Pct, r.tone.blocks, r.tone.seconds);
        CHECK(r.tone.valid && near(r.tone.pos, 2749.3 * 1.05 - 43.8, 8) && near(r.tone.neg, 2749.3 + 43.8, 8) && near(r.tone.carrierHz, 543.8, 3), "test tone continuous");
        Tx t2;
        t2.unit = 648.0 * 0.88;
        for (int i = 0; i < 40; i++) { t2.burst(2400 + 288 * i, bits.data(), 264); }
        r = run(t2.make(3.0, 40.0, 12));
        printf("  tone +%.1f -%.1f carrier %.1f blocks %d %.2f s\n", r.tone.pos, r.tone.neg, r.tone.carrierHz, r.tone.blocks, r.tone.seconds);
        CHECK(r.tone.valid && near(r.tone.pos, 2749.3 * 0.88, 8) && near(r.tone.neg, 2749.3 * 0.88, 8), "test tone in time slots, -12 %%");
    }
    printf("%d failures\n", fails);
    return fails ? 1 : 0;
}
