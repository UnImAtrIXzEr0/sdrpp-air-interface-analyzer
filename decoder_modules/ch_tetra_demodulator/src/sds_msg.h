#pragma once
// SDS messages for the messenger (TETRA radio on the PEI): protocol identifiers,
// text coding schemes and the PDUs, after ETSI TS 100 392-2 V3.10.1 clause 29.
//
//   PID (table 29.21)  2 simple text, 9 simple immediate text (29.5.2, no SDS-TL),
//                      130 text, 137 immediate text (29.5.3, SDS-TL),
//                      138 message with user data header (29.5.9, used for long texts),
//                      12 / 140 concatenated SDS without / with SDS-TL (29.5.14),
//                      220 home mode display (Motorola, PID set in the codeplug), same layout as 130.
//   SDS-TL PDUs (29.4.2): SDS-TRANSFER (table 29.14), SDS-REPORT, SDS-ACK,
//                      SDS-SHORT REPORT (a status 0x7C00..0x7FFF).
//   Text coding (table 29.29): 0 7-bit (GSM alphabet, packed after 29.5.4.2),
//                      1..25 8-bit alphabets (sds_codepages.h), 26 UCS-2 / UTF-16BE.
// Pure functions without I/O, used by pei.h and the tests.

#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "sds_codepages.h"

namespace sds {
    // ---------------- protocol identifiers ----------------
    struct PidName { int pid; const char* name; };
    inline const std::vector<PidName>& pidNames() {
        static const std::vector<PidName> v = {
            { 1, "OTAK (air interface re-keying)" }, { 2, "Simple text" }, { 3, "Simple location" },
            { 4, "WAP datagram (WDP)" }, { 5, "WAP control (WCMP)" }, { 6, "Managed DMO" }, { 7, "PIN authentication" },
            { 8, "End-to-end encrypted" }, { 9, "Simple immediate text" }, { 10, "Location information (LIP)" },
            { 11, "Net assist (NAP2)" }, { 12, "Concatenated SDS without SDS-TL" }, { 13, "DOTAM" }, { 14, "Simple AGNSS" },
            { 130, "Text message" }, { 131, "Location system" }, { 132, "WAP datagram (WDP)" }, { 133, "WAP control (WCMP)" },
            { 134, "Managed DMO" }, { 136, "End-to-end encrypted" }, { 137, "Immediate text (flash)" },
            { 138, "Message with user data header (long text)" }, { 140, "Concatenated SDS" }, { 141, "AGNSS" },
            { 195, "Call-out / alerting (Motorola)" }, { 220, "Home mode display (Motorola)" },
        };
        return v;
    }
    // name of a PID; the user ranges 64..126 and 192..254 (table 29.21) as "User application"
    inline std::string pidName(int pid) {
        for (const PidName& p : pidNames()) { if (p.pid == pid) { return p.name; } }
        if ((pid >= 64 && pid <= 126) || (pid >= 192 && pid <= 254)) { return "User application"; }
        return "Reserved";
    }
    // PIDs of 128 and above use the SDS-TL data transfer service (table 29.21 note 5)
    inline bool usesTl(int pid) { return pid >= 128; }

    // ---------------- UTF-8 ----------------
    inline std::u32string fromUtf8(const std::string& s) {
        std::u32string o;
        for (size_t i = 0; i < s.size();) {
            unsigned char c = (unsigned char)s[i];
            char32_t cp; int n;
            if (c < 0x80) { cp = c; n = 1; }
            else if ((c >> 5) == 6) { cp = c & 0x1f; n = 2; }
            else if ((c >> 4) == 14) { cp = c & 0x0f; n = 3; }
            else if ((c >> 3) == 30) { cp = c & 0x07; n = 4; }
            else { i++; continue; }
            if (i + n > s.size()) { break; }
            for (int k = 1; k < n; k++) { cp = (cp << 6) | ((unsigned char)s[i + k] & 0x3f); }
            o += cp;
            i += n;
        }
        return o;
    }
    inline std::string toUtf8(const std::u32string& u) {
        std::string o;
        for (char32_t c : u) {
            if (c < 0x80) { o += (char)c; }
            else if (c < 0x800) { o += (char)(0xC0 | (c >> 6)); o += (char)(0x80 | (c & 0x3f)); }
            else if (c < 0x10000) { o += (char)(0xE0 | (c >> 12)); o += (char)(0x80 | ((c >> 6) & 0x3f)); o += (char)(0x80 | (c & 0x3f)); }
            else { o += (char)(0xF0 | (c >> 18)); o += (char)(0x80 | ((c >> 12) & 0x3f)); o += (char)(0x80 | ((c >> 6) & 0x3f)); o += (char)(0x80 | (c & 0x3f)); }
        }
        return o;
    }

    // ---------------- 7-bit alphabet (GSM default alphabet, TS 100 900) ----------------
    inline const char32_t* gsmBasic() {
        static const char32_t t[128] = {
            U'@', (char32_t)0x00A3, U'$', (char32_t)0x00A5, (char32_t)0x00E8, (char32_t)0x00E9, (char32_t)0x00F9, (char32_t)0x00EC, (char32_t)0x00F2, (char32_t)0x00C7, U'\n', (char32_t)0x00D8, (char32_t)0x00F8, U'\r', (char32_t)0x00C5, (char32_t)0x00E5,
            (char32_t)0x0394, U'_', (char32_t)0x03A6, (char32_t)0x0393, (char32_t)0x039B, (char32_t)0x03A9, (char32_t)0x03A0, (char32_t)0x03A8, (char32_t)0x03A3, (char32_t)0x0398, (char32_t)0x039E, 0x1B, (char32_t)0x00C6, (char32_t)0x00E6, (char32_t)0x00DF, (char32_t)0x00C9,
            U' ', U'!', U'"', U'#', (char32_t)0x00A4, U'%', U'&', U'\'', U'(', U')', U'*', U'+', U',', U'-', U'.', U'/',
            U'0', U'1', U'2', U'3', U'4', U'5', U'6', U'7', U'8', U'9', U':', U';', U'<', U'=', U'>', U'?',
            (char32_t)0x00A1, U'A', U'B', U'C', U'D', U'E', U'F', U'G', U'H', U'I', U'J', U'K', U'L', U'M', U'N', U'O',
            U'P', U'Q', U'R', U'S', U'T', U'U', U'V', U'W', U'X', U'Y', U'Z', (char32_t)0x00C4, (char32_t)0x00D6, (char32_t)0x00D1, (char32_t)0x00DC, (char32_t)0x00A7,
            (char32_t)0x00BF, U'a', U'b', U'c', U'd', U'e', U'f', U'g', U'h', U'i', U'j', U'k', U'l', U'm', U'n', U'o',
            U'p', U'q', U'r', U's', U't', U'u', U'v', U'w', U'x', U'y', U'z', (char32_t)0x00E4, (char32_t)0x00F6, (char32_t)0x00F1, (char32_t)0x00FC, (char32_t)0x00E0,
        };
        return t;
    }
    // extension table (after the escape 0x1B)
    inline const std::map<int, char32_t>& gsmExt() {
        static const std::map<int, char32_t> m = {
            { 0x0A, U'\f' }, { 0x14, U'^' }, { 0x28, U'{' }, { 0x29, U'}' }, { 0x2F, U'\\' },
            { 0x3C, U'[' }, { 0x3D, U'~' }, { 0x3E, U']' }, { 0x40, U'|' }, { 0x65, (char32_t)0x20AC },
        };
        return m;
    }
    // characters -> septets (escape for the extension table); false if a character is not in the alphabet
    inline bool gsmSeptets(const std::u32string& u, std::vector<uint8_t>& out) {
        out.clear();
        const char32_t* b = gsmBasic();
        for (char32_t c : u) {
            int f = -1;
            for (int i = 0; i < 128; i++) { if (i != 0x1B && b[i] == c) { f = i; break; } }
            if (f >= 0) { out.push_back((uint8_t)f); continue; }
            bool ok = false;
            for (auto& e : gsmExt()) { if (e.second == c) { out.push_back(0x1B); out.push_back((uint8_t)e.first); ok = true; break; } }
            if (!ok) { return false; }
        }
        return true;
    }
    inline std::u32string gsmDecode(const std::vector<uint8_t>& sept) {
        std::u32string o;
        const char32_t* b = gsmBasic();
        for (size_t i = 0; i < sept.size(); i++) {
            uint8_t s = sept[i] & 0x7f;
            if (s == 0x1B && i + 1 < sept.size()) {
                auto it = gsmExt().find(sept[++i] & 0x7f);
                o += it != gsmExt().end() ? it->second : U' ';
            }
            else if (s != 0x1B) { o += b[s]; }
        }
        return o;
    }
    // packing after TS 100 900 (least significant bits first): septet k starts at bit 7*k + fillBits
    inline std::vector<uint8_t> pack7(const std::vector<uint8_t>& sept, int fillBits = 0) {
        size_t bits = (size_t)fillBits + sept.size() * 7;
        std::vector<uint8_t> o((bits + 7) / 8, 0);
        for (size_t k = 0; k < sept.size(); k++) {
            for (int j = 0; j < 7; j++) {
                if (sept[k] & (1 << j)) { size_t p = (size_t)fillBits + k * 7 + j; o[p / 8] |= (uint8_t)(1 << (p % 8)); }
            }
        }
        return o;
    }
    inline std::vector<uint8_t> unpack7(const uint8_t* d, size_t n, int fillBits = 0) {
        std::vector<uint8_t> o;
        size_t bits = n * 8;
        for (size_t p = (size_t)fillBits; p + 7 <= bits; p += 7) {
            uint8_t v = 0;
            for (int j = 0; j < 7; j++) { size_t q = p + j; if (d[q / 8] & (1 << (q % 8))) { v |= (uint8_t)(1 << j); } }
            o.push_back(v);
        }
        return o;
    }

    // ---------------- text coding schemes ----------------
    enum { CODING_7BIT = 0, CODING_LATIN1 = 1, CODING_UCS2 = 26 };
    inline std::string codingName(int c) {
        if (c == 0) { return "7-bit"; }
        if (c == 26) { return "UCS-2"; }
        if (c == 27) { return "VISCII"; }
        const sds_cp::CodePage* p = sds_cp::find(c);
        return p ? p->name : "coding " + std::to_string(c);
    }
    // text bytes -> UTF-8; false if the coding is not supported (7-bit: fillBits before the first septet)
    inline bool decodeText(const uint8_t* d, size_t n, int coding, std::string& utf8, int fillBits = 0) {
        std::u32string u;
        if (coding == CODING_7BIT) {
            std::vector<uint8_t> s = unpack7(d, n, fillBits);
            // n octets hold n*8/7 septets; when the last septet is only padding (zero), drop it
            if (!s.empty() && s.back() == 0 && ((n * 8 - (size_t)fillBits) % 7) != 0) { s.pop_back(); }
            u = gsmDecode(s);
        }
        else if (coding == CODING_UCS2) {
            for (size_t i = 0; i + 1 < n; i += 2) {
                char32_t c = ((char32_t)d[i] << 8) | d[i + 1];
                if (c >= 0xD800 && c <= 0xDBFF && i + 3 < n) {   // UTF-16BE surrogate pair
                    char32_t lo = ((char32_t)d[i + 2] << 8) | d[i + 3];
                    if (lo >= 0xDC00 && lo <= 0xDFFF) { c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00); i += 2; }
                }
                u += c;
            }
        }
        else {
            const sds_cp::CodePage* p = sds_cp::find(coding);
            if (!p) { return false; }
            for (size_t i = 0; i < n; i++) { u += d[i] < 0x80 ? (char32_t)d[i] : (char32_t)p->hi[d[i] - 0x80]; }
        }
        // strip trailing NUL / CR padding
        while (!u.empty() && (u.back() == 0 || u.back() == U'\r')) { u.pop_back(); }
        utf8 = toUtf8(u);
        return true;
    }
    inline bool latin1Ok(const std::u32string& u) {
        for (char32_t c : u) { if (c > 0xFF) { return false; } }
        return true;
    }
    // smallest coding the text fits into: 7-bit, Latin 1, UCS-2 (like "Smart 7-8-16")
    inline int chooseCoding(const std::u32string& u, bool allow7) {
        std::vector<uint8_t> s;
        if (allow7 && gsmSeptets(u, s)) { return CODING_7BIT; }
        if (latin1Ok(u)) { return CODING_LATIN1; }
        return CODING_UCS2;
    }
    // characters -> octets of the coding (7-bit: packed septets)
    inline std::vector<uint8_t> encodeText(const std::u32string& u, int coding, int fillBits = 0) {
        std::vector<uint8_t> o;
        if (coding == CODING_7BIT) {
            std::vector<uint8_t> s;
            gsmSeptets(u, s);
            o = pack7(s, fillBits);
            // 7 padding bits would read as "@": a CR instead (29.5.4.2 note 1)
            if (((size_t)fillBits + s.size() * 7) % 8 == 1) { o.back() |= (uint8_t)(0x0D << 1); }
        }
        else if (coding == CODING_UCS2) {
            for (char32_t c : u) {
                if (c >= 0x10000) {
                    char32_t v = c - 0x10000, hi = 0xD800 + (v >> 10), lo = 0xDC00 + (v & 0x3ff);
                    o.push_back((uint8_t)(hi >> 8)); o.push_back((uint8_t)hi); o.push_back((uint8_t)(lo >> 8)); o.push_back((uint8_t)lo);
                }
                else { o.push_back((uint8_t)(c >> 8)); o.push_back((uint8_t)c); }
            }
        }
        else { for (char32_t c : u) { o.push_back((uint8_t)(c <= 0xFF ? c : '?')); } }
        return o;
    }
    // number of characters of the coding (7-bit: septets incl. escapes)
    inline size_t codedLength(const std::u32string& u, int coding) {
        if (coding == CODING_7BIT) { std::vector<uint8_t> s; gsmSeptets(u, s); return s.size(); }
        return u.size();
    }

    // ---------------- hex ----------------
    inline std::string toHex(const std::vector<uint8_t>& b) {
        static const char* h = "0123456789ABCDEF";
        std::string s;
        for (uint8_t x : b) { s += h[x >> 4]; s += h[x & 15]; }
        return s;
    }
    inline bool fromHex(const std::string& s, std::vector<uint8_t>& out) {
        out.clear();
        auto v = [](char c) -> int {
            if (c >= '0' && c <= '9') { return c - '0'; }
            if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
            if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
            return -1;
        };
        if (s.size() % 2) { return false; }
        for (size_t i = 0; i < s.size(); i += 2) {
            int a = v(s[i]), b = v(s[i + 1]);
            if (a < 0 || b < 0) { return false; }
            out.push_back((uint8_t)(a * 16 + b));
        }
        return true;
    }

    // ---------------- received SDS ----------------
    enum What { RX_TEXT, RX_PART, RX_REPORT, RX_ACK, RX_SHORT_REPORT, RX_STATUS, RX_DATA, RX_INVALID };
    // delivery status (table 29.16): 0..31 success, 32..63 temporary error, 64..127 / 128.. failure
    inline bool statusSuccess(int s) { return s >= 0 && s < 32; }
    inline bool statusTemporary(int s) { return s >= 32 && s < 64; }
    inline bool statusConsumed(int s) { return s == 2 || s == 3; }

    struct Rx {
        int what = RX_INVALID;
        int pid = -1;
        bool immediate = false;   // 9, 137
        bool group = false;       // service selection bit of an SDS-TRANSFER (uplink meaning)
        int drr = 0;              // delivery report request of a received SDS-TRANSFER
        int ref = -1;             // message reference (SDS-TL)
        int status = -1;          // delivery status / short report type / status value
        int coding = -1;
        bool hasText = false;
        std::string text;         // UTF-8
        std::string stamp;        // "DD.MM. hh:mm" from the time stamp, "" none
        // concatenation part
        int concat = 0;           // 138 (UDH) or 140/12 (29.5.14)
        int cref = -1, total = 0, seq = 0;
        int innerPid = -1;        // 140: PID of the user payload (first part)
        std::vector<uint8_t> payload;   // 140: user data of the part; 138: the text octets of the part
        int fill = 0;             // 138 7-bit: fill bits before the text of the part
        size_t bytes = 0;
    };

    // time stamp (table 29.40): 2 timeframe, 2 reserved, 4 month, 5 day, 5 hour, 6 minute
    inline std::string stampText(const uint8_t* d) {
        int month = d[0] & 0x0f, day = d[1] >> 3, hour = ((d[1] & 7) << 2) | (d[2] >> 6), minute = d[2] & 0x3f;
        char b[24];
        snprintf(b, sizeof(b), "%02d.%02d. %02d:%02d", day, month, hour, minute);
        return b;
    }

    // text SDU: time stamp used + coding, [time stamp], text (table 29.28); udh: user data header (table 29.45)
    inline bool parseTextSdu(const uint8_t* d, size_t n, Rx& r, bool udh) {
        if (n < 1) { return false; }
        bool ts = d[0] & 0x80;
        r.coding = d[0] & 0x7f;
        size_t i = 1;
        if (ts) { if (n < 4) { return false; } r.stamp = stampText(d + 1); i = 4; }
        if (udh) {
            if (i >= n) { return false; }
            size_t udhl = d[i];
            size_t start = i + 1, end = start + udhl;
            if (end > n) { return false; }
            for (size_t k = start; k + 1 < end;) {
                int iei = d[k], len = d[k + 1];
                if (k + 2 + (size_t)len > end) { break; }
                if (iei == 0x00 && len == 3) { r.cref = d[k + 2]; r.total = d[k + 3]; r.seq = d[k + 4]; }
                if (iei == 0x08 && len == 4) { r.cref = (d[k + 2] << 8) | d[k + 3]; r.total = d[k + 4]; r.seq = d[k + 5]; }
                k += 2 + (size_t)len;
            }
            // 7-bit: the text starts on a septet boundary after the header (TS 100 900 / TS 123 040)
            r.fill = 0;
            if (r.coding == CODING_7BIT) { size_t hb = (udhl + 1) * 8; r.fill = (int)((7 - hb % 7) % 7); }
            r.payload.assign(d + end, d + n);
            if (r.total > 1) { r.what = RX_PART; r.concat = 138; return true; }
            r.hasText = decodeText(d + end, n - end, r.coding, r.text, r.fill);
            return true;
        }
        r.hasText = decodeText(d + i, n - i, r.coding, r.text);
        return true;
    }

    // SDS-TL header after the PID and the message type octet: reference and the storage/forward
    // part (table 29.14); returns the offset of the user data, 0 if too short
    inline size_t tlTransferHeader(const uint8_t* d, size_t n) {
        if (n < 3) { return 0; }
        size_t i = 3;
        if (d[1] & 1) {   // storage/forward control information available
            if (n < 4) { return 0; }
            int fwd = d[3] & 7;   // 5 bits validity period, 3 bits forward address type
            i = 4;
            if (fwd == 0) { i += 1; }
            else if (fwd == 1) { i += 3; }
            else if (fwd == 2) { i += 6; }
            else if (fwd == 3) {
                if (i >= n) { return 0; }
                int digits = d[i];
                i += 1 + (size_t)(digits + 1) / 2;
            }
            if (i > n) { return 0; }
        }
        return i;
    }

    // an SDS from +CTSDSR: AI service (EN 300 392-5 6.17.3) and the data octets
    inline Rx parse(int ai, const std::vector<uint8_t>& d, int hmdPid = 220) {
        Rx r;
        r.bytes = d.size();
        if (ai == 13) {   // status
            if (d.size() < 2) { return r; }
            int v = (d[0] << 8) | d[1];
            r.status = v;
            if ((v >> 10) == 0x1F) { r.what = RX_SHORT_REPORT; r.status = (v >> 8) & 3; r.ref = v & 0xff; }   // 29.4.2.3
            else { r.what = RX_STATUS; }
            return r;
        }
        if (ai >= 9 && ai <= 11) { r.what = RX_DATA; r.payload = d; return r; }
        if (d.empty()) { return r; }
        r.pid = d[0];
        const uint8_t* p = d.data();
        size_t n = d.size();
        if (!usesTl(r.pid)) {
            if (r.pid == 2 || r.pid == 9) {   // simple text: PID, reserved + coding, text (table 29.27)
                if (n < 2) { return r; }
                r.immediate = r.pid == 9;
                r.coding = p[1] & 0x7f;
                r.hasText = decodeText(p + 2, n - 2, r.coding, r.text);
                r.what = RX_TEXT;
                return r;
            }
            if (r.pid == 12) {   // concatenated SDS without SDS-TL (table 29.62)
                size_t i = 1;
                if (i >= n) { return r; }
                bool ext = p[i] & 0x10;
                int ref = p[i] & 0x0f;
                if (ext) { if (i + 1 >= n) { return r; } ref = ((((p[i] & 0x0f) << 4) | (p[i + 1] >> 4)) << 4) | (p[i + 1] & 0x0f); i++; }
                i++;
                if (i + 2 > n) { return r; }
                r.cref = ref; r.total = p[i]; r.seq = p[i + 1]; i += 2;
                if (r.seq == 1 && i < n) { r.innerPid = p[i]; i++; }
                r.payload.assign(p + i, p + n);
                r.concat = 12;
                r.what = RX_PART;
                return r;
            }
            r.what = RX_DATA;
            r.payload.assign(p + 1, p + n);
            return r;
        }
        if (n < 2) { return r; }
        int type = p[1] >> 4;
        if (type == 1) {   // SDS-REPORT: ack required, reserved, S/F, delivery status, reference
            if (n < 4) { return r; }
            r.what = RX_REPORT; r.status = p[2]; r.ref = p[3];
            return r;
        }
        if (type == 2) {   // SDS-ACK
            if (n < 4) { return r; }
            r.what = RX_ACK; r.status = p[2]; r.ref = p[3];
            return r;
        }
        if (type != 0) { r.what = RX_DATA; r.payload.assign(p + 2, p + n); return r; }
        // SDS-TRANSFER
        r.drr = (p[1] >> 2) & 3;
        r.group = (p[1] >> 1) & 1;
        r.ref = n > 2 ? p[2] : -1;
        size_t u = tlTransferHeader(p, n);
        if (u == 0) { return r; }
        if (r.pid == 140) {   // concatenation control (table 29.60), then the part (table 29.63)
            size_t i = u;
            if (i >= n) { return r; }
            bool ext = p[i] & 0x10;
            int ref = p[i] & 0x0f;
            if (ext) {
                if (i + 1 >= n) { return r; }
                int e = ((p[i] & 0x0f) << 4) | (p[i + 1] >> 4);   // extension (8 bits), then the short reference
                ref = (e << 4) | (p[i + 1] & 0x0f);
                i++;
            }
            i++;
            if (i + 2 > n) { return r; }
            r.cref = ref; r.total = p[i]; r.seq = p[i + 1]; i += 2;
            if (r.seq == 1 && i < n) { r.innerPid = p[i]; i++; }
            r.payload.assign(p + i, p + n);
            r.concat = 140;
            r.what = RX_PART;
            return r;
        }
        if (r.pid == 138) {
            r.what = RX_TEXT;
            parseTextSdu(p + u, n - u, r, true);
            return r;
        }
        r.immediate = r.pid == 137;
        // text and home mode display texts (and unknown TL PIDs, when their data reads as a text SDU)
        Rx t = r;
        if (parseTextSdu(p + u, n - u, t, false) && t.hasText && (r.pid == 130 || r.pid == 137 || r.pid == 220 || r.pid == hmdPid)) {
            t.what = RX_TEXT;
            return t;
        }
        r.what = RX_DATA;
        r.payload.assign(p + u, p + n);
        return r;
    }

    // user payload of a reassembled 29.5.14 message: PID of the payload, then its data (without SDS-TL header)
    inline Rx parseConcatPayload(int innerPid, const std::vector<uint8_t>& d) {
        Rx r;
        r.pid = innerPid;
        r.bytes = d.size();
        r.immediate = innerPid == 137 || innerPid == 9;
        if (innerPid == 2 || innerPid == 9 || innerPid >= 128) {
            if (!d.empty()) {
                if (innerPid == 2 || innerPid == 9) { r.coding = d[0] & 0x7f; r.hasText = decodeText(d.data() + 1, d.size() - 1, r.coding, r.text); }
                else { parseTextSdu(d.data(), d.size(), r, false); }
            }
        }
        r.what = r.hasText ? RX_TEXT : RX_DATA;
        if (!r.hasText) { r.payload = d; }
        return r;
    }

    // collects the parts of long messages (138 and 12/140); key: sender and concatenation reference
    class Reassembler {
    public:
        // returns true and the whole message in out when the last part arrived
        bool add(const std::string& from, const Rx& part, double now, Rx& out) {
            purge(now);
            std::string key = from + "/" + std::to_string(part.concat) + "/" + std::to_string(part.cref) + "/" + std::to_string(part.total);
            Entry& e = m[key];
            e.t = now;
            e.total = part.total;
            if (part.seq >= 1 && part.seq <= part.total) { e.parts[part.seq] = part; }   // repetitions overwrite (29.5.14.6)
            if ((int)e.parts.size() < e.total) { return false; }
            out = Rx();
            if (part.concat == 138) {
                out.pid = 138;
                std::string all;
                bool ok = true;
                for (auto& kv : e.parts) {
                    std::string s;
                    if (!decodeText(kv.second.payload.data(), kv.second.payload.size(), kv.second.coding, s, kv.second.fill)) { ok = false; }
                    all += s;
                    out.coding = kv.second.coding;
                    if (!kv.second.stamp.empty()) { out.stamp = kv.second.stamp; }
                }
                out.hasText = ok;
                out.text = all;
                out.what = RX_TEXT;
            }
            else {
                std::vector<uint8_t> d;
                int inner = -1;
                for (auto& kv : e.parts) {
                    if (kv.first == 1) { inner = kv.second.innerPid; }
                    d.insert(d.end(), kv.second.payload.begin(), kv.second.payload.end());
                }
                out = parseConcatPayload(inner, d);
            }
            out.total = e.total;
            out.concat = part.concat;
            out.group = part.group;
            m.erase(key);
            return true;
        }
        size_t pending() const { return m.size(); }
    private:
        struct Entry { double t = 0; int total = 0; std::map<int, Rx> parts; };
        void purge(double now) {
            for (auto it = m.begin(); it != m.end();) { if (now - it->second.t > 600.0) { it = m.erase(it); } else { ++it; } }
        }
        std::map<std::string, Entry> m;
    };

    // ---------------- messages to send ----------------
    struct TxSpec {
        int pid = 130;           // 130, 137, 2, 9 or the home mode display PID (any TL PID with a text SDU)
        bool group = false;      // to a group: no report, service selection "group", no concatenation
        bool report = false;     // request "message received" report (individual SDS-TL only)
        int concat = 138;        // long texts: 138 (user data header) or 140 (29.5.14)
        int maxBits = 1184;      // longest SDS the radio accepts (+CMGS=? of the radio)
        int maxChars = 0;        // limit of the text (home mode display 24), 0 none
        bool allow7 = true;      // 7-bit coding allowed (home mode display: ISO 8859-1 / UCS-2 only, as tested)
        std::u32string text;
    };
    struct TxPart {
        std::vector<uint8_t> pdu;
        int refIndex = 0;        // index of the message reference (the caller numbers them)
        bool report = false;
    };
    // the PDUs of a message; message references are written as placeholders 0 and set with setRef
    inline const int MAX_TEXT = 1000;
    inline bool build(const TxSpec& s, std::vector<TxPart>& parts, std::string& err, int& codingUsed) {
        parts.clear();
        err.clear();
        if (s.text.empty()) { err = "empty"; return false; }
        if ((int)s.text.size() > MAX_TEXT) { err = "too long"; return false; }
        if (s.maxChars > 0 && (int)s.text.size() > s.maxChars) { err = "too long"; return false; }
        size_t maxBytes = (size_t)(s.maxBits / 8);
        bool tl = usesTl(s.pid);
        bool report = tl && s.report && !s.group;
        uint8_t hdr = (uint8_t)(((report ? 1 : 0) << 2) | ((s.group ? 1 : 0) << 1));   // type 0000, DRR, SS, S/F 0
        int coding = chooseCoding(s.text, s.allow7);
        std::vector<uint8_t> body = encodeText(s.text, coding);
        // single SDS
        size_t head = tl ? 4 : 2;   // PID, type, reference, coding | PID, coding
        if (head + body.size() <= maxBytes) {
            TxPart p;
            p.pdu.push_back((uint8_t)s.pid);
            if (tl) { p.pdu.push_back(hdr); p.pdu.push_back(0); }
            p.pdu.push_back((uint8_t)coding);
            p.pdu.insert(p.pdu.end(), body.begin(), body.end());
            p.report = report;
            parts.push_back(p);
            codingUsed = coding;
            return true;
        }
        // too long for one SDS: concatenation, only to an individual address and only with SDS-TL texts
        if (s.group) { err = "too long for a group"; return false; }
        if (!tl || s.maxChars > 0) { err = "too long"; return false; }
        if (coding == CODING_7BIT) { coding = latin1Ok(s.text) ? CODING_LATIN1 : CODING_UCS2; }
        body = encodeText(s.text, coding);
        if (s.concat == 140) {
            // user data of all parts: PID 130 / 137, coding, text (table 29.63); 7 octets of header per part
            std::vector<uint8_t> ud;
            ud.push_back((uint8_t)s.pid);
            ud.push_back((uint8_t)coding);
            ud.insert(ud.end(), body.begin(), body.end());
            size_t per = maxBytes - 6;   // PID, type, ref, control, number, sequence
            if (coding == CODING_UCS2) { per &= ~(size_t)1; }
            size_t total = (ud.size() + per - 1) / per;
            if (total > 255) { err = "too long"; return false; }
            for (size_t k = 0; k < total; k++) {
                TxPart p;
                p.pdu = { 140, hdr, 0, 0x00 /* control: transfer, short reference set by setRef */, (uint8_t)total, (uint8_t)(k + 1) };
                size_t a = k * per, b = (std::min)(ud.size(), a + per);
                p.pdu.insert(p.pdu.end(), ud.begin() + (long)a, ud.begin() + (long)b);
                p.report = report;
                p.refIndex = (int)k;
                parts.push_back(p);
            }
        }
        else {
            // user data header with the 8-bit concatenation element (TS 123 040): 05 00 03 ref total seq
            size_t per = maxBytes - 4 - 6;
            if (coding == CODING_UCS2) { per &= ~(size_t)1; }
            size_t total = (body.size() + per - 1) / per;
            if (total > 255) { err = "too long"; return false; }
            for (size_t k = 0; k < total; k++) {
                TxPart p;
                p.pdu = { 138, hdr, 0, (uint8_t)coding, 5, 0x00, 3, 0 /* reference */, (uint8_t)total, (uint8_t)(k + 1) };
                size_t a = k * per, b = (std::min)(body.size(), a + per);
                p.pdu.insert(p.pdu.end(), body.begin() + (long)a, body.begin() + (long)b);
                p.report = report;
                p.refIndex = (int)k;
                parts.push_back(p);
            }
        }
        codingUsed = coding;
        return true;
    }
    // message reference of a part (SDS-TL) and, for long texts, the concatenation reference
    inline void setRef(TxPart& p, int msgRef, int concatRef) {
        if (p.pdu.size() < 3 || !usesTl(p.pdu[0])) { return; }
        p.pdu[2] = (uint8_t)msgRef;
        if (p.pdu[0] == 140 && p.pdu.size() > 3) { p.pdu[3] = (uint8_t)(concatRef & 0x0f); }
        if (p.pdu[0] == 138 && p.pdu.size() > 7) { p.pdu[7] = (uint8_t)concatRef; }
    }
}
