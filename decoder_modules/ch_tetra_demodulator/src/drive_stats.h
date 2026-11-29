#pragma once
// Statistics of a drive: how much of the distance (and time) was driven in
// each value range of the map value, and the places without service
// ("white spots") with where they start, how long they last and how long
// they are. Used by the map export (HTML, KML) and the drive map on screen.
//
// A sample is put into one class: 0..n-1 (value ranges or serving cells),
// NO_SERVICE (white) or NONE (no value, not counted). The way from one
// sample to the next counts for the class of the later sample, but only if
// the two samples are close in time and place (gaps in the log or a jump of
// the position are not driven distance).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace drive_stats {
    const int NONE = -1;
    const int NO_SERVICE = -2;

    struct Sample {
        time_t t = 0;
        double lat = 0, lon = 0;
        int cls = NONE;
        size_t ref = 0;            // index of the sample in the caller's list
    };

    struct WhiteSpot {
        time_t start = 0;
        double lat = 0, lon = 0;   // where it starts
        double seconds = 0;        // duration
        double metres = 0;         // driven distance within it
        size_t ref = 0;            // first sample (Sample::ref)
    };

    struct Result {
        std::vector<double> metres, seconds;   // per class
        double noServiceMetres = 0, noServiceSeconds = 0;
        double totalMetres = 0, totalSeconds = 0;  // counted classes and no service
        std::vector<WhiteSpot> spots;
        double share(int c) const { return totalMetres > 0 ? 100.0 * (c == NO_SERVICE ? noServiceMetres : metres[(size_t)c]) / totalMetres : 0.0; }
    };

    inline double distM(double lat1, double lon1, double lat2, double lon2) {
        const double R = 6371000.0, d2r = 3.14159265358979323846 / 180.0;
        double dlat = (lat2 - lat1) * d2r, dlon = (lon2 - lon1) * d2r;
        double a = std::sin(dlat / 2) * std::sin(dlat / 2) + std::cos(lat1 * d2r) * std::cos(lat2 * d2r) * std::sin(dlon / 2) * std::sin(dlon / 2);
        return 2 * R * std::asin(std::sqrt((std::min)(1.0, a)));
    }

    // value range of v on a scale lo..hi split into n equal parts; values beyond the ends go to the end classes
    inline int rangeClass(double v, double lo, double hi, int n) {
        if (std::isnan(v) || n < 1 || hi <= lo) { return NONE; }
        int c = (int)std::floor((v - lo) / (hi - lo) * n);
        return c < 0 ? 0 : (c >= n ? n - 1 : c);
    }

    // maxGapS / maxJumpM: two samples further apart are not one piece of the drive
    inline Result compute(const std::vector<Sample>& s, int classes, double maxGapS = 10.0, double maxJumpM = 500.0) {
        Result r;
        r.metres.assign((size_t)(classes > 0 ? classes : 0), 0.0);
        r.seconds.assign(r.metres.size(), 0.0);
        bool inSpot = false;
        const Sample* prev = nullptr;
        for (size_t i = 0; i < s.size(); i++) {
            const Sample& p = s[i];
            if (p.cls == NONE || (p.cls >= classes)) { continue; }
            double dt = 0, dm = 0;
            bool joined = false;
            if (prev) {
                dt = (prev->t && p.t) ? difftime(p.t, prev->t) : 1.0;
                dm = distM(prev->lat, prev->lon, p.lat, p.lon);
                joined = dt >= 0 && dt <= maxGapS && dm <= maxJumpM;
            }
            if (!joined) { dt = 0; dm = 0; }
            if (p.cls == NO_SERVICE) {
                r.noServiceMetres += dm;
                r.noServiceSeconds += dt;
                if (inSpot && joined && prev->cls == NO_SERVICE) {
                    r.spots.back().seconds += dt;
                    r.spots.back().metres += dm;
                }
                else {
                    WhiteSpot w;
                    w.start = p.t;
                    w.lat = p.lat;
                    w.lon = p.lon;
                    w.ref = p.ref;
                    r.spots.push_back(w);
                }
                inSpot = true;
            }
            else {
                r.metres[(size_t)p.cls] += dm;
                r.seconds[(size_t)p.cls] += dt;
                inSpot = false;
            }
            r.totalMetres += dm;
            r.totalSeconds += dt;
            prev = &p;
        }
        // one sample per second: a spot of one sample lasted about a second
        for (auto& w : r.spots) { w.seconds += 1.0; }
        return r;
    }

    inline std::string fmtDuration(double s) {
        char b[32];
        long v = (long)std::lround(s);
        if (v >= 3600) { snprintf(b, sizeof(b), "%ld:%02ld:%02ld", v / 3600, (v / 60) % 60, v % 60); }
        else { snprintf(b, sizeof(b), "%ld:%02ld", v / 60, v % 60); }
        return b;
    }

    inline std::string fmtDistance(double m) {
        char b[32];
        if (m >= 1000) { snprintf(b, sizeof(b), "%.2f km", m / 1000.0); } else { snprintf(b, sizeof(b), "%.0f m", m); }
        return b;
    }
}
