#pragma once
// Map of M17 stations: the positions sent by the stations (GNSS data in the META
// field of the LSF, M17 Protocol Specification 3.1.3, and APRS position reports in
// packet mode, protocol 0x02 of Table 3.20) on the map tiles of the drive test,
// with callsign labels and the own position of the GPS receiver. Zoom with the
// mouse wheel, pan by dragging, double click fits all stations.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <imgui.h>
#include <gui/style.h>
#include "drive_map.h"
#include "map_tiles.h"
#include "tetra_colors.h"
#include "ui_text.h"

namespace m17map {
    struct Station {
        std::string call;
        double lat = 0, lon = 0;
        bool altValid = false;
        double alt = 0;
        time_t heard = 0;         // wall time of the transmission with the position
        bool aprs = false;        // from an APRS packet (else META GNSS)
        bool live = false;        // transmitting now
    };

}

class M17StationMap {
public:
    TileLayer* tiles = nullptr;
    std::string attribution;

    void requestFit() { fitPending = true; }

    void draw(const char* id, ImVec2 size, const std::vector<m17map::Station>& st, bool ownValid, double ownLat, double ownLon) {
        size.x = (std::max)(size.x, 50.0f);
        size.y = (std::max)(size.y, 50.0f);
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImVec2 p1(p0.x + size.x, p0.y + size.y);
        ImGui::InvisibleButton(id, size, ImGuiButtonFlags_MouseButtonLeft);
        const bool hovered = ImGui::IsItemHovered();
        ImGuiIO& io = ImGui::GetIO();
        const double cx = p0.x + size.x * 0.5, cy = p0.y + size.y * 0.5;
        const bool have = !st.empty() || ownValid;
        // a new station: fit again, unless the user moved the map
        if (have && (fitPending || !viewSet || (!userMoved && (int)st.size() != lastCount))) {
            fit(st, ownValid, ownLat, ownLon, size);
            fitPending = false;
            viewSet = true;
        }
        lastCount = (int)st.size();
        if (hovered && io.MouseWheel != 0.0f) {
            double mx = io.MousePos.x - cx, my = io.MousePos.y - cy, la, lo;
            unproject(mx, my, la, lo);
            mpp = std::clamp(mpp * std::pow(1.25, -io.MouseWheel), 0.2, 50000.0);
            double nx, ny;
            project(la, lo, nx, ny);
            unproject(nx - mx, ny - my, cLat, cLon);
            userMoved = true;
        }
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 2.0f)) {
            ImVec2 d = io.MouseDelta;
            if (d.x != 0.0f || d.y != 0.0f) { unproject(-d.x, -d.y, cLat, cLon); userMoved = true; }
        }
        if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) { fitPending = true; userMoved = false; }

        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(p0, p1, true);
        ImVec4 wb = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg), fb = ImGui::GetStyleColorVec4(ImGuiCol_FrameBg);
        dl->AddRectFilled(p0, p1, ImGui::ColorConvertFloat4ToU32(ImVec4((wb.x + fb.x) * 0.5f, (wb.y + fb.y) * 0.5f, (wb.z + fb.z) * 0.5f, 1.0f)));
        const float us = style::uiScale;
        const bool map = tiles && tiles->isActive();
        if (map && have) {
            tiles->draw(dl, p0, p1, cLat, mpp,
                        [&](double la, double lo) { double x, y; project(la, lo, x, y); return ImVec2((float)(cx + x), (float)(cy + y)); },
                        [&](double sx, double sy, double& la, double& lo) { unproject(sx - cx, sy - cy, la, lo); }, 0.75f);
        }
        ImU32 textCol = ImGui::GetColorU32(ImGuiCol_Text);
        ImU32 dimCol = ImGui::GetColorU32(ImGuiCol_TextDisabled);
        if (!have) {
            const char* t = ui_text::T("No M17 station has sent a position yet (GNSS in the META field or APRS packet).");
            ImVec2 ts = ImGui::CalcTextSize(t);
            dl->AddText(ImVec2((float)cx - ts.x * 0.5f, (float)cy - ts.y * 0.5f), dimCol, t);
        }
        else {
            if (ownValid) {
                double x, y;
                project(ownLat, ownLon, x, y);
                ImVec2 c((float)(cx + x), (float)(cy + y));
                float r = 6.0f * us;
                dl->AddQuadFilled(ImVec2(c.x, c.y - r), ImVec2(c.x + r, c.y), ImVec2(c.x, c.y + r), ImVec2(c.x - r, c.y), ImGui::ColorConvertFloat4ToU32(tc::cyan()));
                dl->AddQuad(ImVec2(c.x, c.y - r), ImVec2(c.x + r, c.y), ImVec2(c.x, c.y + r), ImVec2(c.x - r, c.y), IM_COL32(0, 0, 0, 200), 1.0f);
            }
            hoverIdx = -1;
            for (size_t i = 0; i < st.size(); i++) {
                const m17map::Station& s = st[i];
                double x, y;
                project(s.lat, s.lon, x, y);
                ImVec2 c((float)(cx + x), (float)(cy + y));
                float r = (s.live ? 7.0f : 5.5f) * us;
                ImU32 col = ImGui::ColorConvertFloat4ToU32(s.live ? tc::good() : tc::orange());
                dl->AddCircleFilled(c, r, col);
                dl->AddCircle(c, r, IM_COL32(0, 0, 0, 220), 0, 1.5f);
                ImVec2 ts = ImGui::CalcTextSize(s.call.c_str());
                ImVec2 tp(c.x + r + 3.0f * us, c.y - ts.y * 0.5f);
                dl->AddRectFilled(ImVec2(tp.x - 2 * us, tp.y - 1 * us), ImVec2(tp.x + ts.x + 2 * us, tp.y + ts.y + 1 * us), ImGui::GetColorU32(ImGuiCol_PopupBg, 0.85f), 3 * us);
                dl->AddText(tp, textCol, s.call.c_str());
                if (hovered && std::hypot(io.MousePos.x - c.x, io.MousePos.y - c.y) <= r + 3 * us) { hoverIdx = (int)i; }
            }
            drawScale(dl, p0, p1);
            if (map && !attribution.empty()) {
                ImVec2 ts = ImGui::CalcTextSize(attribution.c_str());
                ImVec2 a(p1.x - ts.x - 6 * us, p1.y - ts.y - 4 * us);
                dl->AddRectFilled(ImVec2(a.x - 3 * us, a.y - 1 * us), ImVec2(p1.x, p1.y), ImGui::GetColorU32(ImGuiCol_WindowBg, 0.75f));
                dl->AddText(a, textCol, attribution.c_str());
            }
        }
        dl->AddRect(p0, p1, ImGui::GetColorU32(ImGuiCol_Border));
        dl->PopClipRect();
        if (hovered && hoverIdx >= 0 && hoverIdx < (int)st.size() && !ImGui::IsItemActive()) {
            const m17map::Station& s = st[hoverIdx];
            std::string t = s.call + "\n" + fmtPos(s.lat, s.lon);
            if (s.altValid) { char b[48]; snprintf(b, sizeof(b), "\n%s %.0f m", ui_text::T("altitude"), s.alt); t += b; }
            if (ownValid) { t += "\n" + distText(ownLat, ownLon, s.lat, s.lon); }
            t += std::string("\n") + ui_text::T(s.aprs ? "from an APRS packet" : "from the META field (GNSS)");
            ImGui::SetTooltip("%s", t.c_str());
        }
    }

    static std::string fmtPos(double lat, double lon) {
        char b[64];
        snprintf(b, sizeof(b), "%.5f, %.5f", lat, lon);
        return b;
    }
    // distance and bearing from the own position
    static std::string distText(double la0, double lo0, double la1, double lo1) {
        double d = drivemap::distanceM(la0, lo0, la1, lo1);
        double p1 = la0 * drivemap::PI / 180, p2 = la1 * drivemap::PI / 180, dl = (lo1 - lo0) * drivemap::PI / 180;
        double brg = std::atan2(std::sin(dl) * std::cos(p2), std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl)) * 180.0 / drivemap::PI;
        brg = std::fmod(brg + 360.0, 360.0);
        char b[64];
        if (d >= 1000) { snprintf(b, sizeof(b), "%.1f km, %.0f°", d / 1000.0, brg); }
        else { snprintf(b, sizeof(b), "%.0f m, %.0f°", d, brg); }
        return b;
    }

private:
    double cLat = 0, cLon = 0, mpp = 10;
    bool viewSet = false, fitPending = false, userMoved = false;
    int lastCount = -1, hoverIdx = -1;

    void project(double lat, double lon, double& x, double& y) const {
        x = (lon - cLon) * drivemap::M_PER_DEG * std::cos(cLat * drivemap::PI / 180) / mpp;
        y = -(lat - cLat) * drivemap::M_PER_DEG / mpp;
    }
    void unproject(double x, double y, double& lat, double& lon) const {
        lat = cLat - y * mpp / drivemap::M_PER_DEG;
        lon = cLon + x * mpp / (drivemap::M_PER_DEG * std::cos(cLat * drivemap::PI / 180));
    }
    void fit(const std::vector<m17map::Station>& st, bool ownValid, double ownLat, double ownLon, ImVec2 size) {
        double la0 = 1e9, la1 = -1e9, lo0 = 1e9, lo1 = -1e9;
        auto add = [&](double la, double lo) { la0 = (std::min)(la0, la); la1 = (std::max)(la1, la); lo0 = (std::min)(lo0, lo); lo1 = (std::max)(lo1, lo); };
        for (const auto& s : st) { add(s.lat, s.lon); }
        if (ownValid) { add(ownLat, ownLon); }
        if (la0 > la1) { return; }
        cLat = (la0 + la1) * 0.5;
        cLon = (lo0 + lo1) * 0.5;
        double ex = (lo1 - lo0) * drivemap::M_PER_DEG * std::cos(cLat * drivemap::PI / 180), ey = (la1 - la0) * drivemap::M_PER_DEG;
        // room for the callsign labels right of the points
        double mx = 140.0 * style::uiScale, my = 50.0 * style::uiScale;
        double w = (std::max)(50.0, (double)size.x - 2 * mx), h = (std::max)(50.0, (double)size.y - 2 * my);
        mpp = std::clamp((std::max)(ex / w, ey / h), 1.0, 50000.0);
        if (ex < 1 && ey < 1) { mpp = 5.0; }   // a single point: about 1 km across
    }
    void drawScale(ImDrawList* dl, ImVec2 p0, ImVec2 p1) {
        const float us = style::uiScale;
        double m = drivemap::niceStep(mpp * 120.0 * us);
        float len = (float)(m / mpp);
        ImVec2 a(p0.x + 12 * us, p1.y - 14 * us);
        ImU32 c = ImGui::GetColorU32(ImGuiCol_Text);
        dl->AddLine(a, ImVec2(a.x + len, a.y), c, 2.0f);
        dl->AddLine(ImVec2(a.x, a.y - 4 * us), ImVec2(a.x, a.y + 1), c, 2.0f);
        dl->AddLine(ImVec2(a.x + len, a.y - 4 * us), ImVec2(a.x + len, a.y + 1), c, 2.0f);
        std::string t = drivemap::distText(m);
        dl->AddText(ImVec2(a.x, a.y - 6 * us - ImGui::GetFontSize()), c, t.c_str());
    }
};
