#include <cstring>
#include <algorithm>
#include <gui/style.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <config.h>
#include <utils/flog.h>
#include <filesystem>
#include "utils/wstr.h"
#include "brown/imgui-notify/tahoma.h"
#include "gui/brown/imgui-notify/imgui_notify.h"

namespace style {
    ImFont* notificationFont;
    ImFont* tinyFont;
    ImFont* baseFont;
    ImFont* bigFont;
    ImFont* mediumFont;
    ImFont* hugeFont;
    ImFont* valueFont;
    ImVector<ImWchar> baseRanges;
    ImVector<ImWchar> bigRanges;
    ImVector<ImWchar> hugeRanges;

#ifndef __ANDROID__
    float uiScale = 1.0f;
#else
    float uiScale = 3.0f;
#endif

    bool loadFonts(std::string resDir) {
        ImFontAtlas* fonts = ImGui::GetIO().Fonts;
        if (!std::filesystem::is_directory(wstr::str2wstr(resDir))) {
            flog::error("Invalid resource directory: {0}", resDir);
            return false;
        }

        // Create base font range
        ImFontGlyphRangesBuilder baseBuilder;
        baseBuilder.AddRanges(fonts->GetGlyphRangesDefault());
        baseBuilder.AddRanges(fonts->GetGlyphRangesCyrillic());
        // AIA: Greek capital delta, en dash, ellipsis, <= >= (all in Roboto)
        static const ImWchar extraRange[] = { 0x0394, 0x0394, 0x2013, 0x2013, 0x2026, 0x2026, 0x2264, 0x2265, 0 };
        baseBuilder.AddRanges(extraRange);
        baseBuilder.BuildRanges(&baseRanges);

        // Create big font range
        ImFontGlyphRangesBuilder bigBuilder;
//        const ImWchar bigRange[] = { '.', '9', '+', '-', 0 };
//        bigBuilder.AddRanges(bigRange);
        bigBuilder.AddRanges(fonts->GetGlyphRangesDefault());
        bigBuilder.AddRanges(extraRange);
        bigBuilder.BuildRanges(&bigRanges);

        // Create huge font range
        ImFontGlyphRangesBuilder hugeBuilder;
        const ImWchar hugeRange[] = { 'S', 'S', 'D', 'D', 'R', 'R', '+', '+', ' ', ' ', 0 };
        hugeBuilder.AddRanges(hugeRange);
        hugeBuilder.BuildRanges(&hugeRanges);
        
        // Add bigger fonts for frequency select and title
        // AIA: one family (Roboto), Regular for text, Medium for values
        std::string regular = resDir + "/fonts/Roboto-Regular.ttf";
        if (!std::filesystem::is_regular_file(wstr::str2wstr(regular))) { regular = resDir + "/fonts/Roboto-Medium.ttf"; }
        baseFont = fonts->AddFontFromFileTTF(regular.c_str(), 18.0f * uiScale, NULL, baseRanges.Data);
        valueFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 22.0f * uiScale, NULL, baseRanges.Data);
        mediumFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 25.0f * uiScale, NULL, baseRanges.Data);
        bigFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 45.0f * uiScale, NULL, bigRanges.Data);
        hugeFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 128.0f * uiScale, NULL, hugeRanges.Data);
        tinyFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 12.0f * uiScale, NULL, baseRanges.Data);

        ImGuiIO* io = &ImGui::GetIO();
        // We must load a font before loading notify, because we cannot merge font-awesome with default font
        // FontDataOwnedByAtlas = false is required (also in ImGui::MergeIconsWithLatestFont())
        // because otherwise ImGui will call free() while freeing resources which will lead into a crash
        // since tahoma is defined as readonly and wasn't allocated with malloc()
        ImFontConfig font_cfg;
        font_cfg.FontDataOwnedByAtlas = false;
        notificationFont = io->Fonts->AddFontFromMemoryTTF((void*)tahoma, sizeof(tahoma), 20.f * uiScale, &font_cfg);

        // Initialize notify
        ImGui::MergeIconsWithLatestFont(16.f, false);



        return true;
    }

    void beginDisabled() {
        ImGui::PushItemFlag(ImGuiItemFlags_Disabled, true);
        auto& style = ImGui::GetStyle();
        ImVec4* colors = style.Colors;
        ImVec4 btnCol = colors[ImGuiCol_Button];
        ImVec4 frameCol = colors[ImGuiCol_FrameBg];
        ImVec4 textCol = colors[ImGuiCol_Text];
        btnCol.w = 0.15f;
        frameCol.w = 0.30f;
        textCol.w = 0.65f;
        ImGui::PushStyleColor(ImGuiCol_Button, btnCol);
        ImGui::PushStyleColor(ImGuiCol_FrameBg, frameCol);
        ImGui::PushStyleColor(ImGuiCol_Text, textCol);
    }

    void endDisabled() {
        ImGui::PopItemFlag();
        ImGui::PopStyleColor(3);
    }
}

namespace ImGui {
    // AIA: optional label column; > 0: the field after a label starts at this
    // distance from the start of the line, so that fields and lists are flush
    static float leftLabelColumn = 0.0f;
    void SetLeftLabelColumn(float w) { leftLabelColumn = w; }
    float GetLeftLabelColumn() { return leftLabelColumn; }

    void LeftLabel(const char* text) {
        float vpos = ImGui::GetCursorPosY();
        float x0 = ImGui::GetCursorPosX();
        ImGui::SetCursorPosY(vpos + GImGui->Style.FramePadding.y);
        ImGui::TextUnformatted(text);
        float tw = ImGui::CalcTextSize(text).x + GImGui->Style.ItemSpacing.x;
        if (leftLabelColumn > 0.0f && tw <= leftLabelColumn) { ImGui::SameLine(x0 + leftLabelColumn); }
        else { ImGui::SameLine(); }
        ImGui::SetCursorPosY(vpos);
    }

    void FillWidth() {
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
    }
}

namespace style {
    void sectionBar(const char* text, const char* right) {
        float w = ImGui::GetContentRegionAvail().x;
        ImVec2 p = ImGui::GetCursorScreenPos();
        float h = ImGui::GetFrameHeight();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 pad = ImGui::GetStyle().FramePadding;
        dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(ImGuiCol_TableHeaderBg), 3.0f);
        dl->AddText(ImVec2(p.x + pad.x, p.y + pad.y), ImGui::GetColorU32(ImGuiCol_Text), text);
        if (right) {
            float rw = ImGui::CalcTextSize(right).x;
            dl->AddText(ImVec2(p.x + w - rw - pad.x, p.y + pad.y), ImGui::GetColorU32(ImGuiCol_TextDisabled), right);
        }
        ImGui::Dummy(ImVec2(w, h));
    }

    int headerStrip(const char* title, const char* where, const char* keysZ) {
        float w = ImGui::GetContentRegionAvail().x;
        float h = ImGui::GetFrameHeight() + 6.0f * uiScale;
        ImVec2 p = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(ImGuiCol_TableHeaderBg));
        float ty = p.y + (h - ImGui::GetTextLineHeight()) * 0.5f;
        float x = p.x + ImGui::GetStyle().FramePadding.x;
        dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(ImGuiCol_Text), title);
        if (where && *where) {
            x += ImGui::CalcTextSize(title).x + ImGui::GetFontSize();
            dl->AddText(ImVec2(x, ty), ImGui::GetColorU32(ImGuiCol_TextDisabled), where);
        }
        float pad = ImGui::GetStyle().FramePadding.x * 2.0f;
        float sp = ImGui::GetStyle().ItemSpacing.x;
        float total = 0.0f;
        int n = 0;
        for (const char* k = keysZ; k && *k; k += strlen(k) + 1, n++) { total += ImGui::CalcTextSize(k).x + 2.0f * pad + (n ? sp : 0.0f); }
        int r = -1;
        ImGui::SetCursorScreenPos(ImVec2(p.x + w - total - 2.0f * uiScale, p.y + 2.0f * uiScale));
        int i = 0;
        for (const char* k = keysZ; k && *k; k += strlen(k) + 1, i++) {
            if (i) { ImGui::SameLine(); }
            ImGui::PushID(i);
            if (ImGui::Button(k, ImVec2(ImGui::CalcTextSize(k).x + 2.0f * pad, h - 4.0f * uiScale))) { r = i; }
            ImGui::PopID();
        }
        ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + h + ImGui::GetStyle().ItemSpacing.y));
        return r;
    }
}
