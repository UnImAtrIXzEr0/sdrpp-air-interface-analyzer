#pragma once
#include <imgui.h>
#include <string>
#include <module.h>

namespace style {
    SDRPP_EXPORT ImFont* notificationFont;
    SDRPP_EXPORT ImFont* tinyFont;
    SDRPP_EXPORT ImFont* baseFont;
    SDRPP_EXPORT ImFont* bigFont;
    SDRPP_EXPORT ImFont* mediumFont;
    SDRPP_EXPORT ImFont* hugeFont;
    // AIA: Roboto Medium 22 px for prominent values (base text is Roboto Regular 18 px)
    SDRPP_EXPORT ImFont* valueFont;
    SDRPP_EXPORT float uiScale;

    bool setDefaultStyle(std::string resDir);
    bool loadFonts(std::string resDir);
    void beginDisabled();
    void endDisabled();
    void testtt();

    // AIA: elements of the measuring surface for windows of the core
    // section bar across the width (text left, optional note right)
    void sectionBar(const char* text, const char* right = nullptr);
    // header strip of a window without title bar: title, optional location,
    // keys on the right (labels separated by '\0', list ended by "\0\0");
    // returns the index of the pressed key or -1
    int headerStrip(const char* title, const char* where, const char* keysZ);
}

namespace ImGui {
    void LeftLabel(const char* text);
    void SetLeftLabelColumn(float w);   // AIA: 0 = label directly before the field
    float GetLeftLabelColumn();
    void FillWidth();
}