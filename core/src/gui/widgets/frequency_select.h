#pragma once
#include <imgui.h>
#include <imgui_internal.h>
#include <stdint.h>

class FrequencySelect {
public:
    FrequencySelect();
    void init();
    void draw();
    void setFrequency(int64_t freq);

    uint64_t frequency;
    bool frequencyChanged = false;
    bool digitHovered = false;

    // tooltips (a module may replace them with translated texts; static strings only)
    const char* unitTip = "Enter the frequency (MHz)\nDouble click on the digits or key F";
    const char* entryTip = "Frequency in MHz (433.45 or 433,45)\nalso with unit: 433450k, 433450000 Hz, 0.43345 GHz\nEnter: tune   Esc: cancel";

    bool limitFreq;
    uint64_t minFreq;
    uint64_t maxFreq;

private:
    void onPosChange();
    void onResize();
    void incrementDigit(int i);
    void decrementDigit(int i);
    void moveCursorToDigit(int i);
    int firstShownDigit();
    void drawEditor();
    void openEditor();
    // keyboard entry: in MHz without a unit, or with Hz / kHz / MHz / GHz (k, M, G); false: invalid
    static bool parseEntry(const char* txt, double& hz);

    ImVec2 widgetPos;
    ImVec2 lastWidgetPos;
    int lastFirst = -1;

    int digits[12];
    ImVec2 digitBottomMins[12];
    ImVec2 digitTopMins[12];
    ImVec2 digitBottomMaxs[12];
    ImVec2 digitTopMaxs[12];

    char buf[100];

    // text entry (double click on the digits, click on the unit or the F key)
    bool editing = false;
    bool editFocus = false;
    bool editError = false;
    bool editWasActive = false;
    ImFont* tipFont = nullptr;   // font around the widget (tooltips)
    char editBuf[64] = {0};
    float widgetW = 0.0f;
    // frequency before the first click of a possible double click (undone when it becomes one)
    uint64_t clickStartFreq = 0;
    double lastClickT = -10.0;
};