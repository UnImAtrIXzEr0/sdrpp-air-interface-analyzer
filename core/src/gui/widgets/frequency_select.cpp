#include <gui/widgets/frequency_select.h>
#include <config.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <backend.h>
#include <utils/hrfreq.h>
#include <cmath>
#include <cstring>
#include <string>

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#endif
#include <imgui/imgui_internal.h>
#include "gui/menus/display.h"

namespace gui {
    Event<VFOFrequencyChange> vfoFrequencyChanged;
}

bool isInArea(ImVec2 val, ImVec2 min, ImVec2 max) {
    return val.x >= min.x && val.x < max.x && val.y >= min.y && val.y < max.y;
}

FrequencySelect::FrequencySelect() {
}

static int getNumberOfDigits() {
    return displaymenu::phoneLayout ? 9 : 12;
}

void FrequencySelect::init() {
    for (int i = 0; i < getNumberOfDigits(); i++) {
        digits[i] = 0;
    }
}

// Layout in MHz: up to four MHz digits, decimal point, kHz digits, a narrow gap, Hz
// digits, then the unit. Digits in front of the first shown one are always 0 (no
// device of the analyzer tunes above 9999 MHz); they get no area.
int FrequencySelect::firstShownDigit() {
    int n = getNumberOfDigits();
    int s = (std::max)(0, n - 10);
    for (int i = 0; i < s; i++) {
        if (digits[i] != 0) { return i; }
    }
    return s;
}

static float fsPointW() { return ImGui::CalcTextSize(".").x; }
static float fsGapW() { return ImGui::CalcTextSize("0").x * 0.35f; }

void FrequencySelect::onPosChange() {
    ImVec2 digitSz = ImGui::CalcTextSize("0");
    int digitHeight = digitSz.y;
    int digitWidth = digitSz.x;
    int n = getNumberOfDigits();
    int s = firstShownDigit();
    float x = widgetPos.x;
    for (int i = 0; i < n; i++) {
        if (i < s) {
            // no area: never hovered
            digitTopMins[i] = digitTopMaxs[i] = digitBottomMins[i] = digitBottomMaxs[i] = ImVec2(-1e6f, -1e6f);
            continue;
        }
        digitTopMins[i] = ImVec2(x, widgetPos.y);
        digitBottomMins[i] = ImVec2(x, widgetPos.y + (digitHeight / 2));
        digitTopMaxs[i] = ImVec2(x + digitWidth, widgetPos.y + (digitHeight / 2));
        digitBottomMaxs[i] = ImVec2(x + digitWidth, widgetPos.y + digitHeight);
        x += digitWidth;
        if (i == n - 7) { x += fsPointW(); }       // decimal point after the MHz
        else if (i == n - 4) { x += fsGapW(); }    // gap between kHz and Hz
    }
}

void FrequencySelect::incrementDigit(int i) {
    if (i < 0) {
        return;
    }
    if (digits[i] < 9) {
        digits[i]++;
    }
    else {
        digits[i] = 0;
        incrementDigit(i - 1);
    }
    frequencyChanged = true;
}

void FrequencySelect::decrementDigit(int i) {
    if (i < 0) {
        return;
    }
    if (digits[i] > 0) {
        digits[i]--;
    }
    else {
        if (i == 0) { return; }

        // Check if there are non zero digits afterwards
        bool otherNoneZero = false;
        for (int j = i - 1; j >= 0; j--) {
            if (digits[j] > 0) {
                otherNoneZero = true;
                break;
            }
        }
        if (!otherNoneZero) { return; }

        digits[i] = 9;
        decrementDigit(i - 1);
    }
    frequencyChanged = true;
}

void FrequencySelect::moveCursorToDigit(int i) {
    double xpos, ypos;
    backend::getMouseScreenPos(xpos, ypos);
    double nxpos = (digitTopMaxs[i].x + digitTopMins[i].x) / 2.0;
    backend::setMouseScreenPos(nxpos, ypos);
}

void FrequencySelect::draw() {
    auto window = ImGui::GetCurrentWindow();
    auto io = ImGui::GetIO();
    widgetPos = ImGui::GetWindowContentRegionMin();
    ImVec2 cursorPos = ImGui::GetCursorPos();
    widgetPos.x += window->Pos.x + cursorPos.x;
    ImFont* unitFont = ImGui::GetFont();
    tipFont = unitFont;
    float unitFontSize = ImGui::GetFontSize();
    ImGui::PushFont(style::bigFont);
    ImVec2 digitSz = ImGui::CalcTextSize("0");
    widgetPos.y = window->Pos.y + cursorPos.y - ((digitSz.y / 2.0f) - ceilf(15 * style::uiScale) - 5);

    const int n = getNumberOfDigits();
    const int first = firstShownDigit();
    if (widgetPos.x != lastWidgetPos.x || widgetPos.y != lastWidgetPos.y || first != lastFirst) {
        lastWidgetPos = widgetPos;
        lastFirst = first;
        onPosChange();
    }

    ImU32 textColor = ImGui::GetColorU32(ImGuiCol_Text);
    ImU32 unitColor = ImGui::GetColorU32(ImGuiCol_Text, 0.7f);

    // unit after the Hz digits, in the normal font, on the baseline of the digits
    const char* unit = "MHz";
    ImVec2 unitSz = unitFont->CalcTextSizeA(unitFontSize, FLT_MAX, 0.0f, unit);
    float digitsEnd = digitBottomMaxs[n - 1].x;
    ImVec2 unitPos(digitsEnd + 0.35f * digitSz.x, widgetPos.y + digitSz.y - unitSz.y - 0.12f * digitSz.y);
    ImVec2 unitMax(unitPos.x + unitSz.x, unitPos.y + unitSz.y);
    float endX = unitMax.x;
    widgetW = endX - widgetPos.x;

    ImGui::ItemSize(ImRect(ImVec2(widgetPos.x, widgetPos.y), ImVec2(endX + 15, widgetPos.y + digitSz.y)));

    if (editing) {
        drawEditor();
    }
    else {
        // leading zeros of the MHz part are not drawn (their places stay clickable)
        bool lead = true;
        for (int i = first; i < n; i++) {
            if (digits[i] != 0 || i >= n - 7) { lead = false; }
            if (!lead) {
                snprintf(buf, sizeof buf, "%d", digits[i]);
                window->DrawList->AddText(digitTopMins[i], textColor, buf);
            }
            if (i == n - 7) {
                window->DrawList->AddText(ImVec2(digitTopMaxs[i].x, widgetPos.y), textColor, ".");
            }
        }
        window->DrawList->AddText(unitFont, unitFontSize, unitPos, unitColor, unit);
    }

    if (!editing && !gui::mainWindow.lockWaterfallControls && ImGui::GetTopMostPopupModal() == NULL) {
        ImVec2 mousePos = ImGui::GetMousePos();
        bool leftClick = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
        bool rightClick = ImGui::IsMouseClicked(ImGuiMouseButton_Right);
        int mw = io.MouseWheel;
        bool onDigit = false;
        bool hovered = false;
        bool overDigits = isInArea(mousePos, digitTopMins[first], digitBottomMaxs[n - 1]);

        // double click on the digits: text entry; the two clicks have already changed a
        // digit, so the frequency from before the first click is restored
        if (overDigits && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            if (frequency != clickStartFreq) {
                setFrequency(clickStartFreq);
                frequencyChanged = true;
            }
            openEditor();
            leftClick = false;
        }
        else if (overDigits && leftClick) {
            double t = ImGui::GetTime();
            if (t - lastClickT > io.MouseDoubleClickTime) { clickStartFreq = frequency; }
            lastClickT = t;
        }
        // click on the unit: text entry
        if (leftClick && isInArea(mousePos, unitPos, unitMax)) {
            openEditor();
            leftClick = false;
        }
        if (isInArea(mousePos, unitPos, unitMax)) {
            ImGui::PushFont(unitFont);
            ImGui::SetTooltip("%s", unitTip);
            ImGui::PopFont();
        }

        for (int i = first; i < n && !editing; i++) {
            onDigit = false;
            if (isInArea(mousePos, digitTopMins[i], digitTopMaxs[i])) {
                window->DrawList->AddRectFilled(digitTopMins[i], digitTopMaxs[i], IM_COL32(255, 0, 0, 75));
                if (leftClick) {
                    incrementDigit(i);
                }
                onDigit = true;
            }
            if (isInArea(mousePos, digitBottomMins[i], digitBottomMaxs[i])) {
                window->DrawList->AddRectFilled(digitBottomMins[i], digitBottomMaxs[i], IM_COL32(0, 0, 255, 75));
                if (leftClick) {
                    decrementDigit(i);
                }
                onDigit = true;
            }
            if (onDigit) {
                hovered = true;
                if (rightClick || (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Enter) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter))) {
                    for (int j = i; j < n; j++) {
                        digits[j] = 0;
                    }

                    frequencyChanged = true;
                }
                if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) {
                    incrementDigit(i);
                }
                if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) {
                    decrementDigit(i);
                }
                if ((ImGui::IsKeyPressed(ImGuiKey_LeftArrow) || ImGui::IsKeyPressed(ImGuiKey_Backspace)) && i > first) {
                    moveCursorToDigit(i - 1);
                }
                if (ImGui::IsKeyPressed(ImGuiKey_RightArrow) && i < n - 1) {
                    moveCursorToDigit(i + 1);
                }

                auto chars = io.InputQueueCharacters;

                // For each keyboard characters, type it
                for (int j = 0; j < chars.Size && i + j < n; j++) {
                    if (chars[j] >= '0' && chars[j] <= '9') {
                        digits[i + j] = chars[j] - '0';
                        if ((i + j) < n - 1) { moveCursorToDigit(i + j + 1); }
                        frequencyChanged = true;
                    }
                }

                if (mw != 0) {
                    int count = abs(mw);
                    for (int j = 0; j < count; j++) {
                        mw > 0 ? incrementDigit(i) : decrementDigit(i);
                    }
                }
            }
        }
        digitHovered = hovered;

        // key F anywhere (no text field active, no modifier): text entry
        if (!editing && !hovered && io.KeyMods == 0 && !io.WantTextInput && !ImGui::IsAnyItemActive() && ImGui::IsKeyPressed(ImGuiKey_F, false)) {
            openEditor();
        }

        if (!editing && isInArea(mousePos, digitTopMins[first], unitMax)) {
            bool shortcutKey = io.ConfigMacOSXBehaviors ? (io.KeyMods == ImGuiKeyModFlags_Super) : (io.KeyMods == ImGuiKeyModFlags_Ctrl);
            bool ctrlOnly = (io.KeyMods == ImGuiKeyModFlags_Ctrl);
            bool shiftOnly = (io.KeyMods == ImGuiKeyModFlags_Shift);
            bool copy  = ((shortcutKey && ImGui::IsKeyPressed(ImGuiKey_C)) || (ctrlOnly  && ImGui::IsKeyPressed(ImGuiKey_Insert)));
            bool paste = ((shortcutKey && ImGui::IsKeyPressed(ImGuiKey_V)) || (shiftOnly && ImGui::IsKeyPressed(ImGuiKey_Insert)));
            if (copy) {
                // Convert the freqency to a string
                std::string freqStr = hrfreq::toString(frequency);

                // Write it to the clipboard
                ImGui::SetClipboardText(freqStr.c_str());
            }
            if (paste) {
                // Attempt to parse the clipboard as a number
                const char* clip = ImGui::GetClipboardText();

                // If the clipboard is not empty, attempt to parse it
                if (clip) {
                    double newFreq;
                    if (hrfreq::fromString(clip, newFreq)) {
                        setFrequency(abs(newFreq));
                        frequencyChanged = true;
                    }
                }
            }
        }
    }
    else {
        digitHovered = false;
    }

    uint64_t freq = 0;
    for (int i = 0; i < n; i++) {
        freq += digits[i] * pow(10, (n - 1) - i);
    }

    uint64_t orig = freq;
    freq = std::clamp<uint64_t>(freq, minFreq, maxFreq);
    if (freq != orig && limitFreq) {
        setFrequency(freq);
    }
    else {
        frequency = orig;
    }

    ImGui::PopFont();

    ImGui::SetCursorPosX(endX + (17.0f * style::uiScale));
}

void FrequencySelect::openEditor() {
    editing = true;
    editFocus = true;
    editError = false;
    editWasActive = false;
    // current frequency in MHz, trailing zeros of the fraction removed
    snprintf(editBuf, sizeof editBuf, "%.6f", (double)frequency / 1e6);
    char* e = editBuf + strlen(editBuf) - 1;
    while (e > editBuf && *e == '0') { *e-- = 0; }
    if (*e == '.') { *e = 0; }
}

bool FrequencySelect::parseEntry(const char* txt, double& hz) {
    std::string t;
    for (const char* c = txt; *c; c++) {
        if (*c == ' ' || *c == '\t' || *c == '_' || *c == '\'') { continue; }
        t += (*c == ',') ? '.' : (char)tolower((unsigned char)*c);
    }
    if (t.empty()) { return false; }
    char* end = nullptr;
    double v = strtod(t.c_str(), &end);
    if (end == t.c_str() || !std::isfinite(v) || v <= 0.0) { return false; }
    std::string u(end);
    double mult;
    if (u.empty() || u == "m" || u == "mhz") { mult = 1e6; }
    else if (u == "k" || u == "khz") { mult = 1e3; }
    else if (u == "g" || u == "ghz") { mult = 1e9; }
    else if (u == "hz") { mult = 1.0; }
    else { return false; }
    hz = std::round(v * mult);
    return true;
}

void FrequencySelect::drawEditor() {
    ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(widgetPos.x, widgetPos.y));
    ImGui::SetNextItemWidth(widgetW);
    if (editFocus) { ImGui::SetKeyboardFocusHere(); }
    if (editError) {
        ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(230, 60, 60, 255));
        ImGui::PushStyleColor(ImGuiCol_Border, IM_COL32(230, 60, 60, 255));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 2.0f);
    }
    bool enter = ImGui::InputText("##_freq_select_entry_", editBuf, sizeof editBuf,
                                  ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll | ImGuiInputTextFlags_CharsNoBlank);
    if (editError) {
        ImGui::PopStyleVar();
        ImGui::PopStyleColor(2);
    }
    if (ImGui::IsItemEdited()) { editError = false; }
    if (ImGui::IsItemHovered()) {
        ImGui::PushFont(tipFont);
        ImGui::SetTooltip("%s", entryTip);
        ImGui::PopFont();
    }
    bool active = ImGui::IsItemActive();
    if (active) { editWasActive = true; }
    if (editFocus) {
        editFocus = false;
    }
    if (enter) {
        double hz;
        int n = getNumberOfDigits();
        double maxAll = std::pow(10.0, n) - 1.0;
        bool ok = parseEntry(editBuf, hz) && hz <= maxAll && (!limitFreq || (hz >= (double)minFreq && hz <= (double)maxFreq));
        if (ok) {
            setFrequency((int64_t)hz);
            frequencyChanged = true;
            editing = false;
        }
        else {
            editError = true;
            editFocus = true;
            editWasActive = false;
        }
    }
    else if ((editWasActive && !active && !editFocus) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        // Esc or a click elsewhere: cancel
        editing = false;
        editError = false;
    }
    ImGui::SetCursorScreenPos(keep);
}

void FrequencySelect::setFrequency(int64_t freq) {
    if (freq != frequency) {
        gui::vfoFrequencyChanged.emit({(float)freq});
    }

    freq = std::max<int64_t>(0, freq);
    int i = getNumberOfDigits() - 1;
    for (uint64_t f = freq; i >= 0; i--) {
        digits[i] = f % 10;
        f -= digits[i];
        f /= 10;
    }
    frequency = freq;

}