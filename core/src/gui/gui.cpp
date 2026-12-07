#include <gui/gui.h>

namespace gui {
    MainWindow pmainWindow;
    MainWindow &mainWindow = pmainWindow;
    ImGui::WaterFall waterfall;
    FrequencySelect freqSelect;
    ThemeManager themeManager;
    Menu menu;
};