#include <gui/menus/module_manager.h>
#include <imgui.h>
#include <core.h>
#include <string.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <gui/menus/source.h>
#include <gui/dialogs/dialog_box.h>

namespace module_manager_menu {
    char modName[1024];
    std::vector<std::string> modTypes;
    std::string toBeRemoved;
    std::string modTypesTxt;
    std::string errorMessage;
    int modTypeId;
    bool confirmOpened = false;
    bool errorOpen = false;

    void init() {
        modName[0] = 0;

        modTypes.clear();
        modTypesTxt = "";
        for (auto& [name, mod] : core::moduleManager.modules) {
            modTypes.push_back(name);
            modTypesTxt += name;
            modTypesTxt += '\0';
        }
        modTypeId = 0;
    }

    void draw(void* ctx) {
        bool modified = false;

        // AIA: table in the analyzer style: name, type, switch, delete key; the "Menu"
        // column only while the menu bar is in use (not with the analyzer view)
        const bool menuCol = !gui::mainWindow.menuDisabled;
        const float delW = ImGui::CalcTextSize("x").x + 2.0f * ImGui::GetStyle().FramePadding.x + 4.0f * style::uiScale;
        bool hidChanged = false;
        const int nCols = menuCol ? 5 : 4;
        ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(6.0f * style::uiScale, 3.0f * style::uiScale));
        if (ImGui::BeginTable("Module Manager Table", nCols, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                              ImVec2(0, (std::min)(260.0f * style::uiScale, (core::moduleManager.instances.size() + 1.0f) * (ImGui::GetFrameHeight() + 6.0f * style::uiScale) + 4.0f * style::uiScale)))) {
            ImGui::TableSetupColumn("Instance");
            ImGui::TableSetupColumn("Module");
            if (menuCol) { ImGui::TableSetupColumn("Menu", ImGuiTableColumnFlags_WidthFixed); }
            ImGui::TableSetupColumn("Running", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, delW);
            ImGui::TableSetupScrollFreeze(nCols, 1);
            ImGui::TableHeadersRow();

            for (auto& [name, inst] : core::moduleManager.instances) {
                ImGui::TableNextRow();
                int c = 0;
                ImGui::TableSetColumnIndex(c++);
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted(name.c_str());

                ImGui::TableSetColumnIndex(c++);
                ImGui::AlignTextToFramePadding();
                ImGui::TextDisabled("%s", inst.module.info->name);

                // shown in the menu bar on the left
                if (menuCol) {
                    ImGui::TableSetColumnIndex(c++);
                    bool shown = !gui::menu.isHidden(name);
                    if (ImGui::Checkbox(("##module_mgr_menu_" + name).c_str(), &shown)) {
                        if (shown) { gui::menu.hidden.erase(name); }
                        else { gui::menu.hidden.insert(name); }
                        hidChanged = true;
                    }
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Show this module in the menu bar"); }
                }

                // enabled (running)
                ImGui::TableSetColumnIndex(c++);
                {
                    bool en = inst.instance->isEnabled();
                    if (ImGui::Checkbox(("##module_mgr_on_" + name).c_str(), &en)) {
                        en ? inst.instance->enable() : inst.instance->disable();
                        modified = true;
                    }
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Module running"); }
                }

                ImGui::TableSetColumnIndex(c++);
                if (ImGui::Button(("x##module_mgr_" + name).c_str(), ImVec2(-1.0f, 0.0f))) {
                    toBeRemoved = name;
                    confirmOpened = true;
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Delete this instance"); }
            }
            ImGui::EndTable();
        }
        ImGui::PopStyleVar();

        if (ImGui::GenericDialog("module_mgr_confirm_", confirmOpened, GENERIC_DIALOG_BUTTONS_YES_NO, []() {
                ImGui::Text("Deleting \"%s\". Are you sure?", toBeRemoved.c_str());
            }) == GENERIC_DIALOG_BUTTON_YES) {
            core::moduleManager.deleteInstance(toBeRemoved);
            modified = true;
        }

        ImGui::GenericDialog("module_mgr_error_", errorOpen, GENERIC_DIALOG_BUTTONS_OK, []() {
            ImGui::TextUnformatted(errorMessage.c_str());
        });

        // new instance: name, module, "Add" (rarely needed)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("New instance");
            ImGui::SameLine();
            const char* addTxt = "Add";
            float addW = ImGui::CalcTextSize(addTxt).x + 2.0f * ImGui::GetStyle().FramePadding.x;
            float sp = ImGui::GetStyle().ItemSpacing.x;
            float rest = ImGui::GetContentRegionAvail().x - addW - 2.0f * sp;
            ImGui::SetNextItemWidth(rest * 0.5f);
            ImGui::InputTextWithHint("##module_mod_name", "Name", modName, 1000);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(rest * 0.5f);
            ImGui::Combo("##module_mgr_type", &modTypeId, modTypesTxt.c_str());
            ImGui::SameLine();
            if (strlen(modName) == 0) { style::beginDisabled(); }
            if (ImGui::Button("Add##module_mgr_add_btn", ImVec2(addW, 0))) {
                if (!core::moduleManager.createInstance(modName, modTypes[modTypeId])) {
                    core::moduleManager.postInit(modName);
                    modified = true;
                }
                else {
                    errorMessage = "Could not create new instance of " + modTypes[modTypeId];
                    errorOpen = true;
                }
            }
            if (strlen(modName) == 0) { style::endDisabled(); }
        }

        // Built-in menus that can be hidden from the menu bar
        // AIA: no menu bar while a module shows all settings itself
        if (!gui::mainWindow.menuDisabled) { ImGui::TextUnformatted("Built-in menus in the menu bar:"); }
        if (!gui::mainWindow.menuDisabled) {
            static const char* builtins[] = { "VFO Color", "Debug", "Band Plan", "Display", "Theme" };
            for (int i = 0; i < (int)(sizeof(builtins) / sizeof(builtins[0])); i++) {
                bool shown = !gui::menu.isHidden(builtins[i]);
                if (i > 0) {
                    // same line only if the box still fits, else wrap
                    float w = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(builtins[i]).x;
                    float x = ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x;
                    if (x + w <= ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x) { ImGui::SameLine(); }
                }
                if (ImGui::Checkbox((std::string(builtins[i]) + "##module_mgr_show_" + std::to_string(i)).c_str(), &shown)) {
                    if (shown) { gui::menu.hidden.erase(builtins[i]); }
                    else { gui::menu.hidden.insert(builtins[i]); }
                    hidChanged = true;
                }
            }
        }
        if (!gui::mainWindow.menuDisabled) { ImGui::TextDisabled("Menu: shown in the menu bar on the left. Running: module switched on."); }

        // Sources offered in the 'Source' list: two columns of switches
        ImGui::Spacing();
        style::sectionBar("Sources in the source list", "Supported by this edition");
        {
            auto names = sourcemenu::allSourceNames();
            if (ImGui::BeginTable("##module_mgr_src_tbl", 2)) {
                for (size_t i = 0; i < names.size(); i++) {
                    ImGui::TableNextColumn();
                    bool shown = !sourcemenu::isSourceHidden(names[i]);
                    if (ImGui::Checkbox((names[i] + "##module_mgr_src_" + names[i]).c_str(), &shown)) {
                        sourcemenu::setSourceHidden(names[i], !shown);
                    }
                }
                ImGui::EndTable();
            }
            ImGui::TextDisabled("Off: the source is not offered in the list (the module stays installed).");
        }
        if (hidChanged) {
            core::configManager.acquire();
            json arr = json::array();
            for (auto& h : gui::menu.hidden) { arr.push_back(h); }
            core::configManager.conf["hiddenMenus"] = arr;
            core::configManager.release(true);
        }

        if (modified) {
            // Update enabled and disabled modules
            core::configManager.acquire();
            json instances;
            for (auto [_name, inst] : core::moduleManager.instances) {
                instances[_name]["module"] = inst.module.info->name;
                instances[_name]["enabled"] = inst.instance->isEnabled();
            }
            core::configManager.conf["moduleInstances"] = instances;
            core::configManager.release(true);
        }
    }
}
