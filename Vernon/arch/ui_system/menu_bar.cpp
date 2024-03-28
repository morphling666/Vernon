#include "menu_bar.h"
#include "imgui.h"

namespace Vernon {

MenuItem::MenuItem(const std::string &name, const std::string &short_cut, bool selected) : UIElement() {}

void MenuItem::begin() {}

MenuBar::MenuBar() : UIElement() {}

void MenuBar::begin() {
    if (ImGui::BeginMenuBar()) {
        if (ImGui::BeginMenu("File")) {
            if (ImGui::MenuItem("Open", "Ctrl+O")) {
                // open urdf file
            }
            if (ImGui::MenuItem("Save", "Ctrl+S")) {
                // save urdf file
            }
            if (ImGui::MenuItem("Save as")) {
                // save as urdf/sdf file
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Edit")) {
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("View")) {
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Help")) {
            if (ImGui::MenuItem("Version")) {
                // open urdf file
            }
            ImGui::EndMenu();
        }
        ImGui::EndMenuBar();
    }
}

} // namespace Vernon