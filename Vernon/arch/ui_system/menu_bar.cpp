#include "menu_bar.h"
#include "device_input.h"
#include "imgui.h"

namespace vernon {

MenuItem::MenuItem(const std::string &name, const std::string &short_cut, bool selected, bool enable)
    : UIElement(), _name(name), short_cut(short_cut), _selected(selected), _enable(enable) {}

void MenuItem::begin() {
    if (ImGui::MenuItem(_name.c_str(), short_cut.c_str(), _selected, _enable)) {
        // save urdf file
        emit<TriggerEvent>(TriggerEvent());
    }
}

PopupMenu::PopupMenu() : UIElement() {}

void PopupMenu::begin() {
    // <-- This is using IsItemHovered()
    if (ImGui::BeginPopupContextWindow()) {
        for (auto &item : items) {
            item->begin();
        }
        ImGui::EndPopup();
    }
}

Menu::Menu(const std::string &name) : PopupMenu(), _name(name) {}

void Menu::begin() {
    if (ImGui::BeginMenu(_name.c_str())) {
        for (auto &item : items) {
            item->begin();
        }
        ImGui::EndMenu();
    }
}

MenuBar::MenuBar() : UIElement() {}

void MenuBar::begin() {
    if (ImGui::BeginMenuBar()) {
        for (auto &menu : menus) {
            menu->begin();
        }
        ImGui::EndMenuBar();
    }
}

} // namespace vernon