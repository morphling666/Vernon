#include "menu_bar.h"
#include "device_input.h"
#include "imgui.h"

namespace vernon {

MenuItem::MenuItem(std::string name, std::string short_cut, bool selected, bool enable)
    : name_(std::move(name)), short_cut_(std::move(short_cut)), selected_(selected), enable_(enable) {}

bool MenuItem::begin() {
    // only display item when parent open
    if (ImGui::MenuItem(name_.c_str(), short_cut_.c_str(), selected_, enable_)) {
        // save urdf file
        publish<TriggerEvent>(TriggerEvent());
    }
    return true;
}

bool PopupMenu::begin() {
    // <-- This is using IsItemHovered()
    is_open_ = ImGui::BeginPopupContextWindow();
    return is_open_;
}

void PopupMenu::end() {
    if (is_open_) {
        ImGui::EndPopup();
    }
}

Menu::Menu(std::string name) : name_(std::move(name)) {}

bool Menu::begin() {
    is_open_ = ImGui::BeginMenu(name_.c_str());
    return is_open_;
}

void Menu::end() {
    if (is_open_) {
        ImGui::EndMenu();
    }
}

bool MenuBar::begin() {
    is_open_ = ImGui::BeginMenuBar();
    return is_open_;
}

void MenuBar::end() {
    if (is_open_) {
        ImGui::EndMenuBar();
    }
}

} // namespace vernon
