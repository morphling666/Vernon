#include "menu_bar.h"
#include "device_input.h"
#include "imgui.h"

namespace vernon {

MenuItem::MenuItem(std::string name, std::string short_cut, bool selected, bool enable)
    : UIElement(), name_(std::move(name)), short_cut_(std::move(short_cut)), selected_(selected), enable_(enable) {}

bool MenuItem::begin() {
    // only display item when parent open
    if (ImGui::MenuItem(name_.c_str(), short_cut_.c_str(), selected_, enable_)) {
        // save urdf file
        emit<TriggerEvent>(TriggerEvent());
    }
    return true;
}

PopupMenu::PopupMenu() : UIElement() {}

bool PopupMenu::begin() {
    // <-- This is using IsItemHovered()
    if (ImGui::BeginPopupContextWindow()) {
        for (auto &item : items_) {
            item->begin();
        }
        ImGui::EndPopup();
    }
}

Menu::Menu(std::string name) : PopupMenu(), name_(std::move(name)) {}

bool Menu::begin() {
    if (ImGui::BeginMenu(name_.c_str())) {
        for (auto &item : items_) {
            item->begin();
        }
        ImGui::EndMenu();
    }
    return true;
}

MenuBar::MenuBar() : UIElement() {}

bool MenuBar::begin() {
    if (ImGui::BeginMenuBar()) {
        for (auto &menu : menus_) {
            menu->begin();
        }
        ImGui::EndMenuBar();
    }
    return true;
}

} // namespace vernon