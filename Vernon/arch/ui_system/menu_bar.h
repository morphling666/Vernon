#ifndef MENU_BAR_H
#define MENU_BAR_H

#include "ui_element.h"

namespace vernon {

class MenuItem : public UIElement {
public:
    MenuItem(std::string name, std::string short_cut = "", bool selected = false, bool enable = true);
    bool begin() override;

protected:
    std::string name_;
    std::string short_cut_;
    bool selected_{false};
    bool enable_{true};
};

class PopupMenu : public UIElement {
public:
    PopupMenu();
    template <typename... Args> MenuItem *addItem(Args &&...args) {
        auto &item = items_.emplace_back(std::make_unique<MenuItem>(std::forward<Args>(args)...));
        return item.get();
    }
    bool begin() override;

protected:
    std::vector<std::unique_ptr<MenuItem>> items_;
};

class Menu : public PopupMenu {
public:
    Menu(std::string name);
    bool begin() override;

protected:
    std::string name_;
};

class MenuBar : public UIElement {
public:
    MenuBar();
    template <typename... Args> Menu *addMenu(Args &&...args) {
        auto &menu = menus_.emplace_back(std::make_unique<Menu>(std::forward<Args>(args)...));
        return menu.get();
    }
    bool begin() override;

protected:
    // menus are managed by menu bar
    std::vector<std::unique_ptr<Menu>> menus_;
};

} // namespace vernon

#endif