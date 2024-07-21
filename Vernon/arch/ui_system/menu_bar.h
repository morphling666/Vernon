#ifndef MENU_BAR_H
#define MENU_BAR_H

#include "ui_element.h"

namespace Vernon {

class MenuItem : public UIElement {
public:
    MenuItem(const std::string &name, const std::string &short_cut = "", bool selected = false, bool enable = true);
    void begin() override;

protected:
    std::string _name;
    std::string short_cut;
    bool _selected;
    bool _enable;
};

class PopupMenu : public UIElement {
public:
    PopupMenu();
    template <typename... Args> std::shared_ptr<MenuItem> addItem(Args &&...args) {
        items.emplace_back(std::make_shared<MenuItem>(std::forward<Args>(args)...));
        return items.back();
    }
    void begin() override;

protected:
    std::vector<std::shared_ptr<MenuItem>> items;
};

class Menu : public PopupMenu {
public:
    Menu(const std::string &name);
    void begin() override;

protected:
    std::string _name;
};

class MenuBar : public UIElement {
public:
    MenuBar();
    template <typename... Args> std::shared_ptr<Menu> addMenu(Args &&...args) {
        menus.emplace_back(std::make_shared<Menu>(std::forward<Args>(args)...));
        return menus.back();
    }
    void begin() override;

protected:
    std::vector<std::shared_ptr<Menu>> menus;
};

} // namespace Vernon

#endif