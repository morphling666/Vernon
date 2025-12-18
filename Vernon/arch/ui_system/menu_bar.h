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
    PopupMenu() = default;

    bool begin() override;
    void end() override;

protected:
    bool is_open_{false};
};

class Menu : public PopupMenu {
public:
    Menu(std::string name);
    bool begin() override;
    void end() override;

protected:
    std::string name_;
};

class MenuBar : public UIElement {
public:
    MenuBar() = default;
    bool begin() override;
    void end() override;

private:
    bool is_open_{false};
};

} // namespace vernon

#endif