#ifndef MENU_BAR_H
#define MENU_BAR_H

#include "ui_element.h"

namespace Vernon {

class MenuItem : public UIElement {
public:
    MenuItem(const std::string &name, const std::string &short_cut = "", bool selected = true);
    void begin() override;
};

class MenuBar : public UIElement {
public:
    MenuBar();
    void begin() override;
};

} // namespace Vernon

#endif