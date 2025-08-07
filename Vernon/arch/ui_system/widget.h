#ifndef WIDGET_H
#define WIDGET_H

#include "ui_element.h"

namespace vernon {

class Widget : public UIElement {
public:
    Widget(std::string name);
    const std::string &name() const { return name_; }
    void addChild(UIElement *elem);
    void begin() override;
    void update();
    void end() override;
    void closeChildren();

protected:
    std::string name_;
};

} // namespace vernon

#endif