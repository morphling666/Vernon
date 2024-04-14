#ifndef WIDGET_H
#define WIDGET_H

#include "ui_element.h"

namespace Vernon {

class Widget : public UIElement {
public:
    Widget(const std::string &name);
    UIElementHandle buildChildElement(const std::shared_ptr<UIElement> &element);
    void begin() override;
    void end() override;
    void close() override;
    void closeChildren();

protected:
    std::string _name;
};

} // namespace Vernon

#endif