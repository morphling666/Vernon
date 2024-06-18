#ifndef WIDGET_H
#define WIDGET_H

#include "ui_element.h"

namespace Vernon {

class Widget : public UIElement {
public:
    Widget(const std::string &name);
    UIElementHandle buildChildElement(const std::shared_ptr<UIElement> &element);
    template <typename T, typename... Args> std::shared_ptr<T> addChildElement(Args &&...args) {
        std::shared_ptr<T> elem = std::make_shared<T>(std::forward<Args>(args)...);
        buildChildElement(elem);
        return elem;
    }
    void begin() override;
    void update();
    void end() override;
    void closeChildren();

protected:
    std::string _name;
};

} // namespace Vernon

#endif