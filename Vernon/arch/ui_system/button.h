#ifndef BUTTON_H
#define BUTTON_H

#include "ui_element.h"

namespace vernon {

class Button : public UIElement {
public:
    Button() = default;
    Button(std::string label);
    void pushStyleSheet() override;
    void popStyleSheet() override;
    bool begin() override;

private:
    std::string label_;
};

} // namespace vernon

#endif