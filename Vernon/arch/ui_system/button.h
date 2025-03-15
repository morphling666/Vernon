#ifndef BUTTON_H
#define BUTTON_H

#include "ui_element.h"

namespace vernon {

class Button : public UIElement {
public:
    Button();
    Button(const std::string &label);
    void pushStyleSheet() override;
    void popStyleSheet() override;
    void begin() override;

protected:
    std::string _label;
};

} // namespace vernon

#endif