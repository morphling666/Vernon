#include "button_wrapper.h"
#include "arch/ui_system/button.h"
#include "common.h"

namespace Vernon {

class ButtonWrapper::ButtonImpl {
public:
    ButtonImpl(const std::string &name) { button = std::make_shared<Button>(name); }
    std::shared_ptr<Button> button;
};

ButtonWrapper::ButtonWrapper(const std::string &name) : _impl(std::make_unique<ButtonWrapper::ButtonImpl>(name)) {}

std::shared_ptr<Button> ButtonWrapper::ptr() { return _impl->button; }

std::shared_ptr<ButtonWrapper> new_button(rust::Str name) {
    return std::make_shared<ButtonWrapper>(rustStr2stdString(name));
}

} // namespace Vernon