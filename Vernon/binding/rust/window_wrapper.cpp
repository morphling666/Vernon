#include "window_wrapper.h"
#include "arch/ui_system/button.h"
#include "arch/ui_system/window.h"
#include "button_wrapper.h"
#include "common.h"

namespace Vernon {

class WindowWrapper::WindowImpl {
public:
    WindowImpl(const std::string &name) { window = std::make_shared<Window>(name); }
    std::shared_ptr<Window> window;
};

WindowWrapper::WindowWrapper(const std::string &name) : _impl(std::make_unique<WindowWrapper::WindowImpl>(name)) {}

std::int32_t WindowWrapper::build_child_element(const std::shared_ptr<ButtonWrapper> &button) const {
    return _impl->window->buildChildElement(button->ptr());
}

std::shared_ptr<Window> &WindowWrapper::ptr() { return _impl->window; }

std::shared_ptr<WindowWrapper> new_window(rust::Str name) {
    return std::make_shared<WindowWrapper>(rustStr2stdString(name));
}

} // namespace Vernon