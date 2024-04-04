#ifndef WINDOW_WRAPPER_H
#define WINDOW_WRAPPER_H

#include "rust/cxx.h"

#include <memory>

namespace Vernon {

class Window;
class ButtonWrapper;

class WindowWrapper {
public:
    WindowWrapper(const std::string &name);
    std::int32_t build_child_element(const std::shared_ptr<ButtonWrapper> &button) const;
    std::shared_ptr<Window> &ptr();

private:
    class WindowImpl;
    std::unique_ptr<WindowImpl> _impl;
};

std::shared_ptr<WindowWrapper> new_window(rust::Str name);

} // namespace Vernon

#endif