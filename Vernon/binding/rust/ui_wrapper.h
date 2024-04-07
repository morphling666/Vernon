#pragma once
#ifndef RUST_UI_WRAPPER_H
#define RUST_UI_WRAPPER_H

#include "rust/cxx.h"

#include <memory>

namespace Vernon {

class UIElementWrapper;
class ApplicationWrapper {
public:
    ApplicationWrapper(const std::string &name);
    std::int32_t build_window(const std::shared_ptr<UIElementWrapper> &window, int dock_id) const;
    std::int32_t build_dock_space() const;
    void run() const;

private:
    class AppImpl;
    std::unique_ptr<AppImpl> _impl;
};

std::shared_ptr<ApplicationWrapper> new_application(rust::Str name);

} // namespace Vernon

#endif