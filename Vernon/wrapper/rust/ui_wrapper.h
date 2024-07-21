#pragma once
#ifndef RUST_UI_WRAPPER_H
#define RUST_UI_WRAPPER_H

#include "rust/cxx.h"

#include <memory>

namespace Vernon {

class UIElementWrapper;
struct App;
class ApplicationWrapper {
public:
    ApplicationWrapper(const std::string &name);
    void add_ui_system(const App &app, rust::Fn<void(const App &)> ui_loader) const;
    void reload_toggle() const;
    std::int32_t build_window(const std::unique_ptr<UIElementWrapper> &window, int dock_id) const;
    std::int32_t build_dock_space() const;
    void close(std::int32_t handle) const;
    void run() const;

private:
    class AppImpl;
    std::shared_ptr<AppImpl> _impl;
};

std::unique_ptr<ApplicationWrapper> new_application(rust::Str name);

} // namespace Vernon

#endif