#pragma once
#ifndef RUST_UI_WRAPPER_H
#define RUST_UI_WRAPPER_H
#include "rust/cxx.h"
#include <memory>

namespace Vernon {

class ApplicationWrapper {
public:
    ApplicationWrapper(const std::string &name);
    std::int32_t build_window(rust::Str name) const;
    void load_image(std::int32_t handle, rust::Str name) const;
    std::int32_t build_button(std::int32_t parent_handle, rust::Str name) const;
    void button_onclick(std::int32_t handle, rust::Fn<void()> callback) const;
    void run() const;

private:
    class impl;
    std::shared_ptr<impl> _impl;
};

std::unique_ptr<ApplicationWrapper> new_application(rust::Str name);

} // namespace Vernon

#endif