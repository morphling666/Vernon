#pragma once
#ifndef RUST_BUTOON_WRAPPER_H
#define RUST_BUTOON_WRAPPER_H

#include "rust/cxx.h"

#include <memory>

namespace Vernon {

class Button;

class ButtonWrapper {
public:
    ButtonWrapper(const std::string &name);
    std::shared_ptr<Button> ptr();

private:
    class ButtonImpl;
    std::unique_ptr<ButtonImpl> _impl;
};

std::shared_ptr<ButtonWrapper> new_button(rust::Str name);

} // namespace Vernon

#endif