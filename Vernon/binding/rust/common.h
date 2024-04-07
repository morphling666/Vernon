#pragma once
#ifndef RUST_COMMON_H
#define RUST_COMMON_H

#include "rust/cxx.h"
#include <string>
#include <functional>

namespace Vernon {

inline std::string rustStr2stdString(const rust::Str &str) { return std::string(str.begin(), str.end()); }

struct AnyWrapperImpl {
    ~AnyWrapperImpl() { dtor(); }
    void *ptr;
    size_t type_hash;
    std::function<void()> dtor;
};

} // namespace Vernon

#endif