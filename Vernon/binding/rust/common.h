#pragma once
#ifndef RUST_COMMON_H
#define RUST_COMMON_H

#include "rust/cxx.h"
#include <string>

namespace Vernon {

inline std::string rustStr2stdString(const rust::Str &str) {
    std::string std_string;
    for (auto it = str.begin(); it != str.end(); ++it) {
        std_string.push_back(*it);
    }
    return std_string;
}

} // namespace Vernon

#endif