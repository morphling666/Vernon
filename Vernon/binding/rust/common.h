#pragma once
#ifndef RUST_COMMON_H
#define RUST_COMMON_H

#include "rust/cxx.h"
#include <string>

namespace Vernon {

inline std::string rustStr2stdString(const rust::Str &str) { return std::string(str.begin(), str.end()); }

} // namespace Vernon

#endif