#pragma once
#ifndef RUST_COMMON_H
#define RUST_COMMON_H

#include "rust/cxx.h"
#include <functional>
#include <memory>
#include <string>

namespace vernon {

inline std::string rustStr2stdString(const rust::Str &str) { return std::string(str.begin(), str.end()); }

template <typename T> inline std::vector<T> rustSlice2stdVector(const rust::Slice<const T> &slice) {
    return std::vector<T>(slice.begin(), slice.end());
}

class AnyWrapperImpl {
public:
    template <typename T> void init(T *obj) {
        ptr = obj;
        type_hash = typeid(T).hash_code();
        dtor = [obj]() { delete obj; };
    }
    template <typename T> T *cast() const {
        if (typeid(T).hash_code() == type_hash) {
            return reinterpret_cast<T *>(ptr);
        }
        return nullptr;
    }
    ~AnyWrapperImpl() { dtor(); }

private:
    void *ptr;
    size_t type_hash;
    std::function<void()> dtor;
};

} // namespace vernon

#endif