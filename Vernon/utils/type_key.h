#ifndef VERNON_UTILS_TYPE_KEY_H
#define VERNON_UTILS_TYPE_KEY_H

#include "utils/types.h"

#include <cstring>
#include <functional>
#include <string_view>
#include <typeinfo>

namespace vernon::utils {

/// A type as a map key that agrees across binaries. It is of the type's name: `type_info` identity and `hash_code` do
/// not agree on Apple ARM64 when one binary is built with hidden visibility (the Python module), whose RTTI is then
/// unique to it, and `hash_code` hashes the name on every call on MSVC, so each binary computes the key once per type.
struct TypeKey {
    const char *name;
    usize hash;

    bool operator==(const TypeKey &other) const {
        return hash == other.hash && (name == other.name || std::strcmp(name, other.name) == 0);
    }
    bool operator!=(const TypeKey &other) const { return !(*this == other); }
};

struct TypeKeyHash {
    usize operator()(const TypeKey &key) const noexcept { return key.hash; }
};

template <typename T> const TypeKey &typeKey() {
    static const TypeKey key{typeid(T).name(), std::hash<std::string_view>{}(typeid(T).name())};
    return key;
}

} // namespace vernon::utils

#endif
