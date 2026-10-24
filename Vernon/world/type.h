#ifndef VERNON_WORLD_TYPE_H
#define VERNON_WORLD_TYPE_H

#include "utils/types.h"

#include <string>
#include <type_traits>
#include <typeinfo>
#include <unordered_map>

namespace vernon::world {

namespace detail {

template <typename T, typename = void> struct HasTypeName : std::false_type {};
template <typename T> struct HasTypeName<T, std::void_t<decltype(T::type_name)>> : std::true_type {};

template <typename T, typename = void> struct IsDerived : std::false_type {};
template <typename T> struct IsDerived<T, std::void_t<decltype(T::derived)>> : std::bool_constant<T::derived> {};

/// A type as a map key. `type_info::hash_code` hashes the type's name on every call on MSVC, so each binary computes
/// it once per type; being of the name, it agrees across binaries, as does `type_info` equality.
struct TypeKey {
    const std::type_info *info;
    usize hash;

    bool operator==(const TypeKey &other) const { return hash == other.hash && *info == *other.info; }
};

struct TypeKeyHash {
    usize operator()(const TypeKey &key) const noexcept { return key.hash; }
};

template <typename T> const TypeKey &typeKey() {
    static const TypeKey key{&typeid(T), typeid(T).hash_code()};
    return key;
}

template <typename V> using TypeMap = std::unordered_map<TypeKey, V, TypeKeyHash>;

} // namespace detail

/// A derived component, with `static constexpr bool derived = true`, is kept by the one derivation deriving it
/// (world/derivation.h) and is read-only to everything else.
template <typename T> inline constexpr bool is_derived_v = detail::IsDerived<T>::value;

template <typename T> std::string typeName() {
    if constexpr (detail::HasTypeName<T>::value) {
        return std::string(T::type_name);
    } else {
        return typeid(T).name();
    }
}

} // namespace vernon::world

#endif
