#ifndef VERNON_TYPE_TRAIT_H
#define VERNON_TYPE_TRAIT_H

#include <iterator>
#include <tuple>
#include <type_traits>

namespace vernon {

// Helper template to check if T is one of Ts
template <typename T, typename... Ts> struct is_any_same;

// Base case: If Ts is empty, T is not one of them
template <typename T> struct is_any_same<T> : std::false_type {};

// Recursive case: Check the first type, then check the rest
template <typename T, typename U, typename... Ts>
struct is_any_same<T, U, Ts...> : std::conditional_t<std::is_same<T, U>::value, // If T is same as U
                                                     std::true_type,            // Yes, it's one of them
                                                     is_any_same<T, Ts...>      // Check the rest of Ts
                                                     > {};

// Helper function to simplify usage
template <typename T, typename... Ts> constexpr bool is_any_same_v = is_any_same<T, Ts...>::value;

template <typename IterTy>
constexpr bool is_random_access_iter =
    std::is_same_v<typename std::iterator_traits<IterTy>::iterator_category, std::random_access_iterator_tag>;

template <typename... Ts> struct TypeCatagory {
    using type = std::tuple<Ts...>;
};

} // namespace vernon

#endif