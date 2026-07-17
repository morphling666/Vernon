#ifndef VERNON_OPTION_HPP
#define VERNON_OPTION_HPP

#include "panic.hpp"

#include <functional>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace vernon {

inline constexpr std::nullopt_t none = std::nullopt;

template <typename T> class Option;

namespace detail {

template <typename T> struct IsOption : std::false_type {};
template <typename T> struct IsOption<Option<T>> : std::true_type {};
template <typename T> inline constexpr bool is_option_v = IsOption<std::decay_t<T>>::value;

} // namespace detail

/// \brief Rust-style optional value. References must be represented with std::reference_wrapper.
template <typename T> class [[nodiscard]] Option {
    static_assert(!std::is_reference_v<T>, "Option<T&> is unsupported; use Option<std::reference_wrapper<T>>");
    static_assert(!std::is_void_v<T>, "Option<void> is unsupported");

public:
    using value_type = T;

    constexpr Option() noexcept = default;
    constexpr Option(std::nullopt_t) noexcept : value_(none) {}
    constexpr Option(const T &value) : value_(value) {}
    constexpr Option(T &&value) : value_(std::move(value)) {}

    template <typename... Args>
    constexpr explicit Option(std::in_place_t, Args &&...args) : value_(std::in_place, std::forward<Args>(args)...) {}

    Option &operator=(std::nullopt_t) noexcept {
        value_ = none;
        return *this;
    }

    Option &operator=(const T &value) {
        value_ = value;
        return *this;
    }

    Option &operator=(T &&value) {
        value_ = std::move(value);
        return *this;
    }

    constexpr bool has_value() const noexcept { return value_.has_value(); }
    constexpr explicit operator bool() const noexcept { return has_value(); }

    constexpr T *operator->() { return value_.operator->(); }
    constexpr const T *operator->() const { return value_.operator->(); }
    constexpr T &operator*() & { return *value_; }
    constexpr const T &operator*() const & { return *value_; }
    constexpr T &&operator*() && { return *std::move(value_); }
    constexpr const T &&operator*() const && { return *std::move(value_); }

    constexpr T &value() & { return value_.value(); }
    constexpr const T &value() const & { return value_.value(); }
    constexpr T &&value() && { return std::move(value_).value(); }
    constexpr const T &&value() const && { return std::move(value_).value(); }

    template <typename U> constexpr T value_or(U &&default_value) const & {
        return value_.value_or(std::forward<U>(default_value));
    }

    template <typename U> constexpr T value_or(U &&default_value) && {
        return std::move(value_).value_or(std::forward<U>(default_value));
    }

    void reset() noexcept { value_.reset(); }

    template <typename... Args> T &emplace(Args &&...args) { return value_.emplace(std::forward<Args>(args)...); }

    /// \brief Rust map: f(T) -> U, Some(T) -> Some(U), None -> None.
    template <typename F> [[nodiscard]] auto map(F &&function) & {
        using Raw = std::invoke_result_t<F, T &>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Option::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (has_value()) {
            return Option<U>(std::invoke(std::forward<F>(function), value()));
        }
        return Option<U>(none);
    }

    template <typename F> [[nodiscard]] auto map(F &&function) const & {
        using Raw = std::invoke_result_t<F, const T &>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Option::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (has_value()) {
            return Option<U>(std::invoke(std::forward<F>(function), value()));
        }
        return Option<U>(none);
    }

    template <typename F> [[nodiscard]] auto map(F &&function) && {
        using Raw = std::invoke_result_t<F, T &&>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Option::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (has_value()) {
            return Option<U>(std::invoke(std::forward<F>(function), std::move(*this).value()));
        }
        return Option<U>(none);
    }

    /// \brief Rust and_then: f(T) -> Option<U>, Some(T) -> f(T), None -> None.
    template <typename F> [[nodiscard]] auto and_then(F &&function) & {
        using Return = std::decay_t<std::invoke_result_t<F, T &>>;
        static_assert(detail::is_option_v<Return>, "Option::and_then callable must return Option<U>");
        if (has_value()) {
            return std::invoke(std::forward<F>(function), value());
        }
        return Return(none);
    }

    template <typename F> [[nodiscard]] auto and_then(F &&function) const & {
        using Return = std::decay_t<std::invoke_result_t<F, const T &>>;
        static_assert(detail::is_option_v<Return>, "Option::and_then callable must return Option<U>");
        if (has_value()) {
            return std::invoke(std::forward<F>(function), value());
        }
        return Return(none);
    }

    template <typename F> [[nodiscard]] auto and_then(F &&function) && {
        using Return = std::decay_t<std::invoke_result_t<F, T &&>>;
        static_assert(detail::is_option_v<Return>, "Option::and_then callable must return Option<U>");
        if (has_value()) {
            return std::invoke(std::forward<F>(function), std::move(*this).value());
        }
        return Return(none);
    }

    /// \brief Rust or_else: f() -> Option<T>, Some remains unchanged, None -> f().
    template <typename F> [[nodiscard]] Option or_else(F &&function) & {
        using Return = std::decay_t<std::invoke_result_t<F>>;
        static_assert(std::is_same_v<Return, Option>, "Option::or_else callable must return Option<T>");
        if (has_value()) {
            return Option(value());
        }
        return std::invoke(std::forward<F>(function));
    }

    template <typename F> [[nodiscard]] Option or_else(F &&function) const & {
        using Return = std::decay_t<std::invoke_result_t<F>>;
        static_assert(std::is_same_v<Return, Option>, "Option::or_else callable must return Option<T>");
        if (has_value()) {
            return Option(value());
        }
        return std::invoke(std::forward<F>(function));
    }

    template <typename F> [[nodiscard]] Option or_else(F &&function) && {
        using Return = std::decay_t<std::invoke_result_t<F>>;
        static_assert(std::is_same_v<Return, Option>, "Option::or_else callable must return Option<T>");
        if (has_value()) {
            return Option(std::move(*this).value());
        }
        return std::invoke(std::forward<F>(function));
    }

    T &unwrap() & {
        if (!has_value()) {
            utils::raw_panic("Option is None");
        }
        return value();
    }

    const T &unwrap() const & {
        if (!has_value()) {
            utils::raw_panic("Option is None");
        }
        return value();
    }

    T unwrap() && {
        if (!has_value()) {
            utils::raw_panic("Option is None");
        }
        return std::move(*this).value();
    }

    template <typename... Args> T &expect(const std::string &err_msg, Args &&...) & {
        if (!has_value()) {
            utils::raw_panic(err_msg);
        }
        return value();
    }

    template <typename... Args> const T &expect(const std::string &err_msg, Args &&...) const & {
        if (!has_value()) {
            utils::raw_panic(err_msg);
        }
        return value();
    }

    template <typename... Args> T expect(const std::string &err_msg, Args &&...) && {
        if (!has_value()) {
            utils::raw_panic(err_msg);
        }
        return std::move(*this).value();
    }

private:
    std::optional<T> value_;
};

template <typename T> using OptionRef = Option<std::reference_wrapper<T>>;
template <typename T> using ConstOptionRef = Option<std::reference_wrapper<const T>>;

} // namespace vernon

#endif // VERNON_OPTION_HPP