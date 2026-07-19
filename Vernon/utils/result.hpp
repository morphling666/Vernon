#ifndef VERNON_RESULT_HPP
#define VERNON_RESULT_HPP

#include "option.hpp"
#include "panic.hpp"

#include <functional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

namespace vernon {

using Unit = std::monostate;
inline constexpr Unit unit{};

template <typename T, typename E> class Result;

namespace detail {

template <typename T> struct IsResult : std::false_type {};
template <typename T, typename E> struct IsResult<Result<T, E>> : std::true_type {};
template <typename T> inline constexpr bool is_result_v = IsResult<std::decay_t<T>>::value;

} // namespace detail

/// \brief Rust-aligned Ok(T): variant that contains the success value.
template <typename T> class [[nodiscard]] Ok {
    static_assert(!std::is_reference_v<T>, "Ok<T&> is unsupported; use Ok<std::reference_wrapper<T>>");
    static_assert(!std::is_void_v<T>, "Ok<void> is unsupported");

public:
    Ok(T val) : val_(std::move(val)) {}

    template <typename... Args> explicit Ok(std::in_place_t, Args &&...args) : val_(std::forward<Args>(args)...) {}

    T &value() & { return val_; }
    const T &value() const & { return val_; }
    T &&value() && { return std::move(val_); }
    const T &&value() const && { return std::move(val_); }

private:
    T val_;
};

template <typename T> Ok(T) -> Ok<std::decay_t<T>>;

/// \brief Rust-aligned Err(E): variant that contains the error value.
template <typename E> class [[nodiscard]] Err {
    static_assert(!std::is_reference_v<E>, "Err<E&> is unsupported; errors must be owned values");
    static_assert(!std::is_void_v<E>, "Err<void> is unsupported");

public:
    Err(E err) : err_(std::move(err)) {}

    template <typename... Args> explicit Err(std::in_place_t, Args &&...args) : err_(std::forward<Args>(args)...) {}

    E &error() & { return err_; }
    const E &error() const & { return err_; }
    E &&error() && { return std::move(err_); }
    const E &&error() const && { return std::move(err_); }

private:
    E err_;
};

template <typename E> Err(E) -> Err<std::decay_t<E>>;
Err(const char *) -> Err<std::string>;

/// \brief Rust-aligned Result<T, E>: either Ok(T) or Err(E). Substitute for exceptions.
template <typename T, typename E> class [[nodiscard]] Result {
    static_assert(!std::is_reference_v<T>, "Result<T&, E> is unsupported; use Result<std::reference_wrapper<T>, E>");
    static_assert(!std::is_reference_v<E>, "Result<T, E&> is unsupported; errors must be owned values");
    static_assert(!std::is_void_v<T>, "Result<void, E> is unsupported; use Result<Unit, E>");
    static_assert(!std::is_void_v<E>, "Result<T, void> is unsupported");

public:
    using value_type = T;
    using error_type = E;

    Result(Ok<T> val) : result_(std::move(val)) {}
    Result(Err<E> err) : result_(std::move(err)) {}

    bool is_ok() const noexcept { return std::holds_alternative<Ok<T>>(result_); }
    bool is_err() const noexcept { return std::holds_alternative<Err<E>>(result_); }
    explicit operator bool() const noexcept { return is_ok(); }

    /// \brief Rust map: apply f to Ok value, leave Err unchanged. Result<T,E> -> Result<U,E>
    template <typename F> [[nodiscard]] auto map(F &&function) & {
        using Raw = std::invoke_result_t<F, T &>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Result::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (is_ok()) {
            return Result<U, E>(Ok<U>(std::invoke(std::forward<F>(function), unwrap())));
        }
        return Result<U, E>(Err<E>(unwrap_err()));
    }

    template <typename F> [[nodiscard]] auto map(F &&function) const & {
        using Raw = std::invoke_result_t<F, const T &>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Result::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (is_ok()) {
            return Result<U, E>(Ok<U>(std::invoke(std::forward<F>(function), unwrap())));
        }
        return Result<U, E>(Err<E>(unwrap_err()));
    }

    template <typename F> [[nodiscard]] auto map(F &&function) && {
        using Raw = std::invoke_result_t<F, T &&>;
        using U = std::decay_t<Raw>;
        static_assert(!std::is_void_v<U>, "Result::map callable must return a value");
        static_assert(!std::is_reference_v<Raw>, "Return std::reference_wrapper instead of a reference");
        if (is_ok()) {
            return Result<U, E>(Ok<U>(std::invoke(std::forward<F>(function), std::move(*this).unwrap())));
        }
        return Result<U, E>(Err<E>(std::move(*this).unwrap_err()));
    }

    /// \brief Rust map_err: apply f to Err value, leave Ok unchanged. Result<T,E> -> Result<T,F>.
    template <typename F> [[nodiscard]] auto map_err(F &&function) & {
        using Raw = std::invoke_result_t<F, E &>;
        using NewError = std::decay_t<Raw>;
        static_assert(!std::is_void_v<NewError>, "Result::map_err callable must return an error value");
        static_assert(!std::is_reference_v<Raw>, "Errors must be owned values");
        if (is_err()) {
            return Result<T, NewError>(Err<NewError>(std::invoke(std::forward<F>(function), unwrap_err())));
        }
        return Result<T, NewError>(Ok<T>(unwrap()));
    }

    template <typename F> [[nodiscard]] auto map_err(F &&function) const & {
        using Raw = std::invoke_result_t<F, const E &>;
        using NewError = std::decay_t<Raw>;
        static_assert(!std::is_void_v<NewError>, "Result::map_err callable must return an error value");
        static_assert(!std::is_reference_v<Raw>, "Errors must be owned values");
        if (is_err()) {
            return Result<T, NewError>(Err<NewError>(std::invoke(std::forward<F>(function), unwrap_err())));
        }
        return Result<T, NewError>(Ok<T>(unwrap()));
    }

    template <typename F> [[nodiscard]] auto map_err(F &&function) && {
        using Raw = std::invoke_result_t<F, E &&>;
        using NewError = std::decay_t<Raw>;
        static_assert(!std::is_void_v<NewError>, "Result::map_err callable must return an error value");
        static_assert(!std::is_reference_v<Raw>, "Errors must be owned values");
        if (is_err()) {
            return Result<T, NewError>(
                Err<NewError>(std::invoke(std::forward<F>(function), std::move(*this).unwrap_err())));
        }
        return Result<T, NewError>(Ok<T>(std::move(*this).unwrap()));
    }

    /// \brief Rust and_then: f(T) -> Result<U,E>, Ok(T) -> f(T), Err(E) -> Err(E).
    template <typename F> [[nodiscard]] auto and_then(F &&function) & {
        using Return = std::decay_t<std::invoke_result_t<F, T &>>;
        static_assert(detail::is_result_v<Return>, "Result::and_then callable must return Result<U, E>");
        static_assert(std::is_same_v<typename Return::error_type, E>, "and_then must preserve the error type");
        if (is_ok()) {
            return std::invoke(std::forward<F>(function), unwrap());
        }
        return Return(Err<E>(unwrap_err()));
    }

    template <typename F> [[nodiscard]] auto and_then(F &&function) const & {
        using Return = std::decay_t<std::invoke_result_t<F, const T &>>;
        static_assert(detail::is_result_v<Return>, "Result::and_then callable must return Result<U, E>");
        static_assert(std::is_same_v<typename Return::error_type, E>, "and_then must preserve the error type");
        if (is_ok()) {
            return std::invoke(std::forward<F>(function), unwrap());
        }
        return Return(Err<E>(unwrap_err()));
    }

    template <typename F> [[nodiscard]] auto and_then(F &&function) && {
        using Return = std::decay_t<std::invoke_result_t<F, T &&>>;
        static_assert(detail::is_result_v<Return>, "Result::and_then callable must return Result<U, E>");
        static_assert(std::is_same_v<typename Return::error_type, E>, "and_then must preserve the error type");
        if (is_ok()) {
            return std::invoke(std::forward<F>(function), std::move(*this).unwrap());
        }
        return Return(Err<E>(std::move(*this).unwrap_err()));
    }

    /// \brief Rust or_else: f(E) -> Result<T,F>, Err(E) -> f(E), Ok(T) -> Ok(T).
    template <typename F> [[nodiscard]] auto or_else(F &&function) & {
        using Return = std::decay_t<std::invoke_result_t<F, E &>>;
        static_assert(detail::is_result_v<Return>, "Result::or_else callable must return Result<T, F>");
        static_assert(std::is_same_v<typename Return::value_type, T>, "or_else must preserve the value type");
        if (is_err()) {
            return std::invoke(std::forward<F>(function), unwrap_err());
        }
        return Return(Ok<T>(unwrap()));
    }

    template <typename F> [[nodiscard]] auto or_else(F &&function) const & {
        using Return = std::decay_t<std::invoke_result_t<F, const E &>>;
        static_assert(detail::is_result_v<Return>, "Result::or_else callable must return Result<T, F>");
        static_assert(std::is_same_v<typename Return::value_type, T>, "or_else must preserve the value type");
        if (is_err()) {
            return std::invoke(std::forward<F>(function), unwrap_err());
        }
        return Return(Ok<T>(unwrap()));
    }

    template <typename F> [[nodiscard]] auto or_else(F &&function) && {
        using Return = std::decay_t<std::invoke_result_t<F, E &&>>;
        static_assert(detail::is_result_v<Return>, "Result::or_else callable must return Result<T, F>");
        static_assert(std::is_same_v<typename Return::value_type, T>, "or_else must preserve the value type");
        if (is_err()) {
            return std::invoke(std::forward<F>(function), std::move(*this).unwrap_err());
        }
        return Return(Ok<T>(std::move(*this).unwrap()));
    }

    T &unwrap() & {
        if (!is_ok()) {
            utils::raw_panic("Result is Error");
        }
        return std::get<Ok<T>>(result_).value();
    }
    const T &unwrap() const & {
        if (!is_ok()) {
            utils::raw_panic("Result is Error");
        }
        return std::get<Ok<T>>(result_).value();
    }

    T unwrap() && {
        if (!is_ok()) {
            utils::raw_panic("Result is Error");
        }
        return std::move(std::get<Ok<T>>(result_)).value();
    }

    E &unwrap_err() & {
        if (!is_err()) {
            utils::raw_panic("Result is Ok");
        }
        return std::get<Err<E>>(result_).error();
    }
    const E &unwrap_err() const & {
        if (!is_err()) {
            utils::raw_panic("Result is Ok");
        }
        return std::get<Err<E>>(result_).error();
    }

    E unwrap_err() && {
        if (!is_err()) {
            utils::raw_panic("Result is Ok");
        }
        return std::move(std::get<Err<E>>(result_)).error();
    }

    template <typename... Args> T &expect(const std::string &err_msg, Args &&...) & {
        if (!is_ok()) {
            utils::raw_panic(err_msg);
        }
        return unwrap();
    }

    template <typename... Args> const T &expect(const std::string &err_msg, Args &&...) const & {
        if (!is_ok()) {
            utils::raw_panic(err_msg);
        }
        return unwrap();
    }

    template <typename... Args> T expect(const std::string &err_msg, Args &&...) && {
        if (!is_ok()) {
            utils::raw_panic(err_msg);
        }
        return std::move(*this).unwrap();
    }

    [[nodiscard]] Option<T> ok() const & {
        if (is_ok()) {
            return Option<T>(unwrap());
        }
        return none;
    }

    [[nodiscard]] Option<T> ok() && {
        if (is_ok()) {
            return Option<T>(std::move(*this).unwrap());
        }
        return none;
    }

    [[nodiscard]] Option<E> err() const & {
        if (is_err()) {
            return Option<E>(unwrap_err());
        }
        return none;
    }

    [[nodiscard]] Option<E> err() && {
        if (is_err()) {
            return Option<E>(std::move(*this).unwrap_err());
        }
        return none;
    }

private:
    std::variant<Ok<T>, Err<E>> result_;
};

template <typename T, typename E> using ResultRef = Result<std::reference_wrapper<T>, E>;
template <typename T, typename E> using ConstResultRef = Result<std::reference_wrapper<const T>, E>;

} // namespace vernon

#endif // VERNON_RESULT_HPP