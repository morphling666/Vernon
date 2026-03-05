#ifndef VERNON_RESULT_HPP
#define VERNON_RESULT_HPP

#include "format.hpp"
#include "option.hpp"
#include <functional>
#include <type_traits>
#include <variant>

namespace vernon {

/// \brief Rust-aligned Ok(T): variant that contains the success value.
///
/// In Rust, Ok is an enum variant with no inherent methods; you construct with Ok(x)
/// and access the value via Result::unwrap() or pattern matching. In C++ we expose
/// value() as the accessor for the inner T (equivalent to unwrap() when known to be Ok).
template <typename T> class Ok {
public:
    /// \brief Construct from arguments (inplace)
    template <typename... Args> Ok(Args &&...args) : val_(std::forward<Args>(args)...) {}
    /// \brief Construct from rvalue (move)
    Ok(T val) : val_(std::move(val)) {}
    /// \brief Access inner value (Rust: use Result::unwrap() on the Result)
    T &value() { return val_; }
    const T &value() const { return val_; }

private:
    T val_;
};

/// \brief Rust-aligned Err(E): variant that contains the error value.
///
/// In Rust, Err is an enum variant with no inherent methods; you construct with Err(e)
/// and access the error via Result::unwrap_err() or pattern matching. In C++ we expose
/// error() as the accessor for the inner E (equivalent to unwrap_err() when known to be Err).
template <typename E> class Err {
public:
    /// \brief Construct from rvalue (move)
    template <typename... Args> Err(Args &&...args) : err_(std::forward<Args>(args)...) {}

    /// \brief Construct from rvalue (move)
    Err(E err) : err_(std::move(err)) {}
    /// \brief Access inner error (Rust: use Result::unwrap_err() on the Result)
    E &error() { return err_; }
    const E &error() const { return err_; }

private:
    E err_;
};

/// \brief Rust-aligned Result<T, E>: either Ok(T) or Err(E). Substitute for exceptions.
///
/// Method alignment with std::result::Result:
/// - is_ok(), is_err(): inspection
/// - map(f): Ok(T) -> Ok(U), Err unchanged
/// - map_err(f): Err(E) -> Err(F), Ok unchanged
/// - and_then(f): chain f: T -> Result<U,E>; Ok -> f(t), Err -> Err(E)
/// - or_else(f): recover f: E -> Result<T,E>; Err -> f(e), Ok -> Ok(T)
/// - unwrap(), expect(msg): get T, panic if Err
/// - unwrap_err(): get E, panic if Ok
/// - ok(): Result -> Option<T>; err(): Result -> Option<E>
template <typename T, typename E> class Result {
public:
    Result(Ok<T> val) : result(std::move(val)) {}
    Result(Err<E> err) : result(std::move(err)) {}

    bool is_ok() const { return std::holds_alternative<Ok<T>>(result); }
    bool is_err() const { return std::holds_alternative<Err<E>>(result); }

    /// \brief Rust map: apply f to Ok value, leave Err unchanged. Result<T,E> -> Result<U,E>
    template <typename U> Result<U, E> map(std::function<U(T)> f) const {
        if (is_ok()) {
            return Ok<U>(f(std::get<Ok<T>>(result).value()));
        }
        return Result<U, E>(std::get<Err<E>>(result));
    }

    /// \brief Rust map_err: apply f to Err value, leave Ok unchanged. Result<T,E> -> Result<T,F>
    template <typename F> Result<T, F> map_err(std::function<F(E)> f) const {
        if (is_err()) {
            return Result<T, F>(Err<F>(f(std::get<Err<E>>(result).error())));
        }
        T val = std::get<Ok<T>>(result).value();
        return Result<T, F>(Ok<T>(std::move(val)));
    }

    /// \brief Rust and_then: call f(T) if Ok, else return Err(E). f: T -> Result<U,E>
    template <typename U> Result<U, E> and_then(std::function<Result<U, E>(T)> f) const {
        if (is_ok()) {
            return f(std::get<Ok<T>>(result).value());
        }
        return Result<U, E>(std::get<Err<E>>(result));
    }

    /// \brief Rust or_else: call f(E) if Err, else return Ok(T). f: E -> Result<T,E>
    Result<T, E> or_else(std::function<Result<T, E>(E)> f) const {
        if (is_err()) {
            return f(std::get<Err<E>>(result).error());
        }
        return Result<T, E>(std::get<Ok<T>>(result));
    }

    /// \brief Rust expect: return T or panic with message
    template <typename... Args> T expect(const std::string &err_msg, Args &&...args) const {
        VERNON_EXPECT(is_ok(), err_msg, std::forward<Args>(args)...);
        return std::get<Ok<T>>(result).value();
    }

    /// \brief Rust unwrap: return T, panic if Err
    T &unwrap() {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }
    const T &unwrap() const {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }

    /// \brief Rust unwrap_err: return E, panic if Ok
    E &unwrap_err() {
        VERNON_EXPECT(is_err(), "Result is Ok");
        return std::get<Err<E>>(result).error();
    }
    const E &unwrap_err() const {
        VERNON_EXPECT(is_err(), "Result is Ok");
        return std::get<Err<E>>(result).error();
    }

    /// \brief Rust ok(): Result -> Option<T>, discard error
    Option<T> ok() const {
        if (is_ok()) {
            return Option<T>(std::get<Ok<T>>(result).value());
        }
        return std::nullopt;
    }

    /// \brief Rust err(): Result -> Option<E>, discard value
    Option<E> err() const {
        if (is_err()) {
            return Option<E>(std::get<Err<E>>(result).error());
        }
        return std::nullopt;
    }

protected:
    std::variant<Ok<T>, Err<E>> result;
};

} // namespace vernon

#endif