#ifndef VERNON_RESULT_HPP
#define VERNON_RESULT_HPP

#include "format.hpp"
#include <functional>
#include <variant>

namespace vernon {

/// \brief rust-like Ok
template <typename T> class Ok {
public:
    Ok(T &&val) : _val(std::forward<T>(val)) {}
    T &value() { return _val; }
    const T &value() const { return _val; }

private:
    T _val;
};

/// \brief rust-like Err
template <typename E> class Err {
public:
    Err(E &&err) : _err(std::forward<E>(err)) {}
    E &error() { return _err; }
    const E &error() const { return _err; }

private:
    E _err;
};

/// \brief rust-like result, value in T and error in E, subsititute exception in code
template <typename T, typename E> class Result {
public:
    Result(Ok<T> val) : result(std::move(val)) {}
    Result(Err<E> err) : result(std::move(err)) {}
    bool is_ok() const { return std::holds_alternative<Ok<T>>(result); }
    bool is_err() const { return std::holds_alternative<Err<E>>(result); }
    /// \brief callback for Ok
    template <typename U> Result<U, E> and_then(std::function<U(T)> f) const {
        if (is_ok()) {
            Ok(f(std::get<Ok<T>>(result).value()));
        }
        return std::get<Err<T>>(result);
    }
    template <typename U> Result<U, E> or_else(std::function<U(E)> f) const {
        if (is_err()) {
            Ok(f(std::get<Err<E>>(result).error()));
        }
        return std::get<Err<T>>(result);
    }
    template <typename... Args> T expect(const std::string &err_msg, Args &&...args) const {
        VERNON_EXPECT(is_ok(), err_msg, std::forward<Args>(args)...);
        return std::get<Ok<T>>(result).value();
    }
    T &unwrap() {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }
    const T &unwrap() const {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }

protected:
    std::variant<Ok<T>, Err<E>> result;
};

} // namespace vernon

#endif