#ifndef VERNON_OPTION_HPP
#define VERNON_OPTION_HPP

#include "format.hpp"
#include <functional>
#include <optional>

namespace vernon {

/// \brief rust-style option
template <typename T> class Option : public std::optional<T> {
public:
    using std::optional<T>::optional;
    /// \brief Maps an Option<T> to Option<U> by applying a function to a contained value or returns None.
    template <typename U> Option<U> map(std::function<U(T)> f) const {
        if (std::optional<T>::has_value()) {
            return f(std::optional<T>::value());
        }
        return std::nullopt;
    }
    /// \brief Returns None if the option is None, otherwise calls f with the wrapped value and returns the result.
    template <typename U> Option<U> and_then(std::function<U(T)> f) const { return map(std::move(f)); }
    /// \brief Returns the option if it contains a value, otherwise calls f and returns the result.
    Option<T> or_else(std::function<Option<T>()> f) const {
        if (!std::optional<T>::has_value()) {
            return f();
        }
        return std::optional<T>::value();
    }
    T unwrap() const {
        VERNON_EXPECT(std::optional<T>::has_value(), "Option is None");
        return std::optional<T>::value();
    }
    template <typename... Args> T expect(const std::string &err_msg, Args &&...args) const {
        VERNON_EXPECT(std::optional<T>::has_value(), err_msg, std::forward<Args>(args)...);
        return std::optional<T>::value();
    }
};

} // namespace vernon

#endif