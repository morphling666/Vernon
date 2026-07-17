#pragma once
#ifndef EXPRESSION_H
#define EXPRESSION_H

#include "utils/format.hpp"
#include "utils/option.hpp"
#include "wrapper/python/src/py_env.h"
#include <atomic>
#include <ostream>
namespace vernon {
namespace symbolic {

using PyEnv = PythonEnv;

class Symbol;

class Expression {
public:
    friend class Symbol;
    using Scalar = Expression;
    Expression() = default;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression(T val);
    Expression(py::object e) : expression_(std::move(e)) {}

    Expression(const Symbol &s);

    Expression(const Expression &e) : expression_(e.expression_) {}

    // Access symbols
    std::vector<Symbol> freeSymbols() const;

    bool is_polynomial() const {
        // Call the is_polynomial attribute from SymPy, which returns a True or false
        return expression_.attr("is_polynomial")().cast<bool>();
    }
    /// \brief if poly
    int totalDegree() const;
    std::vector<std::pair<Expression, double>> getCoefficientsDict() const;

    Expression coeff(const Expression &e) const { return expression_.attr("coeff")(e.expression_); }
    Expression substitute(const Expression &a, const Expression &b) const {
        return expression_.attr("subs")(a.expression_, b.expression_);
    }
    /// \brief differentiate on symbol \param s with \param times order
    Expression diff(const Symbol &s, int times = 1) const;
    /// \brief integrate on symbol \param s
    Expression integrate(const Symbol &s, int times = 1) const;
    Expression simplify() const { return PyEnv::pyModule("sympy").attr("simplify")(expression_); }
    std::string to_string() const { return py::str(expression_); }
    std::string toLatex() const {
        std::string res = py::str(PyEnv::pyModule("sympy").attr("latex")(expression_));
        return res;
    }
    friend std::ostream &operator<<(std::ostream &output, const Expression &e) {
        output << e.to_string();
        return output;
    }
    // expression
    Expression operator-() const;
    Expression operator+(const Expression &e) const;
    Expression operator-(const Expression &e) const;
    Expression operator*(const Expression &e) const;
    Expression operator/(const Expression &e) const;
    Expression operator^(const Expression &e) const;
    Expression &operator+=(const Expression &e);
    Expression &operator-=(const Expression &e);
    Expression &operator*=(const Expression &e);
    Expression &operator/=(const Expression &e);
    // template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    // bool operator==(T val) const;
    bool operator==(const Expression &e) const;
    bool operator!=(const Expression &e) const;
    bool operator>(const Expression &e) const;
    bool operator<(const Expression &e) const;
    bool operator>=(const Expression &e) const;
    bool operator<=(const Expression &e) const;

    // numeric value
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator+(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator-(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator*(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator/(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator^(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator+=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator-=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator*=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator/=(T val);

    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator+(T val, const Expression &e) {
        return PyEnv::pyModule("sympy").attr("Float")(val) + e.expression_;
    }

    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator-(T val, const Expression &e) {
        return PyEnv::pyModule("sympy").attr("Float")(val) - e.expression_;
    }

    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator*(T val, const Expression &e) {
        return PyEnv::pyModule("sympy").attr("Float")(val) * e.expression_;
    }

    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator/(T val, const Expression &e) {
        return PyEnv::pyModule("sympy").attr("Float")(val) / e.expression_;
    }

    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator^(T val, const Expression &e) {
        return PyEnv::pyModule("sympy").attr("Pow")(val, e.expression_);
    }
    // std functions helper
    Expression pow(const vernon::symbolic::Expression &power) const;
    Expression exp() const;
    Expression log() const;
    Expression sin() const;
    Expression cos() const;
    Expression sinh() const;
    Expression cosh() const;
    Expression sqrt() const;

private:
    py::object expression_;
};

class Symbol : public Expression {
public:
    using Id = std::string;
    /** Supported types of symbolic variables. */
    enum class Type : uint8_t {
        Continuous,    ///< A CONTINUOUS variable takes a `double` value.
        Integer,       ///< An INTEGER variable takes an `int` value.
        Binary,        ///< A BINARY variable takes an integer value from {0, 1}.
        Boolean,       ///< A BOOLEAN variable takes a `bool` value.
        RandomUniform, ///< A random variable whose value will be drawn from
        ///< uniform real distributed ∈ [0,1).
        RandomGaussian, ///< A random variable whose value will be drawn from
        ///< mean-zero, unit-variance normal.
        RandomExponential, ///< A random variable whose value will be drawn from
        ///< exponential distribution with λ=1.
    };
    using Expression::Expression;
    Symbol(const Expression &expr) : Expression(expr) {}
    Symbol(std::string name, Type type = Type::Continuous) : sym_name_(std::move(name)), type_(type) {
        // make unique_name
        unique_name_ = utils::format("{}_{}", sym_name_, enumToString(type_).unwrap());
        expression_ = PyEnv::pyModule("sympy").attr("Symbol")(unique_name_);
    }

    Symbol(std::string name, const Symbol &depend, Type type = Type::Continuous)
        : sym_name_(std::move(name)), type_(type) {
        // make unqiue name
        unique_name_ = utils::format("{}_{}", sym_name_, enumToString(type_).unwrap());
        expression_ = PyEnv::pyModule("sympy").attr("Function")(unique_name_)(depend.expression_);
    }

    [[nodiscard]] Id getId() const { return unique_name_; }

    static std::tuple<std::string, Type> parseFromId(const Symbol::Id &sym_id);

    [[nodiscard]] Type getType() const { return type_; }

    /// Checks the equality of two variables based on their ID values.
    [[nodiscard]] bool equalTo(const Symbol &v) const { return getId() == v.getId(); }

    const std::string &name() const { return sym_name_; }
    /// \brief add dependent symbol
    void addDepend(const Symbol &s) {
        expression_ = PyEnv::pyModule("sympy").attr("Function")(unique_name_)(s.expression_);
    }

private:
    static constexpr Option<std::string_view> enumToString(Type type) {
        size_t index = static_cast<size_t>(type);
        if (index < 7)
            return enum_strs[index];
        return std::nullopt; // invalid value
    }
    static constexpr Option<Type> stringToEnum(std::string_view str) {
        for (size_t i = 0; i < 7; ++i) {
            if (enum_strs[i] == str) {
                return static_cast<Type>(i);
            }
        }
        return std::nullopt; // invalid value
    }

    static constexpr std::array<std::string_view, 7> enum_strs = {
        "continuous", "integer", "binary", "boolean", "random_uniform", "random_gaussian", "random_Exponential"};
    std::string sym_name_;
    Type type_{Type::Continuous};
    // compose sym_name and type
    std::string unique_name_;
};

template <typename T, typename> Expression::Expression(T val) {
    expression_ = PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression &Expression::operator=(T val) {
    expression_ = PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression Expression::operator+(T val) const {
    return expression_ + PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator-(T val) const {
    return expression_ - PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator*(T val) const {
    return expression_ * PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator/(T val) const {
    return expression_ / PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator^(T val) const {
    return PyEnv::pyModule("sympy").attr("Pow")(expression_, val);
}

template <typename T, typename> Expression &Expression::operator+=(T val) {
    expression_ = expression_ + PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator-=(T val) {
    expression_ = expression_ - PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator*=(T val) {
    expression_ = expression_ * PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator/=(T val) {
    expression_ = expression_ / PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power);

vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti);

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e);

} // namespace symbolic
} // namespace vernon

namespace std {

vernon::symbolic::Expression pow(const vernon::symbolic::Expression &e, const vernon::symbolic::Expression &power);
vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti);

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e);

vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e);

} // namespace std

#endif