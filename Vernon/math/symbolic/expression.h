#pragma once
#ifndef EXPRESSION_H
#define EXPRESSION_H

#include "env.h"
#include <atomic>
#include <ostream>
namespace vernon {
namespace symbolic {

using PyEnv = PythonEnv;

class Expression;

class Symbol {
public:
    typedef size_t Id;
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

    Symbol() = default;

    Symbol(const std::string &name, Type type = Type::Continuous) {
        sym = PyEnv::pyModule("sympy").attr("Symbol")(name);
        sym_name = name;
        id_ = get_next_id(type);
    }

    // Symbol(const std::string &name, const Symbol &depend) {
    //    sym = SymEnv::sympy.attr("Function")(name)(depend);
    //    sym_name = name;
    //}

    [[nodiscard]] size_t get_id() const { return id_; }

    [[nodiscard]] Type get_type() const {
        // We store the 1-byte Type enum in the upper byte of id_.
        // See get_next_id() in the cc file for more details.
        return static_cast<Type>(size_t{id_} >> (7 * 8));
    }

    /// Checks the equality of two variables based on their ID values.
    [[nodiscard]] bool equal_to(const Symbol &v) const { return get_id() == v.get_id(); }

    size_t get_next_id(const Type type) {
        // static_assert(std::is_same_v<size_t, size_t>);
        // Note that id 0 is reserved for anonymous variable which is created by the
        // default constructor, Variable(). As a result, we have an invariant
        // "get_next_id() > 0".
        static std::atomic<size_t> next_id(1);
        const size_t counter = next_id.fetch_add(1, std::memory_order_relaxed);
        // We'll assume that size_t is at least 8 bytes wide, so that we can pack the
        // counter into the lower 7 bytes of `id_` and the `Type` into the upper byte.
        static_assert(sizeof(size_t) >= 8);
        return counter | (static_cast<size_t>(type) << (7 * 8));
    }

    const std::string &name() const { return sym_name; }

    Expression coeff(const Expression &e) const;
    void addDepend(const Symbol &s) { sym = PyEnv::pyModule("sympy").attr("Function")(sym_name)(s.sym); }
    Expression diff(const Symbol &s, int times = 1) const;
    Expression simplify() const;
    std::string to_string() const {
        std::string res = py::str(sym);
        return res;
    }
    std::string toLatex() const {
        std::string res = py::str(PyEnv::pyModule("sympy").attr("latex")(sym));
        return res;
    }
    friend std::ostream &operator<<(std::ostream &output, const Symbol &e) {
        output << e.to_string();
        return output;
    }
    // symbol
    Expression operator+(const Symbol &s) const;
    Expression operator-(const Symbol &s) const;
    Expression operator*(const Symbol &s) const;
    Expression operator/(const Symbol &s) const;
    Expression operator^(const Symbol &s) const;
    // expression
    Expression operator+(const Expression &e) const;
    Expression operator-(const Expression &e) const;
    Expression operator*(const Expression &e) const;
    Expression operator/(const Expression &e) const;
    Expression operator^(const Expression &e) const;
    // numeric value
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator+(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator-(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator*(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator/(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator^(T val) const;

    py::object sym;

private:
    std::string sym_name;
    size_t id_;
};

class Expression {
public:
    Expression() = default;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression(T val);
    // Expression(const Symbol &s) : expression(s.sym) {}
    Expression(const py::object &e) : expression(e) {}

    // Constructors
    Expression(const Symbol &s) : expression(s.sym) {
        symbols.push_back(s); // Record the symbol
    }

    // Todo: incomplete expression parser, now operation between symbols is down by [1,-1] * [a, b] for example
    // Constructor to combine symbols during operations
    Expression(const Expression &lhs, const Expression &rhs) {
        symbols.insert(symbols.end(), lhs.symbols.begin(), lhs.symbols.end());
        symbols.insert(symbols.end(), rhs.symbols.begin(), rhs.symbols.end());
    }

    // std::vector<Symbol> free_symbols() const {
    //    // Call the free_symbols attribute from SymPy, which returns a Python set of symbols
    //    py::object free_symbols_set = expression.attr("free_symbols");
    //    // Convert the Python set to a C++ vector of Symbol objects
    //    std::vector<Symbol> symbols;
    //    for (auto symbol : free_symbols_set) {
    //        symbols.emplace_back(symbol);
    //    }
    //    return symbols;
    //}
    // Access symbols
    const std::vector<Symbol> &free_symbols() const { return symbols; }

    bool is_polynomial() const {
        // Call the is_polynomial attribute from SymPy, which returns a True or false
        return expression.attr("is_polynomial")().cast<bool>();
    }

    py::object as_coefficients_dict() const { return expression.attr("as_coefficients_dict")(); }

    Expression coeff(const Expression &e) const { return expression.attr("coeff")(e.expression); }
    Expression substitute(const Expression &a, const Expression &b) const {
        return expression.attr("subs")(a.expression, b.expression);
    }
    Expression diff(const Symbol &s, int times = 1) const {
        return PyEnv::pyModule("sympy").attr("diff")(expression, s.sym, times);
    }
    Expression integrate(const Symbol &s, int times = 1) const {
        return PyEnv::pyModule("sympy").attr("integrate")(expression, s.sym);
    }
    Expression simplify() const { return PyEnv::pyModule("sympy").attr("simplify")(expression); }
    std::string to_string() const {
        std::string res = py::str(expression);
        return res;
    }
    std::string toLatex() const {
        std::string res = py::str(PyEnv::pyModule("sympy").attr("latex")(expression));
        return res;
    }
    friend std::ostream &operator<<(std::ostream &output, const Expression &e) {
        output << e.to_string();
        return output;
    }
    // expression
    Expression operator-() const;
    Expression &operator=(const Expression &e);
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
    // symbol
    Expression &operator=(const Symbol &s);
    Expression operator+(const Symbol &s) const;
    Expression operator-(const Symbol &s) const;
    Expression operator*(const Symbol &s) const;
    Expression operator/(const Symbol &s) const;
    Expression operator^(const Symbol &s) const;
    Expression &operator+=(const Symbol &s);
    Expression &operator-=(const Symbol &s);
    Expression &operator*=(const Symbol &s);
    Expression &operator/=(const Symbol &s);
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

    py::object expression;

private:
    std::vector<Symbol> symbols; // To store unique symbols in the expression
};

template <typename T, typename> Expression Symbol::operator+(T val) const {
    return sym + PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator-(T val) const {
    return sym - PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator*(T val) const {
    return sym * PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator/(T val) const {
    return sym / PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator^(T val) const {
    return PyEnv::pyModule("sympy").attr("Pow")(val, sym);
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Symbol &s) {
    return PyEnv::pyModule("sympy").attr("Float")(val) + s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Symbol &s) {
    return PyEnv::pyModule("sympy").attr("Float")(val) - s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Symbol &s) {
    return PyEnv::pyModule("sympy").attr("Float")(val) * s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Symbol &s) {
    return PyEnv::pyModule("sympy").attr("Float")(val) / s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Symbol &s) {
    return PyEnv::pyModule("sympy").attr("Pow")(val, s);
}

template <typename T, typename> Expression::Expression(T val) {
    expression = PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression &Expression::operator=(T val) {
    expression = PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

// template <typename T, typename>
// bool Expression::operator==(T val) const {
//     return expression.attr("equals")(val).cast<bool>();
// }

template <typename T, typename> Expression Expression::operator+(T val) const {
    return expression + PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator-(T val) const {
    return expression - PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator*(T val) const {
    return expression * PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator/(T val) const {
    return expression / PyEnv::pyModule("sympy").attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator^(T val) const {
    return PyEnv::pyModule("sympy").attr("Pow")(expression, val);
}

template <typename T, typename> Expression &Expression::operator+=(T val) {
    expression = expression + PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator-=(T val) {
    expression = expression - PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator*=(T val) {
    expression = expression * PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator/=(T val) {
    expression = expression / PyEnv::pyModule("sympy").attr("Float")(val);
    return *this;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Expression &e) {
    return PyEnv::pyModule("sympy").attr("Float")(val) + e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Expression &e) {
    return PyEnv::pyModule("sympy").attr("Float")(val) - e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Expression &e) {
    return PyEnv::pyModule("sympy").attr("Float")(val) * e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Expression &e) {
    return PyEnv::pyModule("sympy").attr("Float")(val) / e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Expression &e) {
    return PyEnv::pyModule("sympy").attr("Pow")(val, e);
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

// vernon::symbolic::Expression sin(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression cos(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression sinh(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression cosh(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression exp(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression sqrt(const vernon::symbolic::Symbol &s);
vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e);

} // namespace std

#endif