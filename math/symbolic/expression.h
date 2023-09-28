#pragma once
#ifndef EXPRESSION_H
#define EXPRESSION_H

#include "pybind11/embed.h"
namespace py = pybind11;

namespace Vernon {
namespace Symbolic {

class SymbolicEnv {
public:
    static void initialize() {
        py::initialize_interpreter();
        sympy = py::module::import("sympy");
    }
    static void finalize() { py::finalize_interpreter(); }
    static py::module_ sympy;
};

typedef SymbolicEnv SymEnv;

class Expression;

class Symbol {
public:
    Symbol() {}
    Symbol(const std::string &name) {
        sym = SymEnv::sympy.attr("Symbol")(name);
        sym_name = name;
    }
    Symbol(const std::string &name, const Symbol &depend) {
        sym = SymEnv::sympy.attr("Function")(name)(depend);
        sym_name = name;
    }
    Expression coeff(const Expression &e) const;
    void addDepend(const Symbol &s) { sym = SymEnv::sympy.attr("Function")(sym_name)(s.sym); }
    Expression diff(const Symbol &s, int times = 1) const;
    Expression simplify() const;
    std::string to_string() const {
        std::string res = py::str(sym);
        return res;
    }
    std::string toLatex() const {
        std::string res = py::str(SymEnv::sympy.attr("latex")(sym));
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
    std::string sym_name;
};

class Expression {
public:
    Expression() {}
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression(T val);
    Expression(const Symbol &s) : expression(s.sym) {}
    Expression(const py::object &e) : expression(e) {}
    Expression coeff(const Expression &e) const { return expression.attr("coeff")(e.expression); }
    Expression substitute(const Expression &a, const Expression &b) const {
        return expression.attr("subs")(a.expression, b.expression);
    }
    Expression diff(const Symbol &s, int times = 1) const {
        return SymEnv::sympy.attr("diff")(expression, s.sym, times);
    }
    Expression integrate(const Symbol &s, int times = 1) const {
        return SymEnv::sympy.attr("integrate")(expression, s.sym, times);
    }
    Expression simplify() const { return SymEnv::sympy.attr("simplify")(expression); }
    std::string to_string() const {
        std::string res = py::str(expression);
        return res;
    }
    std::string toLatex() const {
        std::string res = py::str(SymEnv::sympy.attr("latex")(expression));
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
};

template <typename T, typename> Expression Symbol::operator+(T val) const {
    return sym + SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator-(T val) const {
    return sym - SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator*(T val) const {
    return sym * SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator/(T val) const {
    return sym / SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Symbol::operator^(T val) const {
    return SymEnv::sympy.attr("Pow")(val, sym);
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Symbol &s) {
    return SymEnv::sympy.attr("Float")(val) + s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Symbol &s) {
    return SymEnv::sympy.attr("Float")(val) - s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Symbol &s) {
    return SymEnv::sympy.attr("Float")(val) * s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Symbol &s) {
    return SymEnv::sympy.attr("Float")(val) / s;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Symbol &s) {
    return SymEnv::sympy.attr("Pow")(val, s);
}

template <typename T, typename> Expression::Expression(T val) { expression = SymEnv::sympy.attr("Float")(val); }

template <typename T, typename> Expression &Expression::operator=(T val) {
    expression = SymEnv::sympy.attr("Float")(val);
    return *this;
}

// template <typename T, typename>
// bool Expression::operator==(T val) const {
//     return expression.attr("equals")(val).cast<bool>();
// }

template <typename T, typename> Expression Expression::operator+(T val) const {
    return expression + SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator-(T val) const {
    return expression - SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator*(T val) const {
    return expression * SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator/(T val) const {
    return expression / SymEnv::sympy.attr("Float")(val);
}

template <typename T, typename> Expression Expression::operator^(T val) const {
    return SymEnv::sympy.attr("Pow")(expression, val);
}

template <typename T, typename> Expression &Expression::operator+=(T val) {
    expression = expression + SymEnv::sympy.attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator-=(T val) {
    expression = expression - SymEnv::sympy.attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator*=(T val) {
    expression = expression * SymEnv::sympy.attr("Float")(val);
    return *this;
}

template <typename T, typename> Expression &Expression::operator/=(T val) {
    expression = expression / SymEnv::sympy.attr("Float")(val);
    return *this;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Expression &e) {
    return SymEnv::sympy.attr("Float")(val) + e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Expression &e) {
    return SymEnv::sympy.attr("Float")(val) - e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Expression &e) {
    return SymEnv::sympy.attr("Float")(val) * e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Expression &e) {
    return SymEnv::sympy.attr("Float")(val) / e;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Expression &e) {
    return SymEnv::sympy.attr("Pow")(val, e);
}

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &base, const Vernon::Symbolic::Expression &power);
Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti);
Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e);
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e);
Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e);
Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e);
Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e);
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e);

} // namespace Symbolic
} // namespace Vernon

// namespace std {
// Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &base, const Vernon::Symbolic::Expression
// &power); Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti); Vernon::Symbolic::Expression
// sin(const Vernon::Symbolic::Expression &e); Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e);
// Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e);
// Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e);
// Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e);
// Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e);
// } // namespace std

#endif