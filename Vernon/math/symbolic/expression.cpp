#include "expression.h"
#include "env.h"

namespace vernon {
namespace symbolic {

Expression Symbol::coeff(const Expression &e) const {
    if (e == *this)
        return 1;
    return 0;
}

Expression Symbol::diff(const Symbol &s, int times) const {
    return PyEnv::pyModule("sympy").attr("diff")(sym, s.sym, times);
}

Expression Symbol::simplify() const { return PyEnv::pyModule("sympy").attr("simplify")(sym); }

Expression Symbol::operator+(const Symbol &s) const { return sym + s.sym; }

Expression Symbol::operator-(const Symbol &s) const { return sym - s.sym; }

Expression Symbol::operator*(const Symbol &s) const { return sym * s.sym; }

Expression Symbol::operator/(const Symbol &s) const { return sym / s.sym; }

Expression Symbol::operator^(const Symbol &s) const { return PyEnv::pyModule("sympy").attr("Pow")(sym, s.sym); }

Expression Symbol::operator+(const Expression &e) const { return sym + e.expression; }

Expression Symbol::operator-(const Expression &e) const { return sym - e.expression; }

Expression Symbol::operator*(const Expression &e) const { return sym * e.expression; }

Expression Symbol::operator/(const Expression &e) const { return sym / e.expression; }

Expression Symbol::operator^(const Expression &e) const {
    return PyEnv::pyModule("sympy").attr("Pow")(sym, e.expression);
}

Expression Expression::operator-() const { return -expression; }

Expression &Expression::operator=(const Expression &e) {
    expression = e.expression;
    return *this;
}

Expression Expression::operator+(const Expression &e) const { return expression + e.expression; }

Expression Expression::operator-(const Expression &e) const { return expression - e.expression; }

Expression Expression::operator*(const Expression &e) const { return expression * e.expression; }

Expression Expression::operator/(const Expression &e) const { return expression / e.expression; }

Expression Expression::operator^(const Expression &e) const {
    return PyEnv::pyModule("sympy").attr("Pow")(expression, e.expression);
}

Expression &Expression::operator+=(const Expression &e) {
    expression = expression + e.expression;
    return *this;
}

Expression &Expression::operator-=(const Expression &e) {
    expression = expression - e.expression;
    return *this;
}

Expression &Expression::operator*=(const Expression &e) {
    expression = expression * e.expression;
    return *this;
}

Expression &Expression::operator/=(const Expression &e) {
    expression = expression / e.expression;
    return *this;
}

bool Expression::operator==(const Expression &e) const { return expression.attr("equals")(e.expression).cast<bool>(); }

bool Expression::operator!=(const Expression &e) const { return !(*this == e); }

bool Expression::operator>(const Expression &e) const { return true; }

bool Expression::operator<(const Expression &e) const { return true; }

bool Expression::operator>=(const Expression &e) const { return true; }

bool Expression::operator<=(const Expression &e) const { return true; }

Expression &Expression::operator=(const Symbol &s) {
    expression = s.sym;
    return *this;
}
Expression Expression::operator+(const Symbol &s) const { return expression + s.sym; }

Expression Expression::operator-(const Symbol &s) const { return expression - s.sym; }

Expression Expression::operator*(const Symbol &s) const { return expression * s.sym; }

Expression Expression::operator/(const Symbol &s) const {
    return expression / s.sym;
    ;
}

Expression Expression::operator^(const Symbol &s) const {
    return PyEnv::pyModule("sympy").attr("Pow")(expression, s.sym);
}

Expression &Expression::operator+=(const Symbol &s) {
    expression = expression + s.sym;
    return *this;
}

Expression &Expression::operator-=(const Symbol &s) {
    expression = expression - s.sym;
    return *this;
}

Expression &Expression::operator*=(const Symbol &s) {
    expression = expression * s.sym;
    return *this;
}

Expression &Expression::operator/=(const Symbol &s) {
    expression = expression / s.sym;
    return *this;
}

vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("Pow")(base.expression, power.expression);
}

vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("log")(anti.expression);
}

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sin")(e.expression);
}
vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("cos")(e.expression);
}
vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sinh")(e.expression);
}
vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("cosh")(e.expression);
}
vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("exp")(e.expression);
}
vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sqrt")(e.expression);
}

} // namespace symbolic
} // namespace vernon

namespace std {
vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("Pow")(base.expression, power.expression);
}

vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("log")(anti.expression);
}

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sin")(e.expression);
}
vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("cos")(e.expression);
}
vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sinh")(e.expression);
}
vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("cosh")(e.expression);
}
vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("exp")(e.expression);
}
vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e) {
    return vernon::symbolic::PyEnv::pyModule("sympy").attr("sqrt")(e.expression);
}
} // namespace std
