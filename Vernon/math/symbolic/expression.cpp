#include "expression.h"
#include "env.h"

namespace Vernon {
namespace Symbolic {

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

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &base, const Vernon::Symbolic::Expression &power) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("Pow")(base.expression, power.expression);
}

Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("log")(anti.expression);
}

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sin")(e.expression);
}
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("cos")(e.expression);
}
Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sinh")(e.expression);
}
Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("cosh")(e.expression);
}
Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("exp")(e.expression);
}
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sqrt")(e.expression);
}

} // namespace Symbolic
} // namespace Vernon

namespace std {
Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &base, const Vernon::Symbolic::Expression &power) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("Pow")(base.expression, power.expression);
}

Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("log")(anti.expression);
}

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sin")(e.expression);
}
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("cos")(e.expression);
}
Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sinh")(e.expression);
}
Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("cosh")(e.expression);
}
Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("exp")(e.expression);
}
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PyEnv::pyModule("sympy").attr("sqrt")(e.expression);
}
} // namespace std
