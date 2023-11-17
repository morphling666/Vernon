#ifndef INTERGRATE_H
#define INTERGRATE_H

#include "base_function.h"
#include "formula.h"

namespace Vernon {
namespace Symbolic {

class SymbolicError {
public:
    enum SymbolicErrorType {
        IncompatibleNumeric,
        IncompatibleVector,
        NoMatch,
        NotDouble,
        NotInt,
        NotMatrix,
        NotNumeric,
        NotVector,
        UnsupportedNumeric
    };

    SymbolicErrorType errornumber;
    SymbolicError(const SymbolicErrorType &e) : errornumber(e) {}
    std::string message() const {
        switch (errornumber) {
        case IncompatibleNumeric:
            return "Tried to use two incompatible number together";
        case IncompatibleVector:
            return "Tried to use two incompatible types in a vector operation";
        case NoMatch:
            return "No match found";
        case NotDouble:
            return "The value is not of type double";
        case NotInt:
            return "The value is not of type int";
        case NotMatrix:
            return "The value is not a matrix";
        case NotNumeric:
            return "The value is not numeric";
        case NotVector:
            return "The value is not a vector";
        case UnsupportedNumeric:
            return "The data type is not supprted by Numeric";
        default:
            break;
        }
        return "Unknown error";
    }
};

class Integrate {
public:
    static Expression integrate(const Expression &f, const Symbol &x) {
        std::list<Equations> eq;
        std::list<Equations>::iterator i;
        // Symbol a("a");
        // Symbol b("b");
        // Symbol c("c");
        Expression a(Symbol("a"));
        Expression b(Symbol("b"));
        Expression c(Symbol("c"));
        Enviroment env;

        eq = (std::exp(a * x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0)
                    return f / rhs(*i, a);
            } catch (const SymbolicError &se) {
            }

        eq = (b * std::exp(a * x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / ap;
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * x * std::exp(a * x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / ap - bp * std::exp(ap * x) / (ap ^ 2);
                }
            } catch (const SymbolicError &se) {
            }

        eq = ((x ^ b) * std::exp(x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                Expression bp = rhs(*i, b);
                if (bp.type() == typeid(NumericExpr) && bp.cast<NumericExpr>()->numericType() == typeid(int) &&
                    *bp.cast<NumericExpr>() > 0) {
                    int n = bp.cast<NumericExpr>()->cast<int>();
                    NumericExpr sgn(1);
                    Expression integral;
                    Expression nf(1);
                    for (; n >= 0; nf *= n + 1, --n, sgn = -sgn)
                        integral += sgn * nf * (x ^ n) * std::exp(x);
                    return integral;
                }
            } catch (const SymbolicError &se) {
            }

        eq = ((x ^ b) * std::exp(a * x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (bp.type() == typeid(NumericExpr) && bp.cast<NumericExpr>()->numericType() == typeid(int) &&
                        bp.cast<NumericExpr>()->cast<int>() > 0) {
                        int n = bp.cast<NumericExpr>()->cast<int>();
                        int sgn = 1;
                        Expression integral;
                        Expression nf = 1 / ap;
                        for (; n >= 0; nf *= (n + 1) / ap, --n, sgn = -sgn)
                            integral += sgn * nf * (x ^ n) * std::exp(ap * x);
                        return integral;
                    }
                }
            } catch (const SymbolicError &se) {
            }

        eq = (c * (x ^ b) * std::exp(a * x)).match(f, {a, b, c});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0 && diff(rhs(*i, c), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (bp.type() == typeid(NumericExpr) && bp.cast<NumericExpr>()->numericType() == typeid(int) &&
                        bp.cast<NumericExpr>()->cast<int>() > 0) {
                        int n = bp.cast<NumericExpr>()->cast<int>();
                        int sgn = 1;
                        Expression integral;
                        Expression nf = 1 / ap;
                        for (; n >= 0; nf *= (n + 1) / ap, --n, sgn = -sgn)
                            integral += sgn * nf * (x ^ n) * std::exp(ap * x);
                        return rhs(*i, c) * integral;
                    }
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * std::exp((a + c) * x)).match(f, {a, b, c});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0 && diff(rhs(*i, c), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b), cp = rhs(*i, c);
                    if (diff(bp, x) == 0)
                        return f / (ap + cp);
                    if (diff(bp, x, 5) == 0)
                        return f / (ap + cp) - integrate(diff(bp, x) * std::exp((ap + cp) * x) / (ap + cp), x);
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * x * std::exp(a * x * x)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / (2 * ap);
                }
            } catch (const SymbolicError &se) {
            }

        eq = (1 / std::sqrt(a * x + b)).match(f, {a, b});
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0 && diff(rhs(*i, b), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    return 2 * std::sqrt(ap * x + bp) / ap;
                }
            } catch (const SymbolicError &se) {
            }

        return f.integrate(x);
    }
    static Expression integrate(const Expression &f, const Symbol &x, Enviroment &a, Enviroment &b) {
        Expression expr = integrate(f, x);
        return expr.eval(a) - expr.eval(b);
    }
    static Expression integrate(const Expression &s, const Symbol &x, int index) {
        Expression r = s;
        while (index--)
            r = integrate(r, x);
        return r;
    }
};

} // namespace Symbolic
} // namespace Vernon

#endif