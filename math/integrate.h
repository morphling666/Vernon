#ifndef INTERGRATE_H
#define INTERGRATE_H

#include "formula.h"
#include "base_function.h"

namespace Vernon {
namespace Symbolic {

Expression diff(const Expression &s, const Symbol &x, unsigned int i = 0) {
    Expression r = s;
    while (i--)
        r = r.diff(x);
    return r;
}

Expression &rhs(Equations &l,const Expression &lhs) {
    Equations::iterator i = l.begin();
    for (i = l.begin(); i != l.end(); ++i)
        if(i->leftHandSide() == lhs)
            return i->rightHandSide();
    std::cerr << "Equation list does not contain lhs" << lhs.to_string() << std::endl;
    return i->rightHandSide();
}

Expression &lhs(Equations &l,const Expression &rhs) {
    Equations::iterator i = l.begin();
    for (i = l.begin(); i != l.end(); ++i)
        if(i->rightHandSide() == rhs)
            return i->leftHandSide();
    std::cerr << "Equation list does not contain rhs " << rhs.to_string() << std::endl;
    return i->leftHandSide();
}

class Integrate {
public:
    static Expression integrate(const Expression &f, const Symbol &x) {
        std::list<Equations> eq;
        std::list<Equations>::iterator i;
        Symbol a("a");
        Symbol b("b");
        Symbol c("c");

        eq = (std::exp(a * x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0)
                    return f / rhs(*i, a);
            } catch (const SymbolicError &se) {
            }

        eq = (b * std::exp(a * x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / ap;
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * x * std::exp(a * x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / ap - bp * std::exp(ap * x) / (ap ^ 2);
                }
            } catch (const SymbolicError &se) {
            }

        eq = ((x ^ b) * std::exp(x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                Expression bp = rhs(*i, b);
                if (bp.type() == typeid(NumericExpr) && bp.get<NumericExpr>().numericType() == typeid(int) &&
                    bp.get<NumericExpr>() > NumericExpr(0)) {
                        Enviroment env;
                        NumericExpr bp_num = bp.get<NumericExpr>();
                        int n = bp_num.eval(env);
                        NumericExpr sgn(1);
                        Expression integral;
                        Expression nf (1);
                    for (; n >= 0; nf *= n + 1, --n, sgn = -sgn)
                        integral += sgn * nf * (x ^ n) * std::exp(x);
                    return integral;
                }
            } catch (const SymbolicError &se) {
            }

        eq = ((x ^ b) * std::exp(a * x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (bp.type() == typeid(Numeric) && Number<void>(bp)->numerictype() == typeid(int) &&
                        Number<void>(bp) > Number<int>(0)) {
                        int n = CastPtr<const Number<int>>(bp)->n, sgn = 1;
                        Symbolic integral, nf = 1 / ap;
                        for (; n >= 0; nf *= (n + 1) / ap, --n, sgn = -sgn)
                            integral += sgn * nf * (x ^ n) * exp(ap * x);
                        return integral;
                    }
                }
            } catch (const SymbolicError &se) {
            }

        eq = (c * (x ^ b) * std::exp(a * x)).match(f, (a, b, c));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0 && diff(rhs(*i, c), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (bp.type() == typeid(Numeric) && Number<void>(bp)->numerictype() == typeid(int) &&
                        Number<void>(bp) > Number<int>(0)) {
                        int n = CastPtr<const Number<int>>(bp)->n, sgn = 1;
                        Expression integral, nf = 1 / ap;
                        for (; n >= 0; nf *= (n + 1) / ap, --n, sgn = -sgn)
                            integral += sgn * nf * (x ^ n) * exp(ap * x);
                        return rhs(*i, c) * integral;
                    }
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * std::exp((a + c) * x)).match(f, (a, b, c));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0 && df(rhs(*i, c), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b), cp = rhs(*i, c);
                    if (diff(bp, x) == 0)
                        return f / (ap + cp);
                    if (diff(bp, x, 5) == 0)
                        return f / (ap + cp) - integrate(df(bp, x) * exp((ap + cp) * x) / (ap + cp), x);
                }
            } catch (const SymbolicError &se) {
            }

        eq = (b * x * std::exp(a * x * x)).match(f, (a, b));
        for (i = eq.begin(); i != eq.end(); ++i)
            try {
                if (diff(rhs(*i, a), x) == 0) {
                    Expression ap = rhs(*i, a), bp = rhs(*i, b);
                    if (diff(bp, x) == 0)
                        return f / (2 * ap);
                }
            } catch (const SymbolicError &se) {
            }

        eq = (1 / std::sqrt(a * x + b)).match(f, (a, b));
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
    static Expression integrate(const Expression &f, const Symbol &x, const Enviroment &a, const Enviroment &b) {
        Expression expr = integrate(f, x);
        return expr.eval(a) - expr.eval(b)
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