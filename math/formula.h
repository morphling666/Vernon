#ifndef FORMULA_H
#define FORMULA_H

#include "expression.h"

namespace Vernon {
namespace Symbolic {

class Equation;

typedef std::list<Equation> Equations;
typedef std::list<Equations> PatternMatches;

class Equation : public BaseExpr {
public:
    Equation(const Equation &eq) : lhs(eq.lhs), rhs(eq.rhs), free(eq.free) {}
    Equation(const Equation &eq, const Expression &expr) : lhs(eq.lhs), rhs(eq.rhs), free(eq.free) {
        free.emplace_back(expr);
    }
    Equation(const Expression &left, const Expression &right) : lhs(left), rhs(right) {}
    ~Equation() {}
    std::string to_string() const { return lhs.to_string() + " == " + rhs.to_string(); }
    Expression substitute(const Expression &x, const Expression &y, int &n) {
        return Expression(std::make_shared<Equation>(lhs.substitute(x, y, n), rhs.substitute(x, y, n)));
    }
    Expression simplify() { return Expression(std::make_shared<Equation>(lhs.simplify(), rhs.simplify())); }
    Expression diff(Symbol &s) { return Expression(std::make_shared<Equation>(lhs.diff(s), rhs.diff(s))); }
    Expression integrate(const Symbol &s);
    Expression &rightHandSide() { return rhs; }
    Expression &leftHandSide() { return lhs; }
    // Expression Equation::expand() {
    //     return Expression(std::make_shared<Equation>(lhs.expand(),rhs.expand()));
    // }
    // PatternMatches match(const Expression &s, const std::list<Expression> &p) const {
    //     PatternMatches l;
    //     if(s.type() == type()) {
    //         PatternMatches llhs = lhs.match(s, p);
    //         PatternMatches lrhs = rhs.match(s, p);
    //         pattern_match_OR(l, llhs);
    //         pattern_match_AND(l, lrhs);
    //         }

    //     return l;
    // }
    // PatternMatches match_parts(const Expression &s, const std::list<Expression> &p) const
    // { return s.match(*this, p); }
    bool isEqual(const Expression &expr) const {
        if (expr.type() != type())
            return false;
        Equation e = expr.get<Equation>();
        return (lhs.isEqual(e.lhs) && rhs.isEqual(e.rhs)) || (lhs.isEqual(e.rhs) && rhs.isEqual(e.lhs));
    }
    operator bool() const { return lhs.isEqual(rhs); }
    operator int() const { return lhs.isEqual(rhs); }

protected:
    Expression lhs;
    Expression rhs;
    std::list<Expression> free;
};

} // namespace Symbolic
} // namespace Vernon

#endif