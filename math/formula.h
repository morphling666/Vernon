#ifndef FORMULA_H
#define FORMULA_H

#include "expression.h"

namespace Vernon {
namespace Symbolic {

Expression diff(const Expression &s, const Symbol &x, unsigned int i = 0);

Expression &rhs(Equations &l, const Expression &lhs);

Expression &lhs(Equations &l, const Expression &rhs);

void pattern_match_TRUE(PatternMatches &l);

void pattern_match_FALSE(PatternMatches &l);

bool pattern_match_AND(Equations &l, const Equation &e);

bool pattern_match_AND(Equations &l, const Equations &e);

void pattern_match_AND(PatternMatches &l, const Equation &e);

void pattern_match_AND(PatternMatches &l, const Equations &e);

void pattern_match_AND(PatternMatches &l, const PatternMatches &e);

void pattern_match_OR(PatternMatches &l, const Equations &e);

void pattern_match_OR(PatternMatches &l, const Equation &e);

void pattern_match_OR(PatternMatches &l, const PatternMatches &e);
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
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<Equation>(*this); }
    Expression simplify() { return Expression(std::make_shared<Equation>(lhs.simplify(), rhs.simplify())); }
    Expression diff(Symbol &s) { return Expression(std::make_shared<Equation>(lhs.diff(s), rhs.diff(s))); }
    Expression integrate(const Symbol &s);
    Expression &rightHandSide() { return rhs; }
    Expression &leftHandSide() { return lhs; }
    Expression rightHandSide() const { return rhs; }
    Expression leftHandSide() const { return lhs; }
    // Expression Equation::expand() {
    //     return Expression(std::make_shared<Equation>(lhs.expand(),rhs.expand()));
    // }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const {
        PatternMatches l;
        if (target.type() == type()) {
            PatternMatches llhs = lhs.match(target, candidate);
            PatternMatches lrhs = rhs.match(target, candidate);
            pattern_match_OR(l, llhs);
            pattern_match_AND(l, lrhs);
        }

        return l;
    }
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const {
        return target.match(Expression(std::make_shared<Equation>(*this)), candidate);
    }
    bool isEqual(const Expression &expr) const {
        if (expr.type() != type())
            return false;
        return isEqual(expr.get<Equation>());
    }
    bool isEqual(const Equation &eq) const {
        return (lhs.isEqual(eq.lhs) && rhs.isEqual(eq.rhs)) || (lhs.isEqual(eq.rhs) && rhs.isEqual(eq.lhs));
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