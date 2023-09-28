#ifndef PATTERN_H
#define PATTERN_H

#include "expression.h"

namespace Vernon {
namespace Symbolic {

struct PatternInfo {
    Expression coeff;
    std::list<Expression>::const_iterator iter;
};

static Symbol placeholder_1("_1");
static Symbol placeholder_2("_2");
static Symbol placeholder_3("_3");
static std::vector<Symbol> syms{placeholder_1, placeholder_2, placeholder_3};

class Pattern {
public:
    Pattern(const Expression &_pattern);
    void applyPattern(const Expression &expr) {
        if (lhs.type() == typeid(AddExpr)) {
            AddExpr p = lhs.get<AddExpr>();
            std::vector<std::vector<PatternInfo>> matches(p.summands().size());
            int i = 0;
            for (auto &term : p.summands()) {
                matchPattern(term, expr, matches[i++]);
            }
        } else {
            std::vector<PatternInfo> p;
            matchPattern(lhs, expr, p);
        }
    }
    void matchPattern(const Expression &pattern, const Expression &expr, std::vector<PatternInfo> &matchs) {
        if (expr.type() == typeid(AddExpr)) {
            AddExpr p = expr.get<AddExpr>();
            for (auto &term : p.summands()) {
                matchPattern(term, expr, matchs);
            }
        } else if (expr.type() == typeid(ProductExpr)) {
            ProductExpr p = expr.get<ProductExpr>();
            for (auto &term : p.factors()) {
                matchPattern(term, expr, matchs);
            }
        } else {
            if (pattern.type() != expr.type())
                return;
        }
    }
    bool is_placeholder(const Expression &expr) {
        if (expr.type() == typeid(Symbol)) {
            if (std::find(syms.begin(), syms.end(), expr.get<Symbol>()) != syms.end()) {
                return true;
            }
        }
        return false;
    }
    std::function<std::vector<PatternInfo>(const Expression &)> match_func;
    Expression lhs;
    Expression rhs;
};

} // namespace Symbolic
} // namespace Vernon
#endif