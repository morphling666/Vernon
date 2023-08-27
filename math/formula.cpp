#include "integrate.h"

namespace Vernon {
namespace Symbolic {

Expression Equation::integrate(const Symbol &s) {
    return Expression(std::make_shared<Equation>(Integrate::integrate(lhs, s), Integrate::integrate(rhs, s)));
}

Expression diff(const Expression &s, const Symbol &x, unsigned int i) {
    Expression r = s;
    while (i--)
        r = r.diff(x);
    return r;
}

Expression &rhs(Equations &l, const Expression &lhs) {
    Equations::iterator i = l.begin();
    for (i = l.begin(); i != l.end(); ++i)
        if (i->leftHandSide() == lhs)
            return i->rightHandSide();
    std::cerr << "Equation list does not contain lhs" << lhs.to_string() << std::endl;
    return i->rightHandSide();
}

Expression &lhs(Equations &l, const Expression &rhs) {
    Equations::iterator i = l.begin();
    for (i = l.begin(); i != l.end(); ++i)
        if (i->rightHandSide() == rhs)
            return i->leftHandSide();
    std::cerr << "Equation list does not contain rhs " << rhs.to_string() << std::endl;
    return i->leftHandSide();
}

void pattern_match_TRUE(PatternMatches &l) {
    PatternMatches p;
    // successful match, without bindings
    p.push_back(Equations());
    l = p;
}

void pattern_match_FALSE(PatternMatches &l) { l = PatternMatches(); /* empty: no matches */ }

bool pattern_match_AND(Equations &l, const Equation &e) {
    Equations::iterator i;
    for (i = l.begin(); i != l.end(); ++i) {
        if (i->leftHandSide() == e.leftHandSide() && i->rightHandSide() != e.rightHandSide())
            return false; // conflicting binding
        if (i->leftHandSide() == e.leftHandSide() && i->rightHandSide() == e.rightHandSide())
            return true; // already added
    }
    l.push_back(e);
    return true;
}

bool pattern_match_AND(Equations &l, const Equations &e) {
    Equations::const_iterator j;
    for (j = e.begin(); j != e.end(); ++j)
        if (!pattern_match_AND(l, *j))
            return false;
    return true;
}

void pattern_match_AND(PatternMatches &l, const Equation &e) {
    PatternMatches::iterator i;
    for (i = l.begin(); i != l.end();) {
        Equations eq(*i);
        if (pattern_match_AND(eq, e))
            *(i++) = eq;
        else
            i = l.erase(i);
    }
}

void pattern_match_AND(PatternMatches &l, const Equations &e) {
    PatternMatches::iterator i;
    for (i = l.begin(); i != l.end();) {
        Equations eq(*i);
        if (pattern_match_AND(eq, e))
            *(i++) = eq;
        else
            i = l.erase(i);
    }
}

void pattern_match_AND(PatternMatches &l, const PatternMatches &e) {
    PatternMatches::iterator i;
    PatternMatches::const_iterator j;
    PatternMatches newl;

    for (i = l.begin(); i != l.end(); ++i) {
        for (j = e.begin(); j != e.end(); ++j) {
            Equations eq(*i);
            if (pattern_match_AND(eq, *j))
                newl.push_back(eq);
        }
    }
    l = newl;
}

void pattern_match_OR(PatternMatches &l, const Equations &e) {
    PatternMatches::iterator i;
    Equations::const_iterator j, k;
    for (i = l.begin(); i != l.end(); ++i) {
        if (i->size() != e.size())
            continue;
        for (j = i->begin(); j != i->end(); ++j) {
            for (k = e.begin(); k != e.end(); ++k)
                if (j->isEqual(*k))
                    break;
            if (k == e.end())
                break;
        }
        if (j == i->end())
            return;
    }
    if (i == l.end())
        l.push_back(e);
}

void pattern_match_OR(PatternMatches &l, const Equation &e) {
    Equations eq;
    eq.push_back(e);
    pattern_match_OR(l, eq);
}

void pattern_match_OR(PatternMatches &l, const PatternMatches &e) {
    PatternMatches::const_iterator i;
    for (i = e.begin(); i != e.end(); ++i)
        pattern_match_OR(l, *i);
}

} // namespace Symbolic
} // namespace Vernon