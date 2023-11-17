//#include "expression.h"
//#include "base_function.h"
//#include "formula.h"
#include "integrate.h"
#include "numeric.h"
#include <typeindex>

namespace Vernon {
namespace Symbolic {

double Symbol::eval(Enviroment &env) { return env.getVal(*this); }

Expression Symbol::coeff(const Expression &e) const {
    if (e == *this)
        return 1;
    return 0;
}

Expression Symbol::operator+(const Symbol &s) const { return AddExpr(*this, s).simplify(); }

Expression Symbol::operator-(const Symbol &s) const { return AddExpr(*this, -Expression(s)).simplify(); }

Expression Symbol::operator*(const Symbol &s) const { return ProductExpr(*this, s).simplify(); }

Expression Symbol::operator/(const Symbol &s) const { return ProductExpr(*this, 1 / Expression(s)).simplify(); }

Expression Symbol::operator^(const Symbol &s) const { return PowExpr(*this, s).simplify(); }

Expression Symbol::operator+(const Expression &e) const { return AddExpr(*this, e).simplify(); }

Expression Symbol::operator-(const Expression &e) const { return AddExpr(*this, -e).simplify(); }

Expression Symbol::operator*(const Expression &e) const { return ProductExpr(*this, e).simplify(); }

Expression Symbol::operator/(const Expression &e) const { return ProductExpr(*this, PowExpr(e, -1)).simplify(); }

Expression Symbol::operator^(const Expression &e) const { return PowExpr(*this, e).simplify(); }

PatternMatches BaseExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    return PatternMatches{};
}
PatternMatches BaseExpr::match_parts(const Expression &target, const std::list<Expression> &candidate) const {
    return PatternMatches{};
}

AddExpr::AddExpr(const Expression &e1, const Expression &e2) {
    if (e1.type() == typeid(AddExpr)) {
        _summands = e1.cast<AddExpr>()->summands();
    } else {
        _summands.emplace_back(e1);
    }
    if (e2.type() == typeid(AddExpr)) {
        std::shared_ptr<AddExpr> expr = e2.cast<AddExpr>();
        _summands.insert(_summands.end(), expr->_summands.begin(), expr->_summands.end());
    } else {
        _summands.emplace_back(e2);
    }
}

double AddExpr::eval(Enviroment &env) {
    double result = 0;
    for (auto &expr : _summands) {
        result += expr.eval(env);
    }
    return result;
}

Expression AddExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (x.type() == type()) {
        std::list<Expression>::const_iterator i;
        std::list<Expression>::iterator j;
        // make a copy of *this
        AddExpr s1(*this);
        std::shared_ptr<AddExpr> s2 = x.cast<AddExpr>();
        for (i = s2->_summands.begin(); i != s2->_summands.end(); ++i) {
            for (j = s1._summands.begin(); j != s1._summands.end() && *i != *j; ++j)
                ;
            if (j == s1._summands.end())
                break;
            s1._summands.erase(j);
        }
        if (i == s2->_summands.end()) {
            ++n;
            // reset the simplified and expanded flags
            // since substitution may have changed this
            // s1.simplified = s1.expanded = 0;
            return s1.substitute(x, y, n) + y;
        }
    }

    // sum does not contain expression for substitution
    // try to substitute in each summand
    AddExpr s;
    for (auto i = _summands.begin(); i != _summands.end(); ++i)
        s._summands.push_back(i->substitute(x, y, n));
    return s;
}

Expression AddExpr::coeff(const Expression &e) const {
    AddExpr r;
    for (auto it = _summands.begin(); it != _summands.end(); ++it)
        r._summands.push_back(it->coeff(e));
    return r;
}

std::string AddExpr::toLatex() const {
    std::string res;
    int i = 0;
    for (auto it = _summands.begin(); it != _summands.end(); ++it, ++i) {
        // res += "{" + it->toLatex() + "}";
        res += it->toLatex();
        if (i < _summands.size() - 1)
            res += "+";
    }
    return res;
}

Expression AddExpr::diff(const Symbol &s) const {
    if (!_summands.size())
        return Expression(0.0);
    Expression e;
    for (auto &expr : _summands) {
        e += expr.diff(s);
    }
    return e;
}

Expression AddExpr::integrate(const Symbol &s) const {
    AddExpr r;
    for (auto i = _summands.begin(); i != _summands.end(); ++i)
        r._summands.push_back(Integrate::integrate(*i, s));
    return r;
}

PatternMatches AddExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    std::list<Expression>::const_iterator i;
    std::list<std::list<int>>::iterator j;
    std::list<int>::iterator k;

    if (_summands.size() == 0)
        return l;
    if (_summands.size() == 1)
        return _summands.front().match(target, candidate);
    if (target.type() != type())
        return l;

    std::shared_ptr<AddExpr> sum = target.cast<AddExpr>();
    std::list<std::list<int>> thismatch;
    AddExpr rest(*this);
    rest._summands.pop_front();
    thismatch.push_back(std::list<int>()); // start with an empty sum

    for (i = sum->_summands.begin(); i != sum->_summands.end(); ++i) {
        for (j = thismatch.begin(); j != thismatch.end(); ++j) {
            std::list<int> s(*j);
            s.push_back(0);
            j->push_back(1);
            thismatch.insert(j, s);
        }
    }

    for (j = thismatch.begin(); j != thismatch.end(); ++j) {
        AddExpr s1, s2;
        for (k = j->begin(), i = sum->_summands.begin(); k != j->end() && i != sum->_summands.end(); ++i, ++k)
            if (*k)
                s1._summands.push_back(*i);
            else
                s2._summands.push_back(*i);
        if (s1._summands.size() != 0 && s2._summands.size() != 0) {
            PatternMatches l1 = _summands.front().match(s1, candidate);
            PatternMatches l2 = rest.match(s2, candidate);
            pattern_match_AND(l1, l2);
            pattern_match_OR(l, l1);
        }
    }

    return l;
}

PatternMatches AddExpr::match_parts(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l = target.match(*this, candidate);
    std::list<Expression>::const_iterator i;
    std::list<AddExpr>::iterator j;

    std::list<AddExpr> matchpart;
    matchpart.push_back(AddExpr()); // start with an empty sum

    for (i = _summands.begin(); i != _summands.end(); ++i) {
        PatternMatches lp = i->match_parts(target, candidate);
        pattern_match_OR(l, lp);
        for (j = matchpart.begin(); j != matchpart.end(); ++j) {
            AddExpr s(*j);
            s._summands.push_back(*i);
            if (s._summands.size() != 0 && s._summands.size() != _summands.size())
                matchpart.insert(j, s);
        }
    }

    // remove empty sum
    for (j = matchpart.begin(); j != matchpart.end(); ++j)
        if (j->_summands.size() == 0)
            break;
    if (j != matchpart.end())
        matchpart.erase(j);

    for (j = matchpart.begin(); j != matchpart.end(); ++j) {
        PatternMatches lp = target.match(*j, candidate);
        pattern_match_OR(l, lp);
    }

    return l;
}

Expression AddExpr::simplify() const {
    AddExpr r;
    // 1-element sum:  (a) -> a
    if (_summands.size() == 1)
        return _summands.front().simplify();

    // absorb sum of sums: a + (a + a) + a -> a + a + a + a
    for (auto i = _summands.begin(); i != _summands.end(); ++i) {
        Expression s = i->simplify();
        if (s.type() == typeid(AddExpr)) {
            std::shared_ptr<AddExpr> sum = s.cast<AddExpr>();
            r.summands().insert(r.summands().end(), sum->_summands.begin(), sum->_summands.end());
        } else
            r.summands().emplace_back(s);
    }
    // group common terms
    for (auto j = r.summands().begin(); j != r.summands().end();) {
        // numbers will be grouped later
        if (j->type() == typeid(NumericExpr)) {
            ++j;
            continue;
        }
        NumericExpr n(1);
        Expression j1 = *j;

        // the leading coefficient of products must be ignored in grouping comparisons
        if (j1.type() == typeid(ProductExpr)) {
            std::shared_ptr<ProductExpr> j2 = j1.cast<ProductExpr>();
            if (!j2->factors().empty() && j2->factors().front().type() == typeid(NumericExpr)) {
                // n = Number<void>(j2->factors().front());
                n = *j2->factors().front().cast<NumericExpr>();
                j2->factors().pop_front();
                j1 = j2->simplify();
            }
        }
        std::list<Expression>::iterator k;
        for (++(k = j); k != r.summands().end();) {
            // numbers will be grouped later
            if (k->type() == typeid(NumericExpr)) {
                ++k;
                continue;
            }

            Expression k1 = *k;
            NumericExpr coeff(1);
            // the leading coefficient of products must be ignored
            // in grouping comparisons

            if (k1.type() == typeid(ProductExpr)) {
                // make a copy of k1
                std::shared_ptr<ProductExpr> k2 = k1.cast<ProductExpr>();
                if (!k2->factors().empty() && k2->factors().front().type() == typeid(NumericExpr)) {
                    coeff = *k2->factors().front().cast<NumericExpr>();
                    k2->factors().pop_front();
                    k1 = *k2;
                }
            }
            if (j1.isEqual(k1)) {
                n = n + coeff;
                k = r.summands().erase(k);
            } else
                ++k;
        }
        if (n.isZero())
            j = r.summands().erase(j);
        else {
            *(j++) = (n * j1).simplify();
        }
    }
    // move numbers to the back
    NumericExpr n(0);
    for (auto j = r.summands().begin(); j != r.summands().end();) {
        if (j->type() == typeid(NumericExpr)) {
            n = n + *j->cast<NumericExpr>();
            j = r.summands().erase(j);
        } else
            ++j;
    }
    if (!n.isZero())
        r.summands().push_back(n.simplify());
    if (!r.summands().size())
        return Expression(0);
    if (r.summands().size() == 1)
        return r.summands().front();
    // return r;
    // apply sin^2+cos^2=1
    // Pattern sin2cos2(pow(sin(placeholder_1), 2) + pow(sin(placeholder_1), 2), 1);
    // Pattern sincos(sin(placeholder_1) * cos(placeholder_2) + cos(placeholder_2) * sin(placeholder_1),
    // sin(placeholder_1 + placeholder_2)); Pattern coscos(cos(placeholder_1) * cos(placeholder_2) + sin(placeholder_1)
    // * sin(placeholder_2), cos(placeholder_1 - placeholder_2)); Pattern cos2(pow(cos(placeholder_1),2) -
    // pow(sin(placeholder_1),2), cos(2*placeholder_1)); Pattern sin2(2 * sin(placeholder_1) * cos(placeholder_1),
    // sin(2*placeholder_1));

    std::list<Expression>::const_iterator sin_it = r._summands.end();
    std::list<Expression>::const_iterator cos_it = r._summands.end();
    Expression sin_expr;
    Expression cos_expr;
    for (auto it = r._summands.begin(); it != r._summands.end(); ++it) {
        if (it->type() == typeid(PowExpr)) {
            std::shared_ptr<PowExpr> p = it->cast<PowExpr>();
            if (p->base().type() == typeid(SinExpr) && p->power() == 2) {
                sin_it = it;
                sin_expr = *it;
            } else if (p->base().type() == typeid(CosExpr) && p->power() == 2) {
                cos_it = it;
                cos_expr = *it;
            }
        } else if (it->type() == typeid(ProductExpr)) {
            std::shared_ptr<ProductExpr> prod = it->cast<ProductExpr>();
            for (auto f_it = prod->factors().begin(); f_it != prod->factors().end(); ++f_it) {
                if (f_it->type() == typeid(PowExpr)) {
                    std::shared_ptr<PowExpr> p = f_it->cast<PowExpr>();
                    if (p->base().type() == typeid(SinExpr) && p->power() == 2) {
                        sin_it = it;
                        sin_expr = *f_it;
                    } else if (p->base().type() == typeid(CosExpr) && p->power() == 2) {
                        cos_it = it;
                        cos_expr = *f_it;
                    }
                }
            }
        }
    }
    if (sin_it != r._summands.end() && cos_it != r._summands.end()) {
        Expression sin_coeff = r.coeff(sin_expr);
        if (sin_coeff == r.coeff(cos_expr) && sin_coeff != 0) {
            // std::cout<<"sin_coeff="<<sin_coeff<<std::endl;
            r._summands.erase(sin_it);
            r._summands.erase(cos_it);
            return (sin_coeff + r).simplify();
        }
    }
    return r;
}

bool AddExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    AddExpr p = *e.cast<AddExpr>();

    std::list<Expression>::iterator j;

    if (_summands.size() != p.summands().size())
        return false;
    for (auto i = _summands.begin(); i != _summands.end(); ++i) {
        for (j = p.summands().begin(); j != p.summands().end() && *i != *j; ++j)
            ;
        if (j == p.summands().end())
            return false;
        p.summands().erase(j);
    }

    return true;
}

ProductExpr::ProductExpr(const Expression &e1, const Expression &e2) {
    if (e1.type() == typeid(ProductExpr)) {
        _factors = e1.cast<ProductExpr>()->_factors;
    } else {
        _factors.emplace_back(e1);
    }
    if (e2.type() == typeid(ProductExpr)) {
        std::shared_ptr<ProductExpr> expr = e2.cast<ProductExpr>();
        _factors.insert(_factors.end(), expr->_factors.begin(), expr->_factors.end());
    } else {
        _factors.emplace_back(e2);
    }
}

bool ProductExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    ProductExpr p = *e.cast<ProductExpr>();

    std::list<Expression>::iterator j;

    if (_factors.size() != p.factors().size())
        return false;
    for (auto i = _factors.begin(); i != _factors.end(); ++i) {
        for (j = p.factors().begin(); j != p.factors().end() && *i != *j; ++j)
            ;
        if (j == p.factors().end())
            return false;
        p.factors().erase(j);
    }

    return true;
}

Expression ProductExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (x.type() == type()) {
        std::shared_ptr<ProductExpr> prod = x.cast<ProductExpr>();
        // vector<T>::iterator has ordering comparisons
        // while list<T>::iterator does not
        std::list<Expression> u;
        std::vector<Expression> v;
        std::list<Expression>::const_iterator i;
        std::list<Expression>::const_iterator i1;
        std::vector<Expression>::iterator j, insert;
        std::list<std::vector<Expression>::iterator>::iterator k;
        // we store lists of locations (iterators) in v in the list l,
        // each list in l should describe a path of unique locations through v
        std::list<std::list<std::vector<Expression>::iterator>> l;
        std::list<std::list<std::vector<Expression>::iterator>>::iterator li;

        // expand positive integer powers to match each factor individually
        for (i = prod->_factors.begin(); i != prod->_factors.end(); ++i) {
            if (i->type() == typeid(PowExpr)) {
                std::shared_ptr<PowExpr> p = i->cast<PowExpr>();
                if (p->power().type() == typeid(NumericExpr) &&
                    p->power().cast<NumericExpr>()->numericType() == typeid(int)) {
                    int n = p->power().cast<NumericExpr>()->cast<int>();
                    if (n > 0) {
                        if (p->base().type() == typeid(ProductExpr)) {
                            std::shared_ptr<ProductExpr> pwp = p->base().cast<ProductExpr>();
                            for (int m = 0; m < n; ++m)
                                u.insert(u.end(), pwp->_factors.begin(), pwp->_factors.end());
                        } else
                            for (int m = 0; m < n; ++m)
                                u.push_back(p->base());
                    } else
                        u.push_back(*i);
                } else
                    u.push_back(*i);
            } else
                u.push_back(*i);
        }

        // expand positive integer powers to match each factor individually
        for (i1 = _factors.begin(); i1 != _factors.end(); ++i1) {
            if (i1->type() == typeid(PowExpr)) {
                std::shared_ptr<PowExpr> p = i1->cast<PowExpr>();
                if (p->power().type() == typeid(NumericExpr) &&
                    p->power().cast<NumericExpr>()->numericType() == typeid(int)) {
                    int n = p->power().cast<NumericExpr>()->cast<int>();
                    if (n > 0) {
                        if (p->base().type() == typeid(ProductExpr)) {
                            std::shared_ptr<ProductExpr> pwp = p->base().cast<ProductExpr>();
                            for (int m = 0; m < n; ++m)
                                v.insert(v.end(), pwp->_factors.begin(), pwp->_factors.end());
                        } else
                            for (int m = 0; m < n; ++m)
                                v.push_back(p->base());
                    } else
                        v.push_back(*i1);
                } else
                    v.push_back(*i1);
            } else
                v.push_back(*i1);
        }

        i = u.begin();

        // initialize each path in l to begin with the location
        // of the first factor of x (copied in p)
        // there could be none, one or many such paths
        for (j = v.begin(); j != v.end(); ++j)
            if (*j == *i) {
                l.push_back(std::list<std::vector<Expression>::iterator>());
                l.back().push_back(j);
            }

        // build each path by considering all possible
        // locations of subsequent factors of x and creating
        // all possible paths
        for (++i; i != u.end(); ++i) {
            std::list<std::list<std::vector<Expression>::iterator>> l2;
            for (j = v.begin(); j != v.end(); ++j)
                if (*j == *i)
                    for (li = l.begin(); li != l.end(); ++li)
                        if (std::find(li->begin(), li->end(), j) == li->end()) {
                            l2.push_back(*li);
                            l2.back().push_back(j);
                        }
            l = l2;
        }

        // erase paths that are too short
        for (li = l.begin(); li != l.end();)
            if (li->size() != u.size())
                li = l.erase(li);
            else
                ++li;

        // search for a path which may be substituted
        for (li = l.begin(); li != l.end(); ++li) {
            for (k = li->begin(); k != li->end(); ++k) {
                std::list<std::vector<Expression>::iterator>::iterator k1 = k;
                // when consecutive values are in the wrong order
                // check that they commute
                for (++(k1 = k); k1 != li->end(); ++k1)
                    if (*k1 < *k && !(*k)->isCommutative(**k1))
                        break;
                if (k1 != li->end())
                    break;
            }
            // values cannot commute to the right order
            if (k != li->end())
                continue;

            // try to find a position that all values
            // can commute to, and set that as the place for substitution
            for (insert = v.begin(); insert != v.end(); ++insert) {
                for (k = li->begin(); k != li->end(); ++k) {
                    std::vector<Expression>::iterator beg, end;
                    if (insert <= *k) {
                        beg = insert;
                        end = *k;
                    } else {
                        beg = *k + 1;
                        end = insert;
                    }
                    for (j = beg; j != end; ++j)
                        if (std::find(li->begin(), li->end(), j) == li->end() && !j->isCommutative(**k))
                            break;
                    if (j != end)
                        break;
                }
                if (k == li->end())
                    break;
            }
            if (insert != v.end())
                break;
        }

        // found a match
        if (li != l.end() && insert != v.end()) {
            ProductExpr resultl, resultr;

            // if the term did not play a role in the substitution just copy it
            for (j = v.begin(); j != insert; ++j)
                if (std::find(li->begin(), li->end(), j) == li->end()) {
                    if (j->isCommutative(x))
                        resultr._factors.push_back(*j);
                    else
                        resultl._factors.push_back(*j);
                }

            // perform the substitution
            resultl._factors.push_back(y);
            ++n;

            for (; j != v.end(); ++j)
                if (std::find(li->begin(), li->end(), j) == li->end())
                    resultr._factors.push_back(*j);

            return Expression(resultl) * resultr.substitute(x, y, n);
        }
    }
    // product does not contain expression for substitution
    // try to substitute in each factor
    ProductExpr p;
    for (auto i = _factors.begin(); i != _factors.end(); ++i)
        p._factors.push_back(i->substitute(x, y, n));
    return p;
}

Expression ProductExpr::coeff(const Expression &e) const {
    int c = 0;
    Expression result = substitute(e, 1, c);

    if (c != 1)
        return 0;

    if (e.type() == typeid(ProductExpr)) {
        std::shared_ptr<ProductExpr> p = e.cast<ProductExpr>();
        for (auto it = p->_factors.begin(); it != p->_factors.end(); ++it) {
            // numbers always substitute successfully
            if (it->type() != typeid(NumericExpr))
                result.substitute(*it, 1, c);
            if (c != 1)
                return 0;
        }
    }

    if (e.type() == typeid(PowExpr)) {
        std::shared_ptr<PowExpr> p = e.cast<PowExpr>();
        // numbers always substitute successfully
        if (p->base().type() != typeid(NumericExpr))
            result.substitute(p->base(), 1, c);
        if (c != 1)
            return 0;
    }

    if (e * result == *this)
        return result;

    return 0;
}

double ProductExpr::eval(Enviroment &env) {
    double result = 1;
    for (auto &expr : _factors) {
        result *= expr.eval(env);
    }
    return result;
}

std::string ProductExpr::toLatex() const {
    std::string res;
    int i = 0;
    for (auto it = _factors.begin(); it != _factors.end(); ++it, ++i) {
        // res += "{" + it->toLatex() + "}";
        res += it->toLatex();
        if (i < _factors.size() - 1)
            res += "*";
    }
    return res;
}

Expression ProductExpr::diff(const Symbol &s) const {
    if (!_factors.size())
        return 0;
    if (_factors.size() == 1) {
        return _factors.front().diff(s);
    }
    Expression e;
    for (auto i = _factors.begin(); i != _factors.end(); ++i) {
        ProductExpr tmp;
        for (auto j = _factors.begin(); j != _factors.end(); ++j) {
            if (i != j)
                tmp._factors.emplace_back(*j);
        }
        e += i->diff(s) * tmp;
    }
    return e;
}

Expression ProductExpr::integrate(const Symbol &s) const {
    int count = 0;
    std::list<Expression>::const_iterator i1;

    for (auto i = _factors.begin(); i != _factors.end(); ++i)
        if (i->diff(s) != 0) {
            ++count;
            i1 = i;
        }

    if (count == 1) {
        ProductExpr p;
        for (auto i = _factors.begin(); i != _factors.end(); ++i)
            if (i == i1)
                p._factors.push_back(Integrate::integrate(*i, s));
            else
                p._factors.push_back(*i);
        return p;
    }

    if (count == 0)
        return s * (*this);
    // return Integral(*this, s);
    return Integrate::integrate(*this, s);
}

PatternMatches ProductExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    std::list<Expression>::const_iterator i, i1;
    std::list<std::list<int>>::iterator j;
    std::list<int>::iterator k, k1;

    if (_factors.size() == 0)
        return l;
    if (_factors.size() == 1)
        return _factors.front().match(target, candidate);
    if (target.type() != type())
        return l;

    std::shared_ptr<ProductExpr> prod = target.cast<ProductExpr>();
    std::list<std::list<int>> thismatch;
    ProductExpr rest(*this);
    rest._factors.pop_front();
    thismatch.push_back(std::list<int>()); // start with an empty product

    for (i = prod->_factors.begin(); i != prod->_factors.end(); ++i) {
        for (j = thismatch.begin(); j != thismatch.end(); ++j) {
            std::list<int> s(*j);
            s.push_back(0);
            j->push_back(1);
            thismatch.insert(j, s);
        }
    }
    for (j = thismatch.begin(); j != thismatch.end(); ++j) {
        ProductExpr p1, p2;
        for (k = j->begin(), i = prod->_factors.begin(); k != j->end() && i != prod->_factors.end(); ++i, ++k)
            if (*k)
                p1._factors.push_back(*i);
            else {
                for (k1 = k, i1 = i; k1 != j->end() && i1 != prod->_factors.end(); ++i1, ++k1)
                    if ((*k ^ *k1) && !i->isCommutative(*i1))
                        break;
                if (k1 == j->end())
                    p2._factors.push_back(*i);
                else
                    break;
            }
        if (k == j->end() && p1._factors.size() != 0 && p2._factors.size() != 0) {
            PatternMatches l1 = _factors.front().match(p1, candidate);
            PatternMatches l2 = rest.match(p2, candidate);
            pattern_match_AND(l1, l2);
            pattern_match_OR(l, l1);
        }
    }
    return l;
}

PatternMatches ProductExpr::match_parts(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l = target.match(*this, candidate);
    std::list<Expression>::iterator i, i1, i2;
    std::list<std::list<int>>::iterator j;
    std::list<int>::iterator k, k1, k2;

    std::list<std::list<int>> matchpart;
    matchpart.push_back(std::list<int>()); // start with an empty product

    ProductExpr pr(*this);

    for (i = pr._factors.begin(); i != pr._factors.end(); ++i)
        if (i->type() == typeid(PowExpr)) {
            std::shared_ptr<PowExpr> pw = i->cast<PowExpr>();
            if (pw->power().type() == typeid(NumericExpr) &&
                pw->power().cast<NumericExpr>()->numericType() == typeid(int)) {
                int s;
                int t = pw->power().cast<NumericExpr>()->cast<int>();
                if (t > 0)
                    *i = pw->base();
                if (i->type() == typeid(ProductExpr)) {
                    std::shared_ptr<ProductExpr> pwp = i->cast<ProductExpr>();
                    for (s = t - 1; t > 0 && s > 0; s--)
                        pr._factors.insert(i, pwp->_factors.begin(), pwp->_factors.end());
                } else
                    for (s = t - 1; t > 0 && s > 0; s--)
                        pr._factors.insert(i, *i);
            }
        }

    for (i = pr._factors.begin(); i != pr._factors.end(); ++i) {
        PatternMatches lp = i->match_parts(target, candidate);
        pattern_match_OR(l, lp);
        for (j = matchpart.begin(); j != matchpart.end(); ++j) {
            std::list<int> s(*j);
            s.push_back(0);
            j->push_back(1);
            matchpart.insert(j, s);
        }
    }

    for (j = matchpart.begin(); j != matchpart.end(); ++j) {
        ProductExpr p1, p2;
        for (k = j->begin(), i = pr._factors.begin(); k != j->end() && i != pr._factors.end(); ++i, ++k)
            if (*k)
                p1._factors.push_back(*i);
            else
                p2._factors.push_back(*i);

        for (k = j->begin(), i = pr._factors.begin(); k != j->end() && i != pr._factors.end(); ++i, ++k) {
            for (k1 = j->begin(), i1 = pr._factors.begin(); k1 != k && i1 != i; ++i1, ++k1)
                if (*k == *k1) {
                    for (k2 = j->begin(), i2 = pr._factors.begin(); k2 != k && i2 != i; ++i2, ++k2)
                        if (*k1 != *k2 && !i1->isCommutative(*i2))
                            break;
                    if (k2 != k)
                        break;
                }
            if (k1 == k)
                break;
            for (++(k1 = k), ++(i1 = i); k1 != j->end() && i1 != pr._factors.end(); ++i1, ++k1)
                if (*k != *k1) {
                    for (k2 = j->begin(), i2 = pr._factors.begin(); k2 != k && i2 != i; ++i2, ++k2)
                        if (*k1 != *k2 && !i1->isCommutative(*i2))
                            break;
                    if (k2 != k)
                        break;
                }
            if (k1 == k)
                break;
        }
        if (k != j->end()) {
            if (p1._factors.size() != 0)
                pattern_match_OR(l, target.match(p1, candidate));
            if (p2._factors.size() != 0)
                pattern_match_OR(l, target.match(p2, candidate));
        }
    }
    return l;
}

Expression ProductExpr::simplify() const {
    std::list<Expression>::const_iterator i;
    std::list<Expression>::iterator j, k, k1;
    ProductExpr r;

    // 1-element product:  (a) -> a
    if (_factors.size() == 1)
        return _factors.front().simplify();

    for (i = _factors.begin(); i != _factors.end(); ++i) {
        // absorb product of product: a * (a * a) * a -> a * a * a * a
        Expression e = i->simplify();
        if (e.type() == typeid(ProductExpr)) {
            std::shared_ptr<ProductExpr> product = e.cast<ProductExpr>();
            r._factors.insert(r._factors.end(), product->_factors.begin(), product->_factors.end());
        } else
            r._factors.emplace_back(e);
    }

    // if any matrices appear in the product,
    // pull everything (commutative) into the matrix
    // SymbolicMatrix m(1,1,1);
    // for(j = r._factors.begin(); j != r._factors.end();) {
    //     // found a matrix
    //     if(j->type() == typeid(SymbolicMatrix)) {
    //         int br = 0;
    //         std::list<Expression>::iterator k;
    //         m = j->get<SymbolicMatrix>();
    //         // some terms preceding the matrix must be brought in from the left
    //         k = j;
    //         if(j != r._factors.begin())
    //             for(k-- ; 1;) {
    //                 // this is the last element so end the loop
    //                 if (k == r._factors.begin())
    //                     br = 1;
    //                 // only multiply with elements that commute, i.e. "scalars"
    //                 if (k->commute(m)) {
    //                     m = *k * m;
    //                     k1 = k;
    //                     if(k != r._factors.begin())
    //                         k--;
    //                     r._factors.erase(k1);
    //                 }
    //                 else
    //                     br = 1;
    //                 if (br)
    //                     break;
    //             }
    //             // some terms following the matrix must be brought in from the right
    //             k = j;
    //             for (++k; k != r._factors.end();)
    //                 // multiply matrices with matrices
    //                 if (k->type() == typeid(SymbolicMatrix)) {
    //                     m = m * k->get<SymbolicMatrix>();
    //                     k = r._factors.erase(k);
    //                 }
    //                 // only multiply with elements that commute, i.e. "scalars"
    //                 else if (k->commute(m)) {
    //                     m = m * *k;
    //                     k = r._factors.erase(k);
    //                 }
    //                 else
    //                     break;

    //             // set *j to the resulting matrix
    //             *j = m.simplify();
    //             // set j to the next element after the last non-commuting element
    //             j = k;
    //     }
    //     else
    //         ++j;
    // }

    // group common terms
    for (j = r._factors.begin(); j != r._factors.end(); ++j) {
        // numbers will be grouped later
        if (j->type() == typeid(NumericExpr))
            continue;

        Expression n(1);
        Expression j1 = *j;

        // the exponent in products must be ignored in grouping comparisons
        if (j1.type() == typeid(PowExpr)) {
            std::shared_ptr<PowExpr> j2 = j1.cast<PowExpr>();
            n = j2->power();
            j1 = j2->base();
        }

        for (++(k = j); k != r._factors.end() && j->isCommutative(*k);) {
            // numbers will be grouped later
            if (k->type() == typeid(NumericExpr)) {
                ++k;
                continue;
            }

            Expression k1 = *k;
            Expression power(1);
            // the exponent in products must be ignored in grouping comparisons
            if (k1.type() == typeid(PowExpr)) {
                std::shared_ptr<PowExpr> k2 = k1.cast<PowExpr>();
                power = k2->power();
                k1 = k2->base();
            }
            if (j1.isEqual(k1)) {
                n = n + power;
                k = r._factors.erase(k);
            } else
                ++k;
        }
        if (n == 0)
            *j = 1;
        else if (n == 1)
            *j = j1;
        else {
            *j = (j1 ^ n).simplify();
        }
    }
    // move numbers to the front
    NumericExpr n(1);
    for (j = r._factors.begin(); j != r._factors.end();) {
        if (j->type() == typeid(NumericExpr)) {
            n = n * (*j->cast<NumericExpr>());
            if (n.isZero())
                return 0;
            j = r._factors.erase(j);
        } else
            ++j;
    }
    if (!n.isOne())
        r._factors.push_front(n.simplify());
    if (!r._factors.size())
        return 1;
    if (r._factors.size() == 1)
        return r._factors.front();
    return r;
}

bool NumericExpr::isZero() const { return value == Math::Number(0); }
bool NumericExpr::isOne() const { return value == Math::Number(1); }
bool NumericExpr::isNegative() const { return value < Math::Number(0); }

Expression NumericExpr::coeff(const Expression &e) const {
    if (e.type() != typeid(NumericExpr))
        return 0;
    return *this / *e.cast<NumericExpr>();
}

bool NumericExpr::isEqual(const Expression &e) const {
    if (e.type() != typeid(NumericExpr))
        return false;
    return *this == *e.cast<NumericExpr>();
}

std::string NumericExpr::toLatex() const { return value.to_string(); }

Expression NumericExpr::simplify() const { return *this; }

Expression NumericExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (x == *this) {
        ++n;
        return y;
    }
    return *this;
}

Expression NumericExpr::integrate(const Symbol &s) const { return s * *this; }

NumericExpr &NumericExpr::operator-() {
    value = -value;
    return *this;
}

NumericExpr NumericExpr::operator+(const NumericExpr &expr) const { return NumericExpr(value + expr.value); }

NumericExpr &NumericExpr::operator+=(const NumericExpr &expr) {
    *this = *this + expr;
    return *this;
}

NumericExpr NumericExpr::operator-(const NumericExpr &expr) const { return NumericExpr(value - expr.value); }

NumericExpr &NumericExpr::operator-=(const NumericExpr &expr) {
    *this = *this - expr;
    return *this;
}

NumericExpr NumericExpr::operator*(const NumericExpr &expr) const { return NumericExpr(value * expr.value); }

NumericExpr &NumericExpr::operator*=(const NumericExpr &expr) {
    *this = *this * expr;
    return *this;
}

NumericExpr NumericExpr::operator/(const NumericExpr &expr) const { return NumericExpr(value / expr.value); }

NumericExpr &NumericExpr::operator/=(const NumericExpr &expr) {
    *this = *this / expr;
    return *this;
}
bool NumericExpr::operator==(const NumericExpr &expr) const { return value == expr.value; }
bool NumericExpr::operator>(const NumericExpr &expr) { return value > expr.value; }

bool NumericExpr::operator<(const NumericExpr &expr) { return value < expr.value; }

bool NumericExpr::operator>=(const NumericExpr &expr) { return *this > expr || *this == expr; }

bool NumericExpr::operator<=(const NumericExpr &expr) { return *this < expr || *this == expr; }

Expression NumericExpr::operator+(const Expression &expr) const { return AddExpr(*this, expr); }

Expression NumericExpr::operator-(const Expression &expr) const { return AddExpr(*this, -expr); }

Expression NumericExpr::operator*(const Expression &expr) const { return ProductExpr(*this, expr); }

Expression NumericExpr::operator/(const Expression &expr) const { return ProductExpr(*this, 1 / expr); }

Expression Symbol::simplify() const { return *this; }

Expression Symbol::substitute(const Expression &x, const Expression &y, int &n) const {
    if (x == *this) {
        ++n;
        return y;
    }
    return *this;
}

bool Symbol::isEqual(const Expression &e) const {
    if (e.type() == typeid(AddExpr)) {
        std::shared_ptr<AddExpr> expr = e.cast<AddExpr>();
        if (expr->summands().size() != 1)
            return false;
        return isEqual(*expr->summands().begin());
    }
    if (e.type() == typeid(ProductExpr)) {
        std::shared_ptr<ProductExpr> expr = e.cast<ProductExpr>();
        if (expr->factors().size() != 1)
            return false;
        return isEqual(*expr->factors().begin());
    }
    if (e.type() != typeid(Symbol))
        return false;
    if (var_name == e.cast<Symbol>()->var_name)
        return true;
    return false;
}

PatternMatches Symbol::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    std::list<Expression>::const_iterator i, j;
    Expression self(*this);

    if (type() == typeid(Symbol) && find(candidate.begin(), candidate.end(), self) != candidate.end())
        pattern_match_OR(l, Equation(self, target));

    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }
    return l;
}

Expression Symbol::diff(const Symbol &s) const {
    if (s.var_name == var_name) {
        return 1;
    } else if (hasDepend(s)) {
        return DeriveExpr(*this, s);
    } else {
        return 0;
    }
}

Expression Symbol::integrate(const Symbol &s) const {
    if (diff(s) == 0)
        return s * *this;
    else
        return s * s / 2;
}

Expression::Expression(const BaseExpr &e) { expr = e.clone(); }

Expression::Expression(const Expression &e) { *this = e; }

const std::type_info &Expression::type() const { return expr->type(); }

std::string Expression::to_string() const { return expr->to_string(); }

std::string Expression::toLatex() const { return expr->toLatex(); }

bool Expression::isEqual(const Expression &e) const { return expr->isEqual(e); }

double Expression::eval(Enviroment &env) { return expr->eval(env); }

Expression Expression::simplify() const { return expr->simplify(); }

Expression Expression::substitute(const Expression &x, const Expression &y, int &n) const {
    return expr->substitute(x, y, n);
}

Expression Expression::coeff(const Expression &e) const { return expr->coeff(e).simplify(); }

Expression Expression::diff(const Symbol &s, int degree) const {
    Expression e;
    BaseExpr *ptr = expr.get();
    while (degree--) {
        e = ptr->diff(s);
        ptr = e.expr.get();
    }
    return e.simplify();
}

Expression Expression::integrate(const Symbol &s, int degree) const {
    // Expression e;
    // BaseExpr *ptr = expr.get();
    // while (degree--) {
    //     e = ptr->integrate(s);
    //     ptr = e.expr.get();
    // }
    // return e;
    return expr->integrate(s);
}

PatternMatches Expression::match(const Expression &target, const std::list<Expression> &candidate) const {
    return expr->match(target, candidate);
}

PatternMatches Expression::match_parts(const Expression &target, const std::list<Expression> &candidate) const {
    return expr->match_parts(target, candidate);
}

Expression Expression::operator-() const { return ProductExpr(-1, *this); }

Expression &Expression::operator=(const Expression &e) {
    expr = e.expr->clone();
    return *this;
}

Expression Expression::operator+(const Expression &e) const {
    return (expr == nullptr) ? e.simplify() : AddExpr(*this, e).simplify();
}

Expression Expression::operator-(const Expression &e) const {
    return (expr == nullptr) ? (-e).simplify() : AddExpr(*this, -e).simplify();
}

Expression Expression::operator*(const Expression &e) const {
    return (expr == nullptr) ? e.simplify() : ProductExpr(*this, e).simplify();
}

Expression Expression::operator/(const Expression &e) const {
    return (expr == nullptr) ? e.simplify() : ProductExpr(*this, PowExpr(e, -1)).simplify();
}

Expression Expression::operator^(const Expression &e) const {
    return (expr == nullptr) ? e.simplify() : PowExpr(*this, e).simplify();
}

Expression &Expression::operator+=(const Expression &e) {
    if (expr == nullptr) {
        expr = e.simplify().expr;
    } else
        expr = AddExpr(*this, e).simplify().expr;
    return *this;
}

Expression &Expression::operator-=(const Expression &e) {
    if (expr == nullptr) {
        expr = (-e).simplify().expr;
    } else
        expr = AddExpr(*this, -e).simplify().expr;
    return *this;
}

Expression &Expression::operator*=(const Expression &e) {
    if (expr == nullptr) {
        expr = e.simplify().expr;
    } else
        expr = ProductExpr(*this, e).simplify().expr;
    return *this;
}

Expression &Expression::operator/=(const Expression &e) {
    if (expr == nullptr) {
        expr = e.simplify().expr;
    } else
        expr = ProductExpr(*this, 1 / e).simplify().expr;
    return *this;
}

bool Expression::operator==(const Expression &e) const { return expr->isEqual(e); }

bool Expression::operator==(double val) const { return *this == Expression(val); }

bool Expression::operator!=(const Expression &e) const { return !expr->isEqual(e); }

bool Expression::operator>(const Expression &e) const { return true; }

bool Expression::operator<(const Expression &e) const { return true; }

bool Expression::operator>=(const Expression &e) const { return true; }

bool Expression::operator<=(const Expression &e) const { return true; }

Expression &Expression::operator=(const Symbol &s) {
    expr = std::make_shared<Symbol>(s);
    return *this;
}
Expression Expression::operator+(const Symbol &s) const { return AddExpr(*this, s).simplify(); }

Expression Expression::operator-(const Symbol &s) const { return AddExpr(*this, -Expression(s)).simplify(); }

Expression Expression::operator*(const Symbol &s) const { return ProductExpr(*this, s).simplify(); }

Expression Expression::operator/(const Symbol &s) const { return ProductExpr(*this, 1 / s).simplify(); }

Expression Expression::operator^(const Symbol &s) const { return PowExpr(*this, s).simplify(); }

Expression &Expression::operator+=(const Symbol &s) {
    if (expr == nullptr) {
        expr = std::make_shared<Symbol>(s);
    } else
        expr = AddExpr(*this, s).simplify().expr;
    return *this;
}

Expression &Expression::operator-=(const Symbol &s) {
    if (expr == nullptr) {
        expr = (-Expression(s)).expr;
    } else
        expr = AddExpr(*this, -Expression(s)).simplify().expr;
    return *this;
}

Expression &Expression::operator*=(const Symbol &s) {
    if (expr == nullptr) {
        expr = std::make_shared<Symbol>(s);
    } else
        expr = ProductExpr(*this, s).simplify().expr;
    return *this;
}

Expression &Expression::operator/=(const Symbol &s) {
    if (expr == nullptr) {
        expr = std::make_shared<Symbol>(s);
    } else
        expr = ProductExpr(*this, 1 / s).simplify().expr;
    return *this;
}

Expression &Expression::operator+=(const NumericExpr &n) {
    if (expr == nullptr) {
        expr = n.clone();
    } else
        expr = AddExpr(*this, n).simplify().expr;
    return *this;
}

} // namespace Symbolic
} // namespace Vernon