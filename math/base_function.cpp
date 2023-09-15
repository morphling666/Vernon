// #include "formula.h"
// #include "base_function.h"
#include "integrate.h"

namespace std {

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, double index) {
    return Vernon::Symbolic::PowExpr(e, index);
}

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::NumericExpr &power) {
    return Vernon::Symbolic::PowExpr(e, power);
}

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::Expression &power) {
    return Vernon::Symbolic::PowExpr(e, power);
}

Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti) {
    return Vernon::Symbolic::LogExpr(Vernon::Symbolic::Symbol("e"), anti);
}

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::SinExpr(s); }
Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::SinExpr(e); }

Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::CosExpr(s); }
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::CosExpr(e); }

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::SinhExpr(s); }

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::SinhExpr(e); }

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::CoshExpr(s); }

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::CoshExpr(e); }

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::PowExpr(Vernon::Symbolic::Symbol("e"), s);
}

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PowExpr(Vernon::Symbolic::Symbol("e"), e);
}

Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::PowExpr(s, 0.5); }
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::PowExpr(e, 0.5); }

} // namespace std

namespace Vernon {
namespace Symbolic {

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::Expression &power) {
    return Vernon::Symbolic::PowExpr(e, power);
}

Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti) {
    return Vernon::Symbolic::LogExpr(Vernon::Symbolic::Symbol("e"), anti);
}

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::SinExpr(s); }
Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::SinExpr(e); }

Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::CosExpr(s); }
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::CosExpr(e); }

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::SinhExpr(s); }

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::SinhExpr(e); }

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::CoshExpr(s); }

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::CoshExpr(e); }

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::PowExpr(Vernon::Symbolic::Symbol("e"), s);
}

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::PowExpr(Vernon::Symbolic::Symbol("e"), e);
}

Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Symbol &s) { return Vernon::Symbolic::PowExpr(s, 0.5); }
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e) { return Vernon::Symbolic::PowExpr(e, 0.5); }

bool PowExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    PowExpr p = e.get<PowExpr>();
    return _base.isEqual(p._base) && _power.isEqual(p._power);
}

Expression PowExpr::simplify() const {
    std::list<Expression>::iterator i, j;
    Expression b = _base.simplify();
    Expression n = _power.simplify();
    if (n == 0)
        return Expression(1);
    if (n == 1)
        return b;
    if (b == 0)
        return Expression(0);
    if (b == 1)
        return Expression(1);
    if (b.type() == typeid(PowExpr)) {
        PowExpr p = b.get<PowExpr>();
        return (p._base ^ (p._power * n)).simplify();
    }
    if (b.type() == typeid(NumericExpr) && n.type() == typeid(NumericExpr)) {
        Enviroment env;
        double i = n.get<NumericExpr>().eval(env);
        double x = b.get<NumericExpr>().eval(env);
        double val = std::pow(x, i);
        return val;
    }
    if (n.type() == typeid(LogExpr)) {
        LogExpr l = n.get<LogExpr>();
        if (l.base().isEqual(b))
            return l.anti();
    }
    return PowExpr(b, n);
}

Expression PowExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression PowExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (x.type() == typeid(PowExpr)) {
        PowExpr p = x.get<PowExpr>();
        if (_base == p._base && _power.type() == typeid(NumericExpr) && _power.type() == typeid(NumericExpr) &&
            _power.get<NumericExpr>().numericType() == typeid(int) &&
            p._power.get<NumericExpr>().numericType() == typeid(int)) {
            int s = _power.get<NumericExpr>().cast<int>();
            int t = p._power.get<NumericExpr>().cast<int>();
            if ((s > 0) && (t > 0) && (s >= t)) {
                ++n;
                return PowExpr(_base, s - t).substitute(x, y, n) * y;
            }
        }
    }
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return PowExpr(_base.substitute(x, y, n), _power.substitute(x, y, n));
}
// PatternMatches Symbol::match(const Expression &s, const std::list<Expression> &p) const {
//     PatternMatches l;
//     std::list<Expression>::const_iterator i, j;

//     if((type() == typeid(Symbol) || type() == typeid(UniqueSymbol))
//         && find(p.begin(), p.end(), *this) != p.end())
//             pattern_match_OR(l, *this == s);

//     if(*this == s) {
//         pattern_match_TRUE(l);
//         return l;
//     }

//     if(type() == s.type()) {
//         CastPtr<Symbol> sym(s);
//         if(name == sym->name && commutes == sym->commutes &&
//             parameters.size() == sym->parameters.size())
//             for (i = parameters.begin(), j = sym->parameters.begin(); i != parameters.end(); ++i, ++j) {
//                 PatternMatches ls = i->match(*j,p);
//                 if(i == parameters.begin())
//                     pattern_match_OR(l, ls);
//                 else
//                     pattern_match_AND(l, ls);
//             }
//     }
//     return l;
// }

// PatternMatches Symbol::match_parts(const Symbolic &s, const list<Symbolic> &p) const {
//     PatternMatches l = s.match(*this, p);
//     std::list<Symbolic>::const_iterator i;

//     for(i = parameters.begin(); i != parameters.end(); ++i) {
//         PatternMatches ls = i->match_parts(s, p);
//         pattern_match_OR(l, ls);
//     }
//     return l;
// }
PatternMatches PowExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        PowExpr sym = target.get<PowExpr>();
        pattern_match_OR(l, _base.match(sym._base, candidate));
        pattern_match_AND(l, _power.match(sym._power, candidate));
    }
    return l;
}

PatternMatches PowExpr::match_parts(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Enviroment env;
    if (target.type() == typeid(PowExpr)) {
        PowExpr pw = target.get<PowExpr>();
        l = pw.base().match(_base, candidate);
        if (!l.empty() && _power.type() == typeid(NumericExpr) && pw.power().type() == typeid(NumericExpr)) {
            double s = _power.get<NumericExpr>().eval(env);
            double t = pw.power().get<NumericExpr>().eval(env);
            if ((s < 0) || (t < 0) || (s < t))
                pattern_match_FALSE(l);
        }
    }

    if (_power.type() == typeid(NumericExpr)) {
        int n = abs(_power.get<NumericExpr>().eval(env));
        ProductExpr pr;
        while (n--)
            pr.factors().insert(pr.factors().end(), _power);
        pattern_match_OR(l, pr.match_parts(target, candidate));
    }

    // pattern_match_OR(l, Symbol::match_parts(s, p));
    return l;
}

Expression PowExpr::diff(const Symbol &s) const {
    return (std::log(_base) * _power.diff(s) + (_power / _base) * _base.diff(s)) * Expression(*this);
}

Expression PowExpr::integrate(const Symbol &s) const {
    Expression self(*this);
    if (_base == s && _power.diff(s) == 0) {
        if (_power == -1)
            return std::log(_base);
        return (_base ^ (_power + 1)) / (_power + 1);
    }
    if (_base == Symbol("e") && _power == s)
        return self;
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

bool LogExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    LogExpr p = e.get<LogExpr>();
    return _base.isEqual(p._base) && _anti.isEqual(p._anti);
}

Expression LogExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression LogExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return LogExpr(_base.substitute(x, y, n), _anti.substitute(x, y, n));
}

Expression LogExpr::simplify() const {
    // log_b(n)
    Expression b = _base.simplify();
    Expression n = _anti.simplify();
    if (n == 1)
        return Expression(0);
    if (n == b)
        return Expression(0);
    if (n.type() == typeid(PowExpr)) {
        PowExpr p = n.get<PowExpr>();
        if (p.base() == b)
            return p.power();
    }
    if (b.type() == typeid(NumericExpr) && n.type() == typeid(NumericExpr)) {
        Enviroment env;
        double i = n.get<NumericExpr>().eval(env);
        double x = b.get<NumericExpr>().eval(env);
        double val = std::log(x) / std::log(i);
        return Expression(val);
    }
    return LogExpr(b, n);
}

PatternMatches LogExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        LogExpr sym = target.get<LogExpr>();
        pattern_match_OR(l, _base.match(sym._base, candidate));
        pattern_match_AND(l, _anti.match(sym._anti, candidate));
    }
    return l;
}

Expression LogExpr::diff(const Symbol &s) const {
    return (_base * _anti.diff(s) - _anti * Expression(*this) * _base.diff(s)) / (_base * _anti * std::log(_base));
}

Expression LogExpr::integrate(const Symbol &s) const {
    Expression self(*this);
    // int(log_a(x)) = (x ln(x) - x) / ln(a)
    if (_anti == s && _base.diff(s) == 0)
        return (_anti * self - _anti) / std::log(_base);
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

bool SinExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    SinExpr p = e.get<SinExpr>();
    return _param.isEqual(p._param);
}

Expression SinExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression SinExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return SinExpr(_param.substitute(x, y, n));
}

Expression SinExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return -Expression(SinExpr(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::sin(n.eval(env)));
    }
    return SinExpr(_param.simplify());
}

Expression SinExpr::diff(const Symbol &s) const { return _param.diff(s) * Expression(CosExpr(_param)); }

Expression SinExpr::integrate(const Symbol &s) const {
    Expression self(*this);
    if (_param == s)
        return -std::cos(s);
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

PatternMatches SinExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        SinExpr sym = target.get<SinExpr>();
        pattern_match_OR(l, _param.match(sym._param, candidate));
    }
    return l;
}

bool CosExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    CosExpr p = e.get<CosExpr>();
    return _param.isEqual(p._param);
}

Expression CosExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression CosExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return CosExpr(_param.substitute(x, y, n));
}

Expression CosExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return CosExpr(-n);
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::cos(n.eval(env)));
    }
    return CosExpr(_param.simplify());
}

Expression CosExpr::diff(const Symbol &s) const { return -_param.diff(s) * Expression(SinExpr(_param)); }

Expression CosExpr::integrate(const Symbol &s) const {
    Expression self(CosExpr(*this));
    if (_param == s)
        return std::sin(s);
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

PatternMatches CosExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        CosExpr sym = target.get<CosExpr>();
        pattern_match_OR(l, _param.match(sym._param, candidate));
    }
    return l;
}

bool SinhExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    SinhExpr p = e.get<SinhExpr>();
    return _param.isEqual(p._param);
}

Expression SinhExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression SinhExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return SinhExpr(_param.substitute(x, y, n));
}

Expression SinhExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return -Expression(SinhExpr(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::sinh(n.eval(env)));
    }
    return SinhExpr(_param.simplify());
}

Expression SinhExpr::diff(const Symbol &s) const { return _param.diff(s) * Expression(CoshExpr(_param)); }

Expression SinhExpr::integrate(const Symbol &s) const {
    Expression self(*this);
    if (_param == s)
        return std::cosh(s);
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

PatternMatches SinhExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        SinhExpr sym = target.get<SinhExpr>();
        pattern_match_OR(l, _param.match(sym._param, candidate));
    }
    return l;
}

bool CoshExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    CoshExpr p = e.get<CoshExpr>();
    return _param.isEqual(p._param);
}

Expression CoshExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e)
        return 1;
    return 0;
}

Expression CoshExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    return CoshExpr(_param.substitute(x, y, n));
}

Expression CoshExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return CoshExpr(-n);
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::cosh(n.eval(env)));
    }
    return CoshExpr(_param.simplify());
}

Expression CoshExpr::diff(const Symbol &s) const { return _param.diff(s) * Expression(SinhExpr(_param)); }

Expression CoshExpr::integrate(const Symbol &s) const {
    Expression self(*this);
    if (_param == s)
        return std::sinh(s);
    if (diff(s) == 0)
        return self * s;
    // return Integral(*this,s);
    return Integrate::integrate(self, s);
}

PatternMatches CoshExpr::match(const Expression &target, const std::list<Expression> &candidate) const {
    PatternMatches l;
    Expression self(*this);
    if (self == target) {
        pattern_match_TRUE(l);
        return l;
    }

    if (type() == target.type()) {
        CoshExpr sym = target.get<CoshExpr>();
        pattern_match_OR(l, _param.match(sym._param, candidate));
    }
    return l;
}

bool DeriveExpr::isEqual(const Expression &e) const {
    if (type() != e.type())
        return false;
    // make a copy of e
    DeriveExpr p = e.get<DeriveExpr>();
    return _expr.isEqual(p._expr) && _dep.isEqual(p._dep);
}

Expression DeriveExpr::coeff(const Expression &e) const {
    if (Expression(*this) == e) {
        return 1;
    }
    return 0;
}

Expression DeriveExpr::substitute(const Expression &x, const Expression &y, int &n) const {
    if (Expression(*this) == x) {
        ++n;
        return y;
    }
    // return DeriveExpr(_expr.substitute(x, y, n), _dep.substitute(x, y, n));
    return *this;
}

Expression DeriveExpr::simplify() const { return *this; }

Expression DeriveExpr::diff(const Symbol &s) const { return Expression{}; }

Expression DeriveExpr::integrate(const Symbol &s) const { return Expression{}; }

} // namespace Symbolic
} // namespace Vernon