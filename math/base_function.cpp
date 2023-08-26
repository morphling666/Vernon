#include "base_function.h"

namespace std {

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, double index) {
    Vernon::Symbolic::Expression res(std::make_shared<Vernon::Symbolic::PowExpr>(e, index));
    return res;
}

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::NumericExpr &power) {
    Vernon::Symbolic::Expression res(std::make_shared<Vernon::Symbolic::PowExpr>(
        e, Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::NumericExpr>(power))));
    return res;
}

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::Expression &power) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::PowExpr>(e, power));
}

Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti) {
    return Vernon::Symbolic::Expression(
        std::make_shared<Vernon::Symbolic::LogExpr>(Vernon::Symbolic::Expression(Vernon::Symbolic::Symbol("e")), anti));
}

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::SinExpr>(Vernon::Symbolic::Expression(s)));
}
Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::SinExpr>(e));
}

Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::CosExpr>(Vernon::Symbolic::Expression(s)));
}
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::CosExpr>(e));
}

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::SinhExpr>(Vernon::Symbolic::Expression(s)));
}

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::SinhExpr>(e));
}

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::CoshExpr>(Vernon::Symbolic::Expression(s)));
}

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::CoshExpr>(e));
}

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::PowExpr>(
        Vernon::Symbolic::Expression(Vernon::Symbolic::Symbol("e")), Vernon::Symbolic::Expression(s)));
}

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::PowExpr>(
        Vernon::Symbolic::Expression(Vernon::Symbolic::Symbol("e")), e));
}

Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Symbol &s) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::PowExpr>(Vernon::Symbolic::Expression(s), 0.5));
}
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e) {
    return Vernon::Symbolic::Expression(std::make_shared<Vernon::Symbolic::PowExpr>(e, 0.5));
}

} // namespace std

namespace Vernon {
namespace Symbolic {

Expression PowExpr::simplify() const {
    std::list<Expression>::iterator i, j;
    Expression b = _base.simplify();
    Expression n = _power.simplify();
    if (n == 0)
        return Expression(1.0);
    if (n == 1)
        return b;
    if (b == 0)
        return Expression(0.0);
    if (b == 1)
        return Expression(1.0);
    if (b.type() == typeid(PowExpr)) {
        PowExpr p = b.get<PowExpr>();
        return (p._base ^ (p._power * n)).simplify();
    }
    if (b.type() == typeid(NumericExpr) && n.type() == typeid(NumericExpr)) {
        Enviroment env;
        double i = n.get<NumericExpr>().eval(env);
        double x = b.get<NumericExpr>().eval(env);
        double val = std::pow(x, i);
        return Expression(val);
    }
    if (n.type() == typeid(LogExpr)) {
        LogExpr l = n.get<LogExpr>();
        if (l.base().isEqual(b))
            return l.anti();
    }
    return Expression(std::make_shared<PowExpr>(b, n));
}

Expression PowExpr::diff(const Symbol &s) {
    return (std::log(_base) * _power.diff(s) + (_power / _base) * _base.diff(s)) *
           Expression(std::make_shared<PowExpr>(*this));
}

Expression LogExpr::simplify() const {
    // log_b(n)
    Expression b = _base.simplify();
    Expression n = _anti.simplify();
    if (n == 1)
        return Expression(0.0);
    if (n == b)
        return Expression(0.0);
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
    return Expression(std::make_shared<LogExpr>(b, n));
}

Expression LogExpr::diff(const Symbol &s) {
    return (_base * _anti.diff(s) - _anti * Expression(std::make_shared<LogExpr>(*this)) * _base.diff(s)) /
           (_base * _anti * std::log(_base));
}

Expression SinExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return -Expression(std::make_shared<SinExpr>(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::sin(n.eval(env)));
    }
    return Expression(std::make_shared<SinExpr>(_param.simplify()));
}

Expression SinExpr::diff(const Symbol &s) { return _param.diff(s) * Expression(std::make_shared<CosExpr>(_param)); }

Expression CosExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return Expression(std::make_shared<CosExpr>(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::cos(n.eval(env)));
    }
    return Expression(std::make_shared<CosExpr>(_param.simplify()));
}

Expression CosExpr::diff(const Symbol &s) { return -_param.diff(s) * Expression(std::make_shared<SinExpr>(_param)); }

Expression SinhExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return -Expression(std::make_shared<SinhExpr>(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::sinh(n.eval(env)));
    }
    return Expression(std::make_shared<SinhExpr>(_param.simplify()));
}

Expression SinhExpr::diff(const Symbol &s) { return _param.diff(s) * Expression(std::make_shared<CoshExpr>(_param)); }

Expression CoshExpr::simplify() const {
    Expression n = _param.simplify();
    if (n.type() == typeid(ProductExpr)) {
        ProductExpr p = n.get<ProductExpr>();
        if (p.factors().front() == -1)
            return Expression(std::make_shared<CoshExpr>(-n));
    }
    if (n.type() == typeid(NumericExpr)) {
        Enviroment env;
        return Expression(std::cosh(n.eval(env)));
    }
    return Expression(std::make_shared<CoshExpr>(_param.simplify()));
}

Expression CoshExpr::diff(const Symbol &s) { return _param.diff(s) * Expression(std::make_shared<SinhExpr>(_param)); }

} // namespace Symbolic
} // namespace Vernon