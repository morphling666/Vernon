#ifndef BASE_FUNCTION_H
#define BASE_FUNCTION_H

#include "expression.h"

namespace std {

Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, double power);
Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::NumericExpr &power);
Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::Expression &power);
Vernon::Symbolic::Expression log(const Vernon::Symbolic::Expression &anti);

Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression sin(const Vernon::Symbolic::Expression &e);

Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression cos(const Vernon::Symbolic::Expression &e);

Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression sinh(const Vernon::Symbolic::Expression &e);

Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression cosh(const Vernon::Symbolic::Expression &e);

Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression exp(const Vernon::Symbolic::Expression &e);

Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Symbol &s);
Vernon::Symbolic::Expression sqrt(const Vernon::Symbolic::Expression &e);
} // namespace std

namespace Vernon {
namespace Symbolic {

class PowExpr : public BaseExpr {
public:
    template <typename T, typename = typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    PowExpr(const Expression &e1, T index) : _base(e1), _power(index) {}
    PowExpr(const Expression &e1, const Expression &index) : _base(e1), _power(index) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<PowExpr>(*this); }
    double eval(Enviroment &env) { return std::pow(_base.eval(env), _power.eval(env)); }
    Expression &base() { return _base; }
    Expression &power() { return _power; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "(" + _base.to_string() + " ^ " + _power.to_string() + ")"; }

protected:
    Expression _base;
    Expression _power;
};

class LogExpr : public BaseExpr {
public:
    LogExpr(const Expression &e1, const Expression &e2) : _base(e1), _anti(e2) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<LogExpr>(*this); }
    double eval(Enviroment &env) { return std::log(_anti.eval(env)) / std::log(_base.eval(env)); }
    Expression &base() { return _base; }
    Expression &anti() { return _anti; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "log_" + _base.to_string() + "(" + _anti.to_string() + ")"; }

protected:
    Expression _base;
    Expression _anti;
};

class SinExpr : public BaseExpr {
public:
    SinExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<SinExpr>(*this); }
    double eval(Enviroment &env) { return std::sin(_param.eval(env)); }
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "sin(" + _param.to_string() + ")"; }

protected:
    Expression _param;
};

class CosExpr : public BaseExpr {
public:
    CosExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<CosExpr>(*this); }
    double eval(Enviroment &env) { return std::cos(_param.eval(env)); }
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "cos(" + _param.to_string() + ")"; }

protected:
    Expression _param;
};

class SinhExpr : public BaseExpr {
public:
    SinhExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<SinhExpr>(*this); }
    double eval(Enviroment &env) { return std::sinh(_param.eval(env)); }
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "sinh(" + _param.to_string() + ")"; }

protected:
    Expression _param;
};

class CoshExpr : public BaseExpr {
public:
    CoshExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<CoshExpr>(*this); }
    double eval(Enviroment &env) { return std::sinh(_param.eval(env)); }
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return "cosh(" + _param.to_string() + ")"; }

protected:
    Expression _param;
};

} // namespace Symbolic
} // namespace Vernon

#endif