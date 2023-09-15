#ifndef BASE_FUNCTION_H
#define BASE_FUNCTION_H

#include "expression.h"

namespace std {

// Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, double power);
// Vernon::Symbolic::Expression pow(const Vernon::Symbolic::Expression &e, const Vernon::Symbolic::NumericExpr &power);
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

class PowExpr : public BaseExpr {
public:
    template <typename T, typename = typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    PowExpr(const Expression &e1, T index) : _base(e1), _power(index) {}
    PowExpr(const Expression &e1, const Expression &index) : _base(e1), _power(index) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<PowExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::pow(_base.eval(env), _power.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &base() { return _base; }
    Expression &power() { return _power; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "(" + _base.to_string() + " ^ " + _power.to_string() + ")"; }
    std::string toLatex() const { return "{" + _base.toLatex() + "}^{" + _power.toLatex() + "}"; }

protected:
    Expression _base;
    Expression _power;
};

class LogExpr : public BaseExpr {
public:
    LogExpr(const Expression &e1, const Expression &e2) : _base(e1), _anti(e2) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<LogExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::log(_anti.eval(env)) / std::log(_base.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &base() { return _base; }
    Expression &anti() { return _anti; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "log_" + _base.to_string() + "(" + _anti.to_string() + ")"; }
    std::string toLatex() const { return "\\log_{" + _base.toLatex() + "}" + "{" + _anti.toLatex() + "}"; }

protected:
    Expression _base;
    Expression _anti;
};

class SinExpr : public BaseExpr {
public:
    SinExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<SinExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::sin(_param.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "sin(" + _param.to_string() + ")"; }
    std::string toLatex() const { return "\\sin(" + _param.toLatex() + ")"; }

protected:
    Expression _param;
};

class CosExpr : public BaseExpr {
public:
    CosExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<CosExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::cos(_param.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "cos(" + _param.to_string() + ")"; }
    std::string toLatex() const { return "\\cos(" + _param.toLatex() + ")"; }

protected:
    Expression _param;
};

class SinhExpr : public BaseExpr {
public:
    SinhExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<SinhExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::sinh(_param.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "sinh(" + _param.to_string() + ")"; }
    std::string toLatex() const { return "\\sinh(" + _param.toLatex() + ")"; }

protected:
    Expression _param;
};

class CoshExpr : public BaseExpr {
public:
    CoshExpr(const Expression &e1) : _param(e1) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<CoshExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return std::sinh(_param.eval(env)); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &param() { return _param; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "cosh(" + _param.to_string() + ")"; }
    std::string toLatex() const { return "\\cosh(" + _param.toLatex() + ")"; }

protected:
    Expression _param;
};

class DeriveExpr : public BaseExpr {
public:
    DeriveExpr(const Expression &e1, const Expression &e2) : _expr(e1), _dep(e2) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<DeriveExpr>(*this); }
    bool isEqual(const Expression &e) const;
    Expression coeff(const Expression &e) const;
    double eval(Enviroment &env) { return 0; }
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression &expr() { return _expr; }
    Expression &dep() { return _dep; }
    Expression simplify() const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return "d(" + _expr.to_string() + ")/d(" + _dep.to_string() + ")"; }
    std::string toLatex() const { return "\\partial{" + _expr.toLatex() + "}/\\partial{" + _dep.toLatex() + "}"; }

protected:
    Expression _expr;
    Expression _dep;
};

} // namespace Symbolic
} // namespace Vernon

#endif