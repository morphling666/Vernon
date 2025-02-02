#ifndef EXPRESSION_H
#define EXPRESSION_H

#include "numeric.h"
#include <Eigen/Eigen>
#include <any>
#include <atomic>
#include <iostream>
#include <string>
#include <unordered_set>
#include <vector>

namespace Vernon {
namespace Symbolic {

class Expression;
class BaseExpr;
class Enviroment;
class Symbol;
class NumericExpr;
class Equation;
typedef std::list<Equation> Equations;
typedef std::list<Equations> PatternMatches;
class SymbolicInterface {
public:
    virtual std::string to_string() const = 0;
    virtual std::string toLatex() const = 0;
    virtual Expression diff(const Symbol &s) const = 0;
    virtual Expression integrate(const Symbol &s) const = 0;
    virtual Expression simplify() const = 0;
    virtual double eval(Enviroment &env) = 0;
    virtual ~SymbolicInterface() {}
};

class Expression {
public:
    Expression() {}
    template <typename T, typename = typename std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression(T val);
    Expression(const BaseExpr &e);
    Expression(const Expression &e);
    Expression(Expression &&e) { expr = e.expr; }
    double eval(Enviroment &env);
    template <typename T> T get() const { return *(std::dynamic_pointer_cast<T>(expr)); }
    template <typename T> inline std::shared_ptr<T> cast() const { return std::dynamic_pointer_cast<T>(expr); }
    const std::type_info &type() const;
    bool isCommutative(const Expression &e) const { return true; }
    Expression coeff(const Expression &e) const;
    Expression diff(const Symbol &s, int degree = 1) const;
    Expression integrate(const Symbol &s, int degree = 1) const;
    Expression simplify() const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    bool isEqual(const Expression &e) const;
    std::string to_string() const;
    std::string toLatex() const;
    friend std::ostream &operator<<(std::ostream &output, const Expression &e) {
        output << e.to_string();
        return output;
    }
    // expression
    Expression operator-() const;
    Expression &operator=(const Expression &e);
    Expression &operator=(Expression &&e) {
        expr = e.expr;
        return *this;
    }
    Expression operator+(const Expression &e) const;
    Expression operator-(const Expression &e) const;
    Expression operator*(const Expression &e) const;
    Expression operator/(const Expression &e) const;
    Expression operator^(const Expression &e) const;
    Expression &operator+=(const Expression &e);
    Expression &operator-=(const Expression &e);
    Expression &operator*=(const Expression &e);
    Expression &operator/=(const Expression &e);
    bool operator==(double val) const;
    bool operator==(const Expression &e) const;
    bool operator!=(const Expression &e) const;
    bool operator>(const Expression &e) const;
    bool operator<(const Expression &e) const;
    bool operator>=(const Expression &e) const;
    bool operator<=(const Expression &e) const;
    // symbol
    Expression &operator=(const Symbol &s);
    Expression operator+(const Symbol &s) const;
    Expression operator-(const Symbol &s) const;
    Expression operator*(const Symbol &s) const;
    Expression operator/(const Symbol &s) const;
    Expression operator^(const Symbol &s) const;
    Expression &operator+=(const Symbol &s);
    Expression &operator-=(const Symbol &s);
    Expression &operator*=(const Symbol &s);
    Expression &operator/=(const Symbol &s);
    // numeric expr
    Expression &operator+=(const NumericExpr &n);
    // numeric value
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator+(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator-(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator*(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator/(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator^(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator+=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator-=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator*=(T val);
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression &operator/=(T val);

    ~Expression() {}

protected:
    std::shared_ptr<BaseExpr> expr;
};

class BaseExpr : public SymbolicInterface {
public:
    BaseExpr() {}
    double eval(Enviroment &env) { return 0; }
    virtual bool isEqual(const Expression &e) const { return false; }
    virtual std::shared_ptr<BaseExpr> clone() const { return std::make_shared<BaseExpr>(*this); }
    virtual Expression coeff(const Expression &e) const { return 0; }
    virtual Expression substitute(const Expression &x, const Expression &y, int &n) const {
        n = 0;
        return *this;
    }
    Expression simplify() const { return Expression{}; }
    Expression diff(const Symbol &s) const { return Expression{}; }
    Expression integrate(const Symbol &s) const { return Expression{}; };
    virtual PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    virtual PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    virtual const std::type_info &type() const { return typeid(*this); }
    std::string to_string() const { return ""; }
    std::string toLatex() const { return ""; }
    virtual ~BaseExpr() {}
};

enum SymbolKind { BinarySymbol, Continous };
class Symbol : public BaseExpr {
public:
    Symbol() {}
    Symbol(const std::string &name, const SymbolKind kind = Continous) : var_name(name), unique_id(getNextId(kind)) {}
    std::string to_string() const { return var_name; }
    void addDepend(const Symbol &s) { depends.insert(s.var_name); }
    bool hasDepend(const Symbol &s) const { return depends.find(s.var_name) != depends.end(); }
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<Symbol>(*this); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression simplify() const;
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env);
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    std::string toLatex() const { return var_name; }
    // symbol
    Expression operator+(const Symbol &s) const;
    Expression operator-(const Symbol &s) const;
    Expression operator*(const Symbol &s) const;
    Expression operator/(const Symbol &s) const;
    Expression operator^(const Symbol &s) const;
    // expression
    Expression operator+(const Expression &e) const;
    Expression operator-(const Expression &e) const;
    Expression operator*(const Expression &e) const;
    Expression operator/(const Expression &e) const;
    Expression operator^(const Expression &e) const;
    // numeric value
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator+(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator-(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator*(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator/(T val) const;
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator^(T val) const;

protected:
    size_t getNextId(SymbolKind kind) {
        static std::atomic<size_t> next_id(0);
        const size_t counter = next_id.fetch_add(1);
        // We'll assume that size_t is at least 8 bytes wide, so that we can pack the
        // counter into the lower 7 bytes of `id_` and the `Type` into the upper byte.
        return counter | (static_cast<size_t>(kind) << (7 * 8));
    }
    std::string var_name;
    size_t unique_id;
    std::unordered_set<std::string> depends;
};

class Enviroment {
public:
    Enviroment() {
        values["e"] = 2.71828;
        values["pi"] = 3.14159;
    }
    void assign(Symbol &s, double v) { values[s.to_string()] = v; }
    double getVal(Symbol &s) { return values[s.to_string()]; }
    bool has_symbol(const Symbol &s) {
        if (values.find(s.to_string()) == values.end())
            return false;
        return true;
    }

protected:
    std::unordered_map<std::string, std::shared_ptr<Symbol>> syms;
    std::unordered_map<std::string, double> values;
};
class AddExpr : public BaseExpr {
public:
    AddExpr() {}
    AddExpr(const Expression &e1, const Expression &e2);
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<AddExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env);
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    std::list<Expression> &summands() { return _summands; }
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    std::string to_string() const {
        std::string sum("(");
        int i = 0;
        for (auto &expr : _summands) {
            sum += expr.to_string();
            if (i != _summands.size() - 1)
                sum += " + ";
            ++i;
        }
        return sum + ")";
    }
    std::string toLatex() const;

protected:
    std::list<Expression> _summands;
};

class ProductExpr : public BaseExpr {
public:
    ProductExpr() {}
    ProductExpr(const Expression &e1, const Expression &e2);
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<ProductExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env);
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    Expression diff(const Symbol &s) const;
    Expression integrate(const Symbol &s) const;
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    Expression simplify() const;
    std::list<Expression> &factors() { return _factors; }
    std::string to_string() const {
        std::string product("(");
        int i = 0;
        for (auto &expr : _factors) {
            product += expr.to_string();
            if (i != _factors.size() - 1)
                product += " * ";
            ++i;
        }
        return product + ")";
    }
    std::string toLatex() const;

protected:
    std::list<Expression> _factors;
};

class NumericExpr : public BaseExpr {
public:
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> NumericExpr(T val) : value(val) {}
    NumericExpr(const Math::Number &n) : value(n) {}
    bool isZero() const;
    bool isOne() const;
    bool isNegative() const;
    bool isEqual(const Expression &e) const;
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<NumericExpr>(*this); }
    template <typename T> T cast() const { return value.cast<T>(); }
    Expression coeff(const Expression &e) const;
    Expression substitute(const Expression &x, const Expression &y, int &n) const;
    const std::type_info &numericType() const { return value.numericType(); }
    double eval(Enviroment &env) { return value.cast<double>(); }
    Expression diff(const Symbol &s) const { return 0; }
    Expression integrate(const Symbol &s) const;
    std::string to_string() const { return value.to_string(); }
    std::string toLatex() const;
    Expression simplify() const;
    NumericExpr operator+(const NumericExpr &expr) const;
    NumericExpr operator-(const NumericExpr &expr) const;
    NumericExpr operator*(const NumericExpr &expr) const;
    NumericExpr operator/(const NumericExpr &expr) const;
    NumericExpr &operator-();
    NumericExpr &operator+=(const NumericExpr &expr);
    NumericExpr &operator-=(const NumericExpr &expr);
    NumericExpr &operator*=(const NumericExpr &expr);
    NumericExpr &operator/=(const NumericExpr &expr);
    bool operator==(const NumericExpr &expr) const;
    bool operator>(const NumericExpr &expr);
    bool operator<(const NumericExpr &expr);
    bool operator>=(const NumericExpr &expr);
    bool operator<=(const NumericExpr &expr);

    Expression operator+(const Expression &expr) const;
    Expression operator-(const Expression &expr) const;
    Expression operator*(const Expression &expr) const;
    Expression operator/(const Expression &expr) const;

protected:
    Math::Number value;
};

template <typename T, typename> Expression Symbol::operator+(T val) const { return AddExpr(*this, val).simplify(); }

template <typename T, typename> Expression Symbol::operator-(T val) const { return AddExpr(*this, -val).simplify(); }

template <typename T, typename> Expression Symbol::operator*(T val) const { return ProductExpr(*this, val).simplify(); }

template <typename T, typename> Expression Symbol::operator/(T val) const {
    return ProductExpr(*this, 1 / val).simplify();
}

template <typename T, typename> Expression Symbol::operator^(T val) const {
    return (Expression(*this) ^ val).simplify();
    ;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Symbol &s) {
    return AddExpr(val, s).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Symbol &s) {
    return AddExpr(val, -Expression(s)).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Symbol &s) {
    return ProductExpr(val, s).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Symbol &s) {
    return (Expression(val) / Expression(s)).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Symbol &s) {
    return (Expression(val) ^ s).simplify();
}

template <typename T, typename> Expression::Expression(T val) { expr = std::make_shared<NumericExpr>(val); }

template <typename T, typename> Expression &Expression::operator=(T val) {
    expr = std::make_shared<NumericExpr>(val);
    return *this;
}

template <typename T, typename> Expression Expression::operator+(T val) const { return AddExpr(*this, val).simplify(); }

template <typename T, typename> Expression Expression::operator-(T val) const {
    return AddExpr(*this, -val).simplify();
}

template <typename T, typename> Expression Expression::operator*(T val) const {
    return ProductExpr(*this, val).simplify();
}

template <typename T, typename> Expression Expression::operator/(T val) const {
    return ProductExpr(*this, 1 / val).simplify();
}

template <typename T, typename> Expression Expression::operator^(T val) const {
    return (*this ^ Expression(val)).simplify();
}

template <typename T, typename> Expression &Expression::operator+=(T val) {
    if (expr == nullptr) {
        expr = std::make_shared<NumericExpr>(val);
    } else
        expr = AddExpr(*this, val).simplify().expr;
    return *this;
}

template <typename T, typename> Expression &Expression::operator-=(T val) {
    if (expr == nullptr) {
        expr = std::make_shared<NumericExpr>(-val);
    } else
        expr = AddExpr(*this, -val).simplify().expr;
    return *this;
}

template <typename T, typename> Expression &Expression::operator*=(T val) {
    if (expr == nullptr) {
        expr = std::make_shared<NumericExpr>(val);
    } else
        expr = ProductExpr(*this, val).simplify().expr;
    return *this;
}

template <typename T, typename> Expression &Expression::operator/=(T val) {
    if (expr == nullptr) {
        expr = std::make_shared<NumericExpr>(0.0);
    } else
        expr = ProductExpr(*this, 1.0 / val).simplify().expr;
    return *this;
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator+(T val, const Expression &e) {
    return AddExpr(val, e).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator-(T val, const Expression &e) {
    return AddExpr(val, -e).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator*(T val, const Expression &e) {
    return ProductExpr(val, e).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator/(T val, const Expression &e) {
    return ProductExpr(val, 1 / e).simplify();
}

template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>>
Expression operator^(T val, const Expression &e) {
    return (Expression(val) ^ e).simplify();
}

} // namespace Symbolic
} // namespace Vernon

#endif