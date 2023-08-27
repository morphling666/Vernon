#ifndef EXPRESSION_H
#define EXPRESSION_H

#include <any>
#include <atomic>
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <string>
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
    virtual Expression diff(const Symbol &s) = 0;
    virtual Expression integrate(const Symbol &s) = 0;
    virtual Expression simplify() const = 0;
    virtual double eval(Enviroment &env) = 0;
    virtual ~SymbolicInterface() {}
};

enum SymbolKind { BinarySymbol, Continous };
class Symbol {
public:
    Symbol(const std::string &name, const SymbolKind kind = Continous) : var_name(name), unique_id(getNextId(kind)) {}
    std::string to_string() const { return var_name; }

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
};

class Enviroment {
public:
    Enviroment() {
        values["e"] = M_E;
        values["pi"] = M_PI;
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

class Expression {
public:
    Expression(const Symbol &s);
    template <typename T, typename = typename std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression(T val);
    Expression(const std::shared_ptr<BaseExpr> &e = nullptr) : expr(e) {}
    Expression(const Expression &e);
    double eval(Enviroment &env);
    template <typename T> T get() const { return *(std::dynamic_pointer_cast<T>(expr)); }
    const std::type_info &type() const;
    bool isCommutative(const Expression &e) const { return true; }
    Expression diff(const Symbol &s, int degree = 1);
    Expression integrate(const Symbol &s, int degree = 1) const;
    Expression simplify() const;
    Expression substitute(const Expression &x, const Expression &y, int &n) { return Expression{}; }
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    bool isEqual(const Expression &e) const;
    std::string to_string() const;
    Expression operator-() const;
    Expression &operator=(const Expression &e);
    Expression operator+(const Expression &e);
    Expression operator-(const Expression &e);
    Expression operator*(const Expression &e);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression operator*(T val);
    Expression operator*(Symbol &s);
    Expression operator/(const Expression &e) const;
    Expression operator^(const Expression &e) const;
    Expression &operator+=(const Expression &e);
    Expression &operator*=(const Expression &e);
    bool operator==(double val) const;
    bool operator==(const Expression &e) const;
    bool operator!=(const Expression &e) const;
    // operator +
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator+(Symbol &s, T val);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator+(T val, Symbol &s);
    friend Expression operator+(Expression &e1, Symbol &s);
    // operator *
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator*(Symbol &s, T val);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator*(T val, const Symbol &s);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator*(T val, const Expression &e);
    friend Expression operator*(NumericExpr &e1, Expression &e2);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator/(T val, const Expression &e);
    friend Expression operator^(const Symbol &s, const Expression &e);
    template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>>
    friend Expression operator^(const Symbol &s, T val);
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
    Expression simplify() const { return Expression{}; }
    Expression diff(const Symbol &s) { return Expression{}; }
    Expression integrate(const Symbol &s) { return Expression{}; };
    virtual PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    virtual PatternMatches match_parts(const Expression &target, const std::list<Expression> &candidate) const;
    virtual const std::type_info &type() const { return typeid(*this); }
    std::string to_string() const { return ""; }
    virtual ~BaseExpr() {}
};

class AddExpr : public BaseExpr {
public:
    AddExpr() {}
    AddExpr(const Expression &e1, const Expression &e2);
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<AddExpr>(*this); }
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env);
    std::list<Expression> &summands() { return _summands; }
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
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
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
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

protected:
    std::list<Expression> _factors;
};

class NumericExpr : public BaseExpr {
public:
    template <typename T> NumericExpr(T val) {
        using DT = std::decay_t<T>;
        DT tmp = val;
        value = tmp;
    }
    bool isZero() const;
    bool isOne() const;
    bool isNegative() const;
    bool isEqual(const Expression &e) const;
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<NumericExpr>(*this); }
    const std::type_info &numericType() const { return value.type(); }
    double eval(Enviroment &env) { return std::any_cast<double>(value); }
    Expression diff(const Symbol &s) { return Expression(std::make_shared<NumericExpr>(0.0)); }
    Expression integrate(const Symbol &s);
    std::string to_string() const { return std::to_string(std::any_cast<double>(value)); }
    Expression simplify() const;
    NumericExpr &operator=(const NumericExpr &expr);
    NumericExpr &operator-();
    NumericExpr operator+(const NumericExpr &expr);
    NumericExpr &operator+=(const NumericExpr &expr);
    NumericExpr operator-(const NumericExpr &expr);
    NumericExpr &operator-=(const NumericExpr &expr);
    NumericExpr operator*(const NumericExpr &expr);
    NumericExpr &operator*=(const NumericExpr &expr);
    NumericExpr operator/(const NumericExpr &expr) const;
    NumericExpr &operator/=(const NumericExpr &expr);
    bool operator==(const NumericExpr &expr) const;
    bool operator>(const NumericExpr &expr);
    bool operator<(const NumericExpr &expr);
    bool operator>=(const NumericExpr &expr);
    bool operator<=(const NumericExpr &expr);

protected:
    std::any value;
};

class VarExpr : public BaseExpr {
public:
    VarExpr(const Symbol &s) : sym(s) {}
    std::shared_ptr<BaseExpr> clone() const { return std::make_shared<VarExpr>(*this); }
    Expression simplify() const;
    PatternMatches match(const Expression &target, const std::list<Expression> &candidate) const;
    bool isEqual(const Expression &e) const;
    double eval(Enviroment &env) { return env.getVal(sym); }
    Expression diff(const Symbol &s);
    Expression integrate(const Symbol &s);
    std::string to_string() const { return sym.to_string(); }

protected:
    Symbol sym;
};

template <typename T, typename> Expression::Expression(T val) { expr = std::make_shared<NumericExpr>(val); }

template <typename T> Expression operator+(Symbol &s, T val) {
    Expression e(std::make_shared<AddExpr>(Expression(s), Expression(val)));
    return e;
}

template <typename T> Expression operator+(T val, Symbol &s) {
    Expression e(std::make_shared<AddExpr>(Expression(s), Expression(val)));
    return e;
}

template <typename T, typename std::enable_if_t<std::is_arithmetic_v<T>, T>> Expression Expression::operator*(T val) {
    return Expression(std::make_shared<ProductExpr>(*this, Expression(val)));
}

template <typename T> Expression operator*(Symbol &s, T val) {
    return Expression(std::make_shared<ProductExpr>(Expression(s), Expression(val)));
}

template <typename T> Expression operator*(T val, const Symbol &s) { return s * val; }

template <typename T> Expression operator*(T val, const Expression &e) { return e * val; }

template <typename T> Expression operator/(T val, const Expression &e) {
    Expression div = e ^ Expression(-1);
    return div * Expression(val);
}

template <typename T> Expression operator^(const Symbol &s, T val) { return Expression(s) ^ Expression(val); }

} // namespace Symbolic
} // namespace Vernon

#endif