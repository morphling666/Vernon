#pragma once
#ifndef VERNON_MATH_EXPRESSION_H
#define VERNON_MATH_EXPRESSION_H

#include "utils/option.hpp"
#include <array>
#include <symengine/basic.h>
#include <symengine/eval.h>
#include <symengine/expression.h>
#include <symengine/functions.h>
#include <symengine/matrix.h>
#include <symengine/monomials.h>
#include <symengine/solve.h>
#include <symengine/symbol.h>

namespace vernon::symbolic {

class Symbol;

class Expression : public SymEngine::Expression {
public:
    friend class Symbol;
    using SymEngine::Expression::Expression;
    Expression(const SymEngine::Expression &e) : SymEngine::Expression(e) {}
    Expression(SymEngine::Expression &&e) noexcept : SymEngine::Expression(std::move(e)) {}
    Expression &operator=(const SymEngine::Expression &e) {
        SymEngine::Expression::operator=(e);
        return *this;
    }
    Expression &operator=(SymEngine::Expression &&e) noexcept {
        SymEngine::Expression::operator=(std::move(e));
        return *this;
    }

    // Access symbols
    std::vector<Symbol> freeSymbols() const;
    /// \brief polynomial
    bool isPolynomial() const;
    /// \brief return degree if mononomial else return -1
    int totalDegree() const;
    /// \brief coefficient and expression
    std::vector<std::pair<Expression, double>> getCoefficientsDict() const;

    Expression coeff(const Expression &pattern) const;
    Expression substitute(const Expression &a, const Expression &b) const;
    /// \brief differentiate on symbol \param s with \param times order
    Expression diff(const Symbol &s, int times = 1) const;
    /// \brief integrate on symbol \param s
    Expression integrate(const Symbol &s, int times = 1) const;
    Expression simplify() const;
    std::string toLatex() const;

private:
    // Recursively collect all symbols in an expression
    void collectSymbols(const SymEngine::RCP<const SymEngine::Basic> &b,
                        std::set<SymEngine::RCP<const SymEngine::Symbol>, SymEngine::RCPBasicKeyLess> &symbols) const;
};

class Symbol : public Expression {
public:
    using Id = std::string;
    /** Supported types of symbolic variables. */
    enum class Type : uint8_t {
        Continuous,    ///< A CONTINUOUS variable takes a `double` value.
        Integer,       ///< An INTEGER variable takes an `int` value.
        Binary,        ///< A BINARY variable takes an integer value from {0, 1}.
        Boolean,       ///< A BOOLEAN variable takes a `bool` value.
        RandomUniform, ///< A random variable whose value will be drawn from
        ///< uniform real distributed ∈ [0,1).
        RandomGaussian, ///< A random variable whose value will be drawn from
        ///< mean-zero, unit-variance normal.
        RandomExponential, ///< A random variable whose value will be drawn from
        ///< exponential distribution with λ=1.
    };
    using Expression::Expression;
    // Symbol(const Expression &expr) : Expression(expr) {}
    Symbol(std::string name, Type type = Type::Continuous);

    [[nodiscard]] Id getId() const;

    static std::tuple<std::string, Type> parseFromId(const Symbol::Id &sym_id);

    [[nodiscard]] Type getType() const { return type_; }

    /// Checks the equality of two variables based on their ID values.
    [[nodiscard]] bool equalTo(const Symbol &v) const { return getId() == v.getId(); }

    const std::string &name() const { return sym_name_; }

private:
    static constexpr Option<std::string_view> enumToString(Type type) {
        size_t index = static_cast<size_t>(type);
        if (index < 7)
            return enum_strs[index];
        return std::nullopt; // invalid value
    }
    static constexpr Option<Type> stringToEnum(std::string_view str) {
        for (size_t i = 0; i < 7; ++i) {
            if (enum_strs[i] == str) {
                return static_cast<Type>(i);
            }
        }
        return std::nullopt; // invalid value
    }

    static constexpr std::array<std::string_view, 7> enum_strs = {
        "continuous", "integer", "binary", "boolean", "random_uniform", "random_gaussian", "random_Exponential"};
    std::string sym_name_;
    Type type_{Type::Continuous};
};

Expression pow(const Expression &base, const Expression &power);

Expression log(const Expression &anti);

Expression sin(const Expression &e);

Expression cos(const Expression &e);

Expression sinh(const Expression &e);

Expression cosh(const Expression &e);

Expression exp(const Expression &e);

Expression sqrt(const Expression &e);

} // namespace vernon::symbolic

// namespace std {

// vernon::symbolic::Expression pow(const vernon::symbolic::Expression &e, const vernon::symbolic::Expression &power);

// vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti);

// vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e);

// vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e);

// } // namespace std

#endif