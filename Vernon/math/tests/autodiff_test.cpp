#include "math/symbolic/expression.h"
#include "math/symbolic/symbolic.h"

#include <Eigen/Eigen>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon;
using SymType = symbolic::Symbol::Type;

TEST(SymbolicTest, Simplify) {
    symbolic::Symbol a("a", SymType::Continuous);
    symbolic::Symbol b("b", SymType::Continuous);
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    symbolic::Expression expr = a * 2.0 * b * 3.2;
    symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;
    // product 0
    symbolic::Expression zero = simplify * 0.0;
    std::cout << "expr str=" << zero.simplify() << std::endl;
    // std::cout << "expr val=" << zero.simplify().eval(env) << std::endl;
}

TEST(SymbolicTest, Differentiate) {
    using std::pow;
    using std::sin;

    symbolic::Symbol a("a", SymType::Continuous);
    symbolic::Symbol b("b", SymType::Continuous);
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    // symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    symbolic::Expression expr = sin(a * 2.0 + 3.2 + a + 3.1);
    // symbolic::Expression expr = std::exp(symbolic::Symbol("e"));
    symbolic::Expression power = a;
    symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;

    symbolic::Expression final = pow(simplify, power);
    std::cout << "expr str=" << final << std::endl;
    // std::cout << "expr val=" << final.eval(env) << std::endl;

    symbolic::Expression diff = final.diff(a);
    std::cout << "final derivation=" << diff << std::endl;
    // std::cout << "final derivation val=" << diff.eval(env) << std::endl;

    symbolic::Expression diff_simplify = diff.simplify();
    std::cout << "final derivation simpilfy=" << diff_simplify << std::endl;
    // std::cout << "final derivation val=" << diff_simplify.eval(env) << std::endl;
    std::cout << "final derivation latex=" << diff_simplify.toLatex() << std::endl;
}

TEST(SymbolicTest, Integrate) {
    using std::pow;

    symbolic::Symbol a("a", SymType::Continuous);
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    symbolic::Expression poly = pow(a, 3);
    std::cout << "poly str=" << poly << std::endl;
    // std::cout << "poly val=" << poly.eval(env) << std::endl;
    symbolic::Expression integ = poly.integrate(a);
    std::cout << "poly integral=" << integ.simplify() << std::endl;
    // std::cout << "poly integral val=" << integ.eval(env) << std::endl;
}

TEST(SymbolicTest, MatrixSymbol) {
    Eigen::Vector3s a = symbolic::makeVectorSymbol<3>("a");
    Eigen::Vector3s b = symbolic::makeVectorSymbol<3>("b");
    Eigen::Vector3e c(a.x(), a.y(), a.z());
    Eigen::Vector3e d(b.x(), b.y(), b.z());
    std::cout << "cwise product:" << std::endl;
    Eigen::Vector3e e = c.cwiseProduct(d);
    std::cout << e << std::endl;
    std::cout << "product:" << std::endl;
    Eigen::Matrix3e f = c * d.transpose();
    std::cout << f << std::endl;
    std::cout << "add:" << std::endl;
    Eigen::Vector3e g = c + d;
    std::cout << g << std::endl;
    std::cout << "sub:" << std::endl;
    Eigen::Vector3e h = c - d;
    std::cout << h << std::endl;
}

TEST(SymbolicTest, Coeff) {
    symbolic::Symbol a("a", SymType::Continuous);
    symbolic::Symbol b("b", SymType::Continuous);
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    expr = expr.simplify();
    // symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // symbolic::Expression expr = std::exp(symbolic::Symbol("e"));
    std::cout << "expr=" << expr << std::endl;
    symbolic::Expression subs = expr.substitute(a, b);
    std::cout << "subs=" << subs << std::endl;
    symbolic::Expression coeff = expr.coeff(a);
    std::cout << "coeff=" << coeff << std::endl;
}

#include <symengine/basic.h>
#include <symengine/eval.h>
#include <symengine/expression.h>
#include <symengine/functions.h>
#include <symengine/matrix.h>
#include <symengine/monomials.h>
#include <symengine/solve.h>
#include <symengine/symbol.h>

class MyExpression : public SymEngine::Expression {
public:
    using SymEngine::Expression::Expression;
    // Inherit copy/move assignment
    // Explicit constructor from base Expression
    MyExpression(const SymEngine::Expression &expr) : SymEngine::Expression(expr) {}

    MyExpression(SymEngine::Expression &&expr) noexcept // optional move
        : SymEngine::Expression(std::move(expr)) {}

    // MyExpression &operator=(const MyExpression &) = default;
    // MyExpression &operator=(MyExpression &&) noexcept = default;

    // Optional: allow assigning from base Expression
    MyExpression &operator=(const SymEngine::Expression &expr) {
        SymEngine::Expression::operator=(expr);
        return *this;
    }

    MyExpression &operator=(SymEngine::Expression &&expr) noexcept {
        SymEngine::Expression::operator=(std::move(expr));
        return *this;
    }
    void collect_symbols(const SymEngine::RCP<const SymEngine::Basic> &b,
                         std::set<SymEngine::RCP<const SymEngine::Symbol>, SymEngine::RCPBasicKeyLess> &symbols) {
        if (SymEngine::is_a<SymEngine::Symbol>(*b)) {
            symbols.insert(SymEngine::rcp_static_cast<const SymEngine::Symbol>(b));
        } else {
            for (auto &child : b->get_args()) {
                collect_symbols(child, symbols);
            }
        }
    }

    // Helper: split a term into coefficient and monomial
    std::pair<SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCP<const SymEngine::Basic>>
    split_term(const SymEngine::RCP<const SymEngine::Basic> &term) {
        if (SymEngine::is_a_Number(*term)) {
            return {term, SymEngine::integer(1)};
        } else if (SymEngine::is_a<SymEngine::Mul>(*term)) {
            // Assume first argument is coefficient if numeric
            SymEngine::vec_basic args = term->get_args();
            SymEngine::RCP<const SymEngine::Basic> coeff = SymEngine::integer(1);
            SymEngine::RCP<const SymEngine::Basic> mono = SymEngine::integer(1);

            for (auto &arg : args) {
                if (SymEngine::is_a_Number(*arg)) {
                    coeff = SymEngine::mul(coeff, arg); // accumulate numeric coefficients
                } else {
                    mono = SymEngine::mul(mono, arg); // accumulate symbolic factors
                }
            }
            return {coeff, mono};
        }
        // otherwise coefficient=1, monomial=term itself
        return {SymEngine::integer(1), term};
    }

    // Recursive as_coefficients_dict
    void as_coefficients_dict(std::map<SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCP<const SymEngine::Basic>,
                                       SymEngine::RCPBasicKeyLess> &out) {
        SymEngine::RCP<const SymEngine::Basic> expr = get_basic();
        if (SymEngine::is_a<SymEngine::Add>(*expr)) {
            for (auto &arg : expr->get_args()) {
                auto pair = split_term(arg);
                if (out.count(pair.second))
                    out[pair.second] = add(out[pair.second], pair.first);
                else
                    out[pair.second] = pair.first;
            }
        } else {
            auto pair = split_term(expr);
            out[pair.second] = pair.first;
        }
    }
};

TEST(SymbolicTest, SymEngine) {
    // --- 1. Define symbols ---
    MyExpression x(SymEngine::symbol("x"));
    MyExpression y(SymEngine::symbol("y"));
    // --- 2. Basic algebra ---
    MyExpression expr = SymEngine::pow(x, SymEngine::integer(2)) + SymEngine::integer(2) * x * y +
                        SymEngine::pow(y, SymEngine::integer(2));
    std::cout << "Expression: " << expr << std::endl;

    std::set<SymEngine::RCP<const SymEngine::Symbol>, SymEngine::RCPBasicKeyLess> symbols;
    expr.collect_symbols(expr.get_basic(), symbols);
    for (auto &sym : symbols) {
        std::cout << "args=: " << *sym << std::endl;
    }

    std::map<SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCPBasicKeyLess>
        coeff;
    expr.as_coefficients_dict(coeff);

    for (auto &[key, value] : coeff) {
        std::cout << "key=: " << *key << ",value=" << *value << std::endl;
    }

    MyExpression power_expr = SymEngine::pow(x, SymEngine::integer(3)) * x;
    std::cout << "power_expr: " << power_expr << std::endl;
    // --- 3. Expansion ---
    MyExpression expanded = SymEngine::expand(SymEngine::pow(x + y, SymEngine::integer(2)));
    std::cout << "Expand (x+y)^2: " << expanded << std::endl;

    // --- 4. Differentiation ---
    MyExpression diff_expr = expr.diff(x);
    std::cout << "d/dx of expr: " << diff_expr << std::endl;

    // --- 5. Substitution ---
    SymEngine::map_basic_basic subs_map;
    subs_map[x] = SymEngine::integer(1);
    subs_map[y] = SymEngine::integer(2);
    MyExpression substituted = expr.subs(subs_map);
    std::cout << "Substitute x=1, y=2: " << substituted << std::endl;

    // --- 6. Evaluation (numeric) ---
    MyExpression trig_expr = MyExpression(SymEngine::sin(x)) + SymEngine::cos(y);
    MyExpression trig_eval = SymEngine::evalf(trig_expr, 50); // high precision float
    std::cout << "Numeric sin(x)+cos(y): " << trig_eval << std::endl;

    // --- 7. Matrix + linear algebra ---
    // Augmented matrix [A|b] for system: x + 1*y = 5, 2*x + y = 7
    SymEngine::DenseMatrix system(
        2, 3, {x, SymEngine::integer(1), SymEngine::integer(5), SymEngine::integer(2), y, SymEngine::integer(7)});

    // Vector of unknowns
    SymEngine::vec_sym vars = {SymEngine::symbol("x"), SymEngine::symbol("y")};

    // Solve
    SymEngine::vec_basic sol = linsolve(system, vars);
    std::cout << "Solution:" << std::endl;
    for (auto &s : sol)
        std::cout << *s << std::endl;

    // --- 8. Higher-order derivative ---
    MyExpression expr2 = MyExpression(SymEngine::sin(x)) * SymEngine::cos(x);
    MyExpression d2 = expr2.diff(x).diff(x);
    std::cout << "Second derivative of sin(x)cos(x): " << d2 << std::endl;

    std::cout << "is number of integer=" << SymEngine::is_a_Number(*SymEngine::integer(2)) << std::endl;
    // Eigen::Vector2<SymEngine::Expression> vec(x, y);
    // Eigen::MatrixX<SymEngine::Expression> mat(2, 2);
    // mat.col(0) = vec;
    // mat.col(1) = vec;
    // std::cout << "mat=" << mat * vec << std::endl;
}