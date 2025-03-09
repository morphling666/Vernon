#include "math/symbolic/symbolic.h"

#include <Eigen/Eigen>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>

using namespace std;
using namespace Vernon;

TEST(SymbolicTest, Simplify) {
    Symbolic::Symbol a("a");
    Symbolic::Symbol b("b");
    // Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    Symbolic::Expression expr = a * 2.0 * b * 3.2;
    Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;
    // product 0
    Symbolic::Expression zero = simplify * 0.0;
    std::cout << "expr str=" << zero.simplify().to_string() << std::endl;
    // std::cout << "expr val=" << zero.simplify().eval(env) << std::endl;
}

TEST(SymbolicTest, Differentiate) {
    Symbolic::Symbol a("a");
    Symbolic::Symbol b("b");
    // Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    // Symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    Symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // Symbolic::Expression expr = std::exp(Symbolic::Symbol("e"));
    Symbolic::Expression power = a;
    Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;

    Symbolic::Expression final = std::pow(simplify, power);
    std::cout << "expr str=" << final.to_string() << std::endl;
    // std::cout << "expr val=" << final.eval(env) << std::endl;

    Symbolic::Expression diff = final.diff(a);
    std::cout << "final derivation=" << diff.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff.eval(env) << std::endl;

    Symbolic::Expression diff_simplify = diff.simplify();
    std::cout << "final derivation simpilfy=" << diff_simplify.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff_simplify.eval(env) << std::endl;
    std::cout << "final derivation latex=" << diff_simplify.toLatex() << std::endl;
}

TEST(SymbolicTest, Integrate) {
    Symbolic::Symbol a("a");
    // Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    Symbolic::Expression poly = std::pow(a, 3);
    std::cout << "poly str=" << poly.to_string() << std::endl;
    // std::cout << "poly val=" << poly.eval(env) << std::endl;
    Symbolic::Expression integ = poly.integrate(a);
    std::cout << "poly integral=" << integ.simplify().to_string() << std::endl;
    // std::cout << "poly integral val=" << integ.eval(env) << std::endl;
}

TEST(SymbolicTest, MatrixSymbol) {
    Eigen::Vector3s a = Symbolic::makeVectorSymbol<3>("a");
    Eigen::Vector3s b = Symbolic::makeVectorSymbol<3>("b");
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
    Symbolic::Symbol a("a");
    Symbolic::Symbol b("b");
    // Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    Symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    expr = expr.simplify();
    // Symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // Symbolic::Expression expr = std::exp(Symbolic::Symbol("e"));
    std::cout << "expr=" << expr.to_string() << std::endl;
    Symbolic::Expression subs = expr.substitute(a, b);
    std::cout << "subs=" << subs.to_string() << std::endl;
    Symbolic::Expression coeff = expr.coeff(a);
    std::cout << "coeff=" << coeff.to_string() << std::endl;
}
