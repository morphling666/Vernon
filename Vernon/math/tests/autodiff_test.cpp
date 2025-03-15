#include "math/symbolic/symbolic.h"

#include <Eigen/Eigen>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>

using namespace std;
using namespace vernon;

TEST(SymbolicTest, Simplify) {
    symbolic::Symbol a("a");
    symbolic::Symbol b("b");
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    symbolic::Expression expr = a * 2.0 * b * 3.2;
    symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;
    // product 0
    symbolic::Expression zero = simplify * 0.0;
    std::cout << "expr str=" << zero.simplify().to_string() << std::endl;
    // std::cout << "expr val=" << zero.simplify().eval(env) << std::endl;
}

TEST(SymbolicTest, Differentiate) {
    symbolic::Symbol a("a");
    symbolic::Symbol b("b");
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    // symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // symbolic::Expression expr = std::exp(symbolic::Symbol("e"));
    symbolic::Expression power = a;
    symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;

    symbolic::Expression final = std::pow(simplify, power);
    std::cout << "expr str=" << final.to_string() << std::endl;
    // std::cout << "expr val=" << final.eval(env) << std::endl;

    symbolic::Expression diff = final.diff(a);
    std::cout << "final derivation=" << diff.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff.eval(env) << std::endl;

    symbolic::Expression diff_simplify = diff.simplify();
    std::cout << "final derivation simpilfy=" << diff_simplify.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff_simplify.eval(env) << std::endl;
    std::cout << "final derivation latex=" << diff_simplify.toLatex() << std::endl;
}

TEST(SymbolicTest, Integrate) {
    symbolic::Symbol a("a");
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    symbolic::Expression poly = std::pow(a, 3);
    std::cout << "poly str=" << poly.to_string() << std::endl;
    // std::cout << "poly val=" << poly.eval(env) << std::endl;
    symbolic::Expression integ = poly.integrate(a);
    std::cout << "poly integral=" << integ.simplify().to_string() << std::endl;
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
    symbolic::Symbol a("a");
    symbolic::Symbol b("b");
    // symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    expr = expr.simplify();
    // symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // symbolic::Expression expr = std::exp(symbolic::Symbol("e"));
    std::cout << "expr=" << expr.to_string() << std::endl;
    symbolic::Expression subs = expr.substitute(a, b);
    std::cout << "subs=" << subs.to_string() << std::endl;
    symbolic::Expression coeff = expr.coeff(a);
    std::cout << "coeff=" << coeff.to_string() << std::endl;
}
