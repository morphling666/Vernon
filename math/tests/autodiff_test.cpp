#include "math/base_function.h"
#include <eigen3/Eigen/Eigen>
#include <eigen3/unsupported/Eigen/AutoDiff>
#include <iostream>

using namespace std;

void test_simplify() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Symbol b("b");
    Vernon::Symbolic::Enviroment env;
    env.assign(a, 2.5);
    env.assign(b, 1.2);
    Vernon::Symbolic::Expression expr = a * 2.0 * b * 3.2;
    Vernon::Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    std::cout << "expr val=" << simplify.eval(env) << std::endl;
    // product 0
    Vernon::Symbolic::Expression zero = simplify * 0.0;
    std::cout << "expr str=" << zero.simplify().to_string() << std::endl;
    std::cout << "expr val=" << zero.simplify().eval(env) << std::endl;
}

void test_differentiate() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Symbol b("b");
    Vernon::Symbolic::Enviroment env;
    env.assign(a, 2.5);
    env.assign(b, 1.2);
    // Vernon::Symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    Vernon::Symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // Vernon::Symbolic::Expression expr = std::exp(Vernon::Symbolic::Symbol("e"));
    Vernon::Symbolic::Expression power = a;
    Vernon::Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    std::cout << "expr val=" << simplify.eval(env) << std::endl;

    Vernon::Symbolic::Expression final = std::pow(simplify, power);
    std::cout << "expr str=" << final.to_string() << std::endl;
    std::cout << "expr val=" << final.eval(env) << std::endl;

    Vernon::Symbolic::Expression diff = final.diff(a);
    std::cout << "final derivation=" << diff.to_string() << std::endl;
    std::cout << "final derivation val=" << diff.eval(env) << std::endl;

    Vernon::Symbolic::Expression diff_simplify = diff.simplify();
    std::cout << "final derivation simpilfy=" << diff_simplify.to_string() << std::endl;
    std::cout << "final derivation val=" << diff_simplify.eval(env) << std::endl;
}

void test_integrate() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Enviroment env;
    env.assign(a, 2.5);
    Vernon::Symbolic::Expression poly = std::pow(a, 3);
    std::cout << "poly str=" << poly.to_string() << std::endl;
    std::cout << "poly val=" << poly.eval(env) << std::endl;
    Vernon::Symbolic::Expression integ = poly.integrate(a);
    std::cout << "poly integral=" << integ.simplify().to_string() << std::endl;
    std::cout << "poly integral val=" << integ.eval(env) << std::endl;
}

int main() {
    // symbolic algebra test
    test_simplify();
    test_differentiate();
    test_integrate();
    return 0;
}