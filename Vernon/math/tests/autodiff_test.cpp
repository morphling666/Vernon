// #include "math/base_function.h"
// #include "math/symbolic.h"
// #include "math/formula.h"
#include "math/symbolic/symbolic.h"

#include <Eigen/Eigen>
#include <cmath>
#include <iostream>
#include <unsupported/Eigen/AutoDiff>

using namespace std;

void test_simplify() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Symbol b("b");
    // Vernon::Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    Vernon::Symbolic::Expression expr = a * 2.0 * b * 3.2;
    Vernon::Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;
    // product 0
    Vernon::Symbolic::Expression zero = simplify * 0.0;
    std::cout << "expr str=" << zero.simplify().to_string() << std::endl;
    // std::cout << "expr val=" << zero.simplify().eval(env) << std::endl;
}

void test_differentiate() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Symbol b("b");
    // Vernon::Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    // Vernon::Symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    Vernon::Symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // Vernon::Symbolic::Expression expr = std::exp(Vernon::Symbolic::Symbol("e"));
    Vernon::Symbolic::Expression power = a;
    Vernon::Symbolic::Expression simplify = expr.simplify();
    std::cout << "expr simpilfy=" << simplify.to_string() << std::endl;
    // std::cout << "expr val=" << simplify.eval(env) << std::endl;

    Vernon::Symbolic::Expression final = std::pow(simplify, power);
    std::cout << "expr str=" << final.to_string() << std::endl;
    // std::cout << "expr val=" << final.eval(env) << std::endl;

    Vernon::Symbolic::Expression diff = final.diff(a);
    std::cout << "final derivation=" << diff.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff.eval(env) << std::endl;

    Vernon::Symbolic::Expression diff_simplify = diff.simplify();
    std::cout << "final derivation simpilfy=" << diff_simplify.to_string() << std::endl;
    // std::cout << "final derivation val=" << diff_simplify.eval(env) << std::endl;
    std::cout << "final derivation latex=" << diff_simplify.toLatex() << std::endl;
}

void test_integrate() {
    Vernon::Symbolic::Symbol a("a");
    // Vernon::Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    Vernon::Symbolic::Expression poly = std::pow(a, 3);
    std::cout << "poly str=" << poly.to_string() << std::endl;
    // std::cout << "poly val=" << poly.eval(env) << std::endl;
    Vernon::Symbolic::Expression integ = poly.integrate(a);
    std::cout << "poly integral=" << integ.simplify().to_string() << std::endl;
    // std::cout << "poly integral val=" << integ.eval(env) << std::endl;
}

void test_matrix_symbol() {
    Eigen::Vector3s a = Vernon::Symbolic::makeVectorSymbol<3>("a");
    Eigen::Vector3s b = Vernon::Symbolic::makeVectorSymbol<3>("b");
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

void test_transform() {
    Vernon::Symbolic::Transform<Vernon::Symbolic::Expression> trans;
    Eigen::Matrix3e rot = trans.getLocalRotation();
    std::cout << rot << std::endl;
    Vernon::Symbolic::Symbol theta("theta");
    Eigen::AngleAxis<Vernon::Symbolic::Expression> axis(theta, Eigen::Vector3e(0, 0, 1));
    std::cout << "axis=" << axis.toRotationMatrix() << std::endl;
    Eigen::Vector3e vector(Vernon::Symbolic::Symbol("a"), Vernon::Symbolic::Symbol("b"), Vernon::Symbolic::Symbol("c"));
    std::cout << trans.mapFromWorldToLocalVector(vector) << std::endl;
    std::cout << "normal=" << vector.normalized() << std::endl;
}

void test_coeff() {
    Vernon::Symbolic::Symbol a("a");
    Vernon::Symbolic::Symbol b("b");
    // Vernon::Symbolic::Enviroment env;
    // env.assign(a, 2.5);
    // env.assign(b, 1.2);
    Vernon::Symbolic::Expression expr = a * 2.0 + a * 3.2 * a + 3.1 + a * 9.8;
    expr = expr.simplify();
    // Vernon::Symbolic::Expression expr = std::sin(a * 2.0 + 3.2 + a + 3.1);
    // Vernon::Symbolic::Expression expr = std::exp(Vernon::Symbolic::Symbol("e"));
    std::cout << "expr=" << expr.to_string() << std::endl;
    Vernon::Symbolic::Expression subs = expr.substitute(a, b);
    std::cout << "subs=" << subs.to_string() << std::endl;
    Vernon::Symbolic::Expression coeff = expr.coeff(a);
    std::cout << "coeff=" << coeff.to_string() << std::endl;
}

// void test_pattern_match() {
//     Vernon::Symbolic::Symbol a("a");
//     Vernon::Symbolic::Symbol b("b");
//     Vernon::Symbolic::Enviroment env;
//     env.assign(a, 2.5);
//     env.assign(b, 1.2);
//     Vernon::Symbolic::Expression expr = std::sin(a*a);
//     std::cout << "expr=" << expr << std::endl;
//     Vernon::Symbolic::PatternMatches pattterns = expr.match(std::sin(b), {a, b});
//     for (auto &pattern: pattterns) {
//         for (auto &p : pattern) {
//             std::cout<<"p: "<<p.to_string()<<std::endl;
//         }
//     }
// }

int main() {
    // symbolic algebra test
    Vernon::Symbolic::SymbolicEnv::initialize();
    {
        test_simplify();
        test_differentiate();
        // test_integrate();
        test_matrix_symbol();
        test_transform();
        test_coeff();
        // test_pattern_match();
    }
    Vernon::Symbolic::SymbolicEnv::finalize();
    return 0;
}
