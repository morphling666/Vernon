#include "macro.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/symbolic/symbolic.h"
#include <gtest/gtest.h>
#include <random>
using namespace vernon;

template <typename T> T cost(const Eigen::VectorX<T> &x) {
    Eigen::Matrix2<T> Q;
    Q << 1.65539, 2.89376, 2.89376, 6.51521;
    Eigen::Vector2<T> q(2, -3);
    // quadratic cost f(x) = 0.5*x^T*Q*x + q^T*x + e^{-1.3*x(0) + 0.3*x(1)^2}
    return x.dot(Q * x) * 0.5 + q.dot(x) + std::exp(x(0) * -1.3 + std::pow(x(1), 2) * 0.3);
}

/// \brief dcost/dx
template <typename T> Eigen::VectorX<T> costDynamics(const Eigen::VectorX<T> &x) {
    Eigen::Matrix2<T> Q;
    Q << 1.65539, 2.89376, 2.89376, 6.51521;
    Eigen::Vector2<T> q(2, -3);
    // df(x)/dx = Q*x + q + exp_term * ([0; 0.6]*x + [-1.3; 0])
    T exp_term = std::exp(x(0) * -1.3 + std::pow(x(1), 2) * 0.3);
    Eigen::Vector2<T> coeff(-1.3, 0.6 * x(1));
    return Q * x + q + exp_term * coeff;
}

template <typename T> T constraint(const Eigen::VectorX<T> &x) {
    // c(x) = x.norm() - 0.5 = 0
    return x.norm() - 0.5;
}

template <typename T> Eigen::VectorX<T> constraintDynamics(const Eigen::VectorX<T> &x) {
    // dc(x)/dx = [x0/x.norm(); x1/x.norm()]
    Eigen::VectorX<T> dc_dx(x.size());
    T l2_norm = x.norm();
    dc_dx(0) = -x(0) / l2_norm;
    dc_dx(1) = -x(1) / l2_norm;
    return dc_dx;
}

template <typename T> T lagrangian(const Eigen::VectorX<T> &z) {
    // L(x, lambda) = cost(x) + lambda * constraint(x)
    int size = z.size();
    Eigen::VectorX<T> x = z.segment(0, size - 1);
    T lambda = z(size - 1);
    return cost(x) + lambda * constraint(x);
}

Eigen::MatrixXe dLDz(int var_size) {
    auto symbol_z = symbolic::makeVectorSymbol("z", var_size);
    Eigen::VectorXe L(1);
    L(0) = lagrangian<symbolic::Expression>(symbol_z.cast<symbolic::Expression>());
    return symbolic::diff(L, symbol_z);
}

template <typename T> Eigen::VectorX<T> kktCondition(const Eigen::VectorX<T> &z) {
    // L(x, lambda) = cost(x) + lambda * constraint(x)
    // dL/dx = df/dx + lambda*dc/dx = 0   stationary condition
    // dL/dlambda = c(x) = 0              primal feasibility
    int size = z.size();
    Eigen::VectorX<T> x = z.segment(0, size - 1);
    Eigen::VectorX<T> stationary_and_primal(size);
    stationary_and_primal.segment(0, size - 1) = costDynamics<T>(x) + z(size - 1) * constraintDynamics<T>(x);
    stationary_and_primal(size - 1) = constraint(x);
    return stationary_and_primal;
}

Eigen::MatrixXd fullNewtonKKTJacobian(const Eigen::VectorXd &z) {
    int size = z.size();
    AutoDiffVecXd autodiff_z(size);
    for (int i = 0; i < size; ++i) {
        autodiff_z(i).value() = z(i);
        autodiff_z(i).derivatives().resize(size);
        autodiff_z(i).derivatives().setZero();
        autodiff_z(i).derivatives()(i) = 1;
    }
    AutoDiffVecXd kkt = kktCondition(autodiff_z);
    Eigen::MatrixXd regularizer = 1e-3 * Eigen::MatrixXd::Identity(size, size);
    Eigen::MatrixXd J(size, size);
    for (int i = 0; i < size; ++i) {
        J.row(i) = kkt(i).derivatives().transpose();
    }
    return J + regularizer;
}

Eigen::MatrixXd guassNewtonKKTJacobian(const Eigen::VectorXd &z) {
    int size = z.size();
    AutoDiffVecXd autodiff_z(size);
    for (int i = 0; i < size; ++i) {
        autodiff_z(i).value() = z(i);
        autodiff_z(i).derivatives().resize(size);
        autodiff_z(i).derivatives().setZero();
        autodiff_z(i).derivatives()(i) = 1;
    }
    AutoDiffVecXd result(size);
    // guass newton direct use dL^2/dx^2 as Jacobian
    // J = [dL^2/dx^2 dc/dx]
    //     [dc/dx       0  ]
    result.segment(0, size - 1) = costDynamics<AutoDiffXd>(autodiff_z.segment(0, size - 1));
    result(size - 1) = constraint<AutoDiffXd>(autodiff_z.segment(0, size - 1));
    Eigen::MatrixXd regularizer = 1e-3 * Eigen::MatrixXd::Identity(size, size);
    Eigen::MatrixXd J(size, size);
    for (int i = 0; i < size; ++i) {
        J.row(i) = result(i).derivatives().transpose();
    }
    J.block(0, 2, 2, 1) = constraintDynamics<double>(z.segment(0, size - 1));
    return J + regularizer;
}

TEST(OptimizationTest, CheckNewton) {
    auto fx = [](const Eigen::VectorXd &x) {
        Eigen::VectorXd result(x.size());
        result(0) = std::sin(x(0));
        result(1) = std::cos(x(1));
        return result;
    };
    auto dfdx = [](const Eigen::VectorXd &x) {
        Eigen::MatrixXd result(x.size(), x.size());
        result.setZero();
        result(0, 0) = std::cos(x(0));
        result(1, 1) = -std::sin(x(1));
        return result;
    };
    Eigen::Vector2d z0(-1.742410372590328, 1.4020334125022704);
    // simple merit function
    auto merit_fx = [fx](const Eigen::VectorXd &z) { return fx(z).norm(); };
    // test full newton
    auto Z = newtonsMethod(fx, dfdx, merit_fx, z0);
    EXPECT_LT(fx(Z).norm(), 1e-10);
}

Eigen::VectorXd randn(int n) {
    // Mersenne Twister
    std::random_device rd;
    std::mt19937 gen(rd());

    // normal distribution (\mu = 0，\delta = 1)
    std::normal_distribution<double> dist(0.0, 1.0);

    Eigen::VectorXd result(n);
    for (int i = 0; i < n; ++i) {
        result(i) = (dist(gen));
    }

    return result;
}

TEST(OptimizationTest, EqualityConstraint) {
    // min_x f(x)
    // st c(x) = 0
    // L(x, lambda) = f(x) + lambda^T*c(x)
    // dL/dx = df/dx + (dc/dx)^T*lambda = 0
    // c(x) = 0
    Eigen::Vector3d z = randn(3);
    Eigen::MatrixXd J_fn = fullNewtonKKTJacobian(z);
    Eigen::MatrixXd J_gn = guassNewtonKKTJacobian(z);

    EXPECT_GT((J_fn.block(0, 0, 2, 2) - J_gn.block(0, 0, 2, 2)).norm(), 1e-10);
    // EXPECT_LT(std::abs(J_fn(2, 2) + 1e-3), 1e-10);
    // EXPECT_LT(std::abs(J_gn(2, 2) + 1e-3), 1e-10);

    EXPECT_LT((J_fn.block(0, 2, 2, 1) - J_gn.block(0, 2, 2, 1)).norm(), 1e-10);
    EXPECT_LT((J_fn.block(2, 0, 1, 2) - J_gn.block(2, 0, 1, 2)).norm(), 1e-10);

    Eigen::Vector3d z0(-0.1, 0.5, 0);
    // simple merit function
    auto merit_fx = [](const Eigen::VectorXd &z) { return kktCondition(z).norm(); };
    // test full newton
    auto Z1 = newtonsMethod(kktCondition<double>, fullNewtonKKTJacobian, merit_fx, z0, 1e-4, 100);
    auto R1 = kktCondition(Z1);
    EXPECT_LT(R1.norm(), 1e-4);
    // test guass newton
    auto Z2 = newtonsMethod(kktCondition<double>, guassNewtonKKTJacobian, merit_fx, z0, 1e-4, 100);
    auto R2 = kktCondition(Z2);
    EXPECT_LT(R2.norm(), 1e-4);
}