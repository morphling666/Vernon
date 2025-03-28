#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/solvers/nlopt_solver.h"
#include "robotics/controller/finite_horizon_linear_quadratic_regulator.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/planning/mathematical_program.h"
#include "test_dynamics.h"
#include <gtest/gtest.h>

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> createReference(int N, double dt) {
    double R = 6;
    Eigen::MatrixXd Xref = Eigen::MatrixXd::Zero(12, N);
    Eigen::MatrixXd Uref = Eigen::MatrixXd::Zero(4, N - 1);

    std::vector<double> time_points(N);
    for (int i = 0; i < N; ++i) {
        time_points[i] = -M_PI / 2 + i * (2 * M_PI) / (N - 1);
    }

    // 初始化状态参考轨迹
    for (int i = 0; i < N; ++i) {
        double t = time_points[i];
        Eigen::VectorXd x(12);
        x << R * cos(t), R * cos(t) * sin(t), 1.2 + sin(t), // 位置
            Eigen::Vector3d::Zero(),                        // 速度
            Eigen::Vector3d::Zero(),                        // MRP姿态
            Eigen::Vector3d::Zero();                        // 角速度
        Xref.col(i) = x;
    }
    for (int i = 0; i < N - 1; ++i) {
        Xref.col(i).segment(3, 3) = (Xref.col(i + 1).segment(0, 3) - Xref.col(i).segment(0, 3)) / dt;
    }
    Xref.col(N - 1).segment(3, 3) = Xref.col(N - 2).segment(3, 3);
    // 生成控制参考
    Eigen::Vector4d u_ref = Eigen::Vector4d::Constant(9.81 * 0.5 / 4);
    for (int i = 0; i < N - 1; ++i) {
        Uref.col(i) = u_ref;
    }

    return {std::move(Xref), std::move(Uref)};
}

std::tuple<Eigen::MatrixXd, Eigen::MatrixXd, std::vector<Eigen::MatrixXd>>
iLQR(const QuadrotorParam &params, const Eigen::MatrixXd &Xref, const Eigen::MatrixXd &Uref, const Eigen::MatrixXd &Q,
     const Eigen::MatrixXd &R, const Eigen::MatrixXd &Qf, double dt, double tol = 1e-3, int max_iters = 250) {
    int nx = 12;
    int nu = 4;
    int N = Xref.cols();
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    Eigen::MatrixXd U = Eigen::MatrixXd::Zero(nu, N - 1);
    std::vector<Eigen::MatrixXd> K(N - 1);
    double delat_J = 0;
    for (int i = 0; i < max_iters; ++i) {
        if (delat_J < tol) {
            break;
        }
    }
    return {X, U, K};
}

void solveQuadrotorTrajectory() {
    int nx = 12;
    int nu = 4;
    double dt = 0.05;
    double tf = 5;
    int N = tf / dt;
    auto [Xref, Uref] = createReference(N, dt);

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
    J.diagonal() = Eigen::Vector3d(0.0023, 0.0023, 0.004);
    QuadrotorParam model{0.5, std::move(J), Eigen::Vector3d(0, 0, -9.81), 0.175, 1.0, 0.0245};

    Eigen::VectorXd x0 = Xref.col(0);
    Eigen::MatrixXd U = Eigen::MatrixXd::Zero(nu, N - 1);
    for (int i = 0; i < N - 1; ++i) {
        U.col(i) = Uref.col(i) + 0.0001 * utils::randn<double>(nu);
    }

    auto [Xtraj, Utraj, K] = iLQR(model, Xref, Uref, Q, R, Qf, dt);
}

TEST(ILQRTest, Quadrotor) {}