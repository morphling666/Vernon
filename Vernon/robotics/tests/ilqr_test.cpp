#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/optimization/mathematical_program.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/controller/finite_horizon_linear_quadratic_regulator.h"
#include "robotics/controller/linear_quadratic_regulator.h"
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

double stageCost(const Eigen::VectorXd &x, const Eigen::VectorXd &u, const Eigen::VectorXd &xref,
                 const Eigen::VectorXd &uref, const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R) {
    return 0.5 * ((x - xref).dot(Q * (x - xref)) + (u - uref).dot(R * (u - uref)));
}

double terminalCost(const Eigen::VectorXd &x, const Eigen::VectorXd &xref, const Eigen::MatrixXd &Qf) {
    return 0.5 * (x - xref).dot(Qf * (x - xref));
}

double cost(const Eigen::MatrixXd &xtraj, const Eigen::MatrixXd &utraj, const Eigen::MatrixXd &xref,
            const Eigen::MatrixXd &uref, const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
            const Eigen::MatrixXd &Qf) {
    double J = 0.0;
    int N = xtraj.cols();
    for (int k = 0; k < N - 1; ++k) {
        J += stageCost(xtraj.col(k), utraj.col(k), xref.col(k), uref.col(k), Q, R);
    }
    J += terminalCost(xtraj.col(N - 1), xref.col(N - 1), Qf);
    return J;
}

// cost-to-go expansion:
// V_k(x + delta_x) = V_k(x) + p_k*delta_x + 0.5*delta_x^T*P_k*delta_x
// p_N = dl/dx, P_N = dl^2/dx^2
// action-value expansion:
// Q(x+delta_x,u+delta_u) = Q(x,u) + [g_x]^T*[delta_x] + 0.5*[delta_x]^T*[G_xx G_xu]*[delta_x]
//                                   [g_u]   [delta_u]       [delta_u]   [G_ux G_uu] [delta_u]
// V_k(x) = min_{delat_u}{Q(x+delta_x,u+delta_u)}
// dV/dx = g_x + G_xx*delta_x + G_xu*delta_u = 0
// dV/du = g_u + G_uu*delta_u + G_ux*delta_x = 0
// delta_u = -G_uu^-1*g_u - G_uu^-1*G_ux*delta_x
// d = G_uu^-1*g_u (feedforward)   K = G_uu^-1*G_ux (feedback)
// delta_u = -d - K*delta_x
// plug back to Q(x+delta_x,u+delta_u)
// V(x) = V(x) + g_x^T*delta_x + g_u^T*delta_u + 0.5*delta_x^T*G_xx*delta_x+0.5*delta_x^T*G_xu*(-d-K*delta_x) + ...
// so we have:
// p_k = g_x^T - K*g_u + K^T*G_uu*d - G_xu*d
// P_k = G_xx + K^T*G_uu*K - G_xu*K - K^T*G_ux
// Q_k(x,u) = l_k(x,u) + V_{k+1}(f(x,u))
// note: dV/df which you can image with dV/dx_{k+1}
// dQ/dx = dl/dx + dV/df * df/dx = dl/dx + A^T*p_{k+1} = g_x
// dQ/du = dl/du + dV/df * df/du = dl/du + B^T*p_{k+1} = g_u
// Q_xx = dg_x/dx = dl^2/dx^2 + A^T*P_{k+1}*A + kron(p_{k+1},I)*T*dA/dx
// Q_uu = dg_u/du = dl^2/du^2 + B^T*P_{k+1}*B + kron(p_{k+1},I)*T*dB/du
// Q_xu = dg_x/du = dl^2/dxdu + A^T*P_{k+1}*B + kron(p_{k+1},I)*T*dA/dx
// Q_ux = Q_xu^T

std::tuple<Eigen::MatrixXd, Eigen::MatrixXd, std::vector<Eigen::MatrixXd>>
iLQR(const QuadrotorParam &params, const Eigen::VectorXd &x0, const Eigen::MatrixXd &init_u,
     const Eigen::MatrixXd &Xref, const Eigen::MatrixXd &Uref, const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
     const Eigen::MatrixXd &Qf, double dt, double tol = 1e-3, int max_iters = 250) {
    int nx = 12;
    int nu = 4;
    int N = Xref.cols();
    Eigen::MatrixXd Xtraj = Xref;
    Eigen::MatrixXd Utraj = init_u;
    // rollout
    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = init_u.col(i);
        Xtraj.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&params, &u](const Eigen::VectorXd &x) { return quadrotorDynamics(params, x, u); }, Xtraj.col(i), dt);
    }
    double J = cost(Xtraj, Utraj, Xref, Uref, Q, R, Qf);

    std::vector<Eigen::VectorXd> p(N, Eigen::VectorXd::Zero(nx));
    std::vector<Eigen::MatrixXd> P(N, Eigen::MatrixXd::Zero(nx, nx));
    std::vector<Eigen::MatrixXd> K(N - 1, Eigen::MatrixXd::Zero(nu, nx));
    std::vector<Eigen::VectorXd> d(N - 1, Eigen::VectorXd::Zero(nx));
    for (int i = 0; i < max_iters; ++i) {
        p[N - 1] = Qf * (Xtraj.col(N - 1) - Xref.col(N - 1));
        P[N - 1] = Qf;
        // backward pass
        // double delat_J = 0;
        for (int k = N - 2; k >= 0; --k) {
            // std::cout << "k=" << k << std::endl;
            auto jacobians = ForwardDiff::jacobian(
                [&params](const AutoDiffVecXd &x, const AutoDiffVecXd &u) {
                    return quadrotorDynamics<AutoDiffXd>(params, x, u);
                },
                Xtraj.col(k), Utraj.col(k));
            // std::array<Eigen::MatrixXd, 2> jacobians = {Eigen::MatrixXd::Zero(nx, nx), Eigen::MatrixXd::Zero(nx,
            // nu)};
            assert(jacobians[0].rows() == nx);
            assert(jacobians[0].cols() == nx);
            assert(jacobians[1].rows() == nx);
            assert(jacobians[1].cols() == nu);
            // std::cout << "Ac=" << jacobians[0] << std::endl;
            // std::cout << "Bc=" << jacobians[1] << std::endl;
            auto [A, B] = robotics::zeroOrderHold(jacobians[0], jacobians[1], dt);
            Eigen::VectorXd gx = Q * (Xtraj.col(k) - Xref.col(k)) + A.transpose() * p[k + 1];
            Eigen::VectorXd gu = R * (Utraj.col(k) - Uref.col(k)) + B.transpose() * p[k + 1];
            // guass newton here
            Eigen::MatrixXd Gxx = Q + A.transpose() * P[k + 1] * A;
            Eigen::MatrixXd Guu = R + B.transpose() * P[k + 1] * B;
            Eigen::MatrixXd Gxu = A.transpose() * P[k + 1] * B;
            Eigen::MatrixXd Gux = B.transpose() * P[k + 1] * A;

            d[k] = Guu.inverse() * gu;
            K[k] = Guu.inverse() * Gux;

            p[k] = gx - K[k].transpose() * gu + K[k].transpose() * Guu * d[k] - Gxu * d[k];
            P[k] = Gxx + K[k].transpose() * Guu * K[k] - Gxu * K[k] - K[k].transpose() * Gux;

            // delat_J += gu.transpose() * d[k];
        }
        // forward pass
        double alpha = 1.0;
        Eigen::MatrixXd X = Xtraj;
        Eigen::MatrixXd U = Utraj;
        int max_linesearch_iters = 20;
        double Jn = 0;
        for (int j = 0; j < max_linesearch_iters; ++j) {
            for (int k = 0; k < N - 1; ++k) {
                Eigen::VectorXd u = Utraj.col(k) - alpha * d[k] - K[k] * (X.col(k) - Xtraj.col(k));
                U.col(k) = u;
                X.col(k + 1) = NumericIntegrator::fourthOrderRungeKutta(
                    [&params, &u](const Eigen::VectorXd &x) { return quadrotorDynamics(params, x, u); }, X.col(k), dt);
            }
            Jn = cost(X, U, Xref, Uref, Q, R, Qf);
            if (Jn < J) {
                break;
            }
            alpha *= 0.5;
        }
        Xtraj = std::move(X);
        Utraj = std::move(U);
        double delat_J = J - Jn;
        J = Jn;
        if (delat_J < tol) {
            break;
        }
    }
    return {Xtraj, Utraj, K};
}

std::tuple<Eigen::MatrixXd, Eigen::MatrixXd, std::vector<Eigen::MatrixXd>> solveQuadrotorTrajectory() {
    int nx = 12;
    int nu = 4;
    double dt = 0.05;
    double tf = 5;
    int N = tf / dt;
    auto [Xref, Uref] = createReference(N, dt);

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Q(3, 3) = 0.1;
    Q(4, 4) = 0.1;
    Q(5, 5) = 0.1;
    Q(9, 9) = 0.1;
    Q(10, 10) = 0.1;
    Q(11, 11) = 0.1;
    Eigen::MatrixXd R = 0.1 * Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
    J.diagonal() = Eigen::Vector3d(0.0023, 0.0023, 0.004);
    QuadrotorParam model{0.5, std::move(J), Eigen::Vector3d(0, 0, -9.81), 0.175, 1.0, 0.0245};

    Eigen::VectorXd x0 = Xref.col(0);
    Eigen::MatrixXd U = Eigen::MatrixXd::Zero(nu, N - 1);

    for (int i = 0; i < N - 1; ++i) {
        U.col(i) = Uref.col(i) + 0.0001 * utils::randn<double>(nu);
    }

    return iLQR(model, x0, U, Xref, Uref, Q, R, Qf, dt);
}

TEST(ILQRTest, Quadrotor) {
    auto [Xilqr, Uilqr, Kilqr] = solveQuadrotorTrajectory();
    int N = Xilqr.cols();
    // test track solution
    Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
    J.diagonal() = Eigen::Vector3d(0.0025, 0.002, 0.0045);
    QuadrotorParam model_real{0.5, std::move(J), Eigen::Vector3d(0, 0, -9.81), 0.155, 0.9, 0.0365};

    int nx = 12;
    int nu = 4;
    double dt = 0.05;
    double tf = 5;

    Eigen::MatrixXd Xsim = Eigen::MatrixXd::Zero(nx, N);
    Eigen::MatrixXd Usim = Eigen::MatrixXd::Zero(nu, N - 1);

    Xsim.col(0) = Xilqr.col(0);
    // simulate
    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = Uilqr.col(i) - Kilqr[i] * (Xsim.col(i) - Xilqr.col(i));
        Xsim.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&model_real, &u](const Eigen::VectorXd &x) { return quadrotorDynamics(model_real, x, u); }, Xsim.col(i),
            dt);
    }
    double inf_norm_half = (Xilqr.col(49) - Xsim.col(49)).lpNorm<Eigen::Infinity>();
    double inf_norm = (Xilqr.col(N - 1) - Xsim.col(N - 1)).lpNorm<Eigen::Infinity>();
    EXPECT_GT(inf_norm_half, 1e-6);
    EXPECT_LT(inf_norm_half, 0.3);
    EXPECT_GT(inf_norm, 1e-6);
    EXPECT_LT(inf_norm, 0.3);
}