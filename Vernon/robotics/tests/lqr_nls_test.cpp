// LQR nonlinear system test

#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/solvers/nlopt_solver.h"
#include "robotics/controller/finite_horizon_linear_quadratic_regulator.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/planning/mathematical_program.h"
#include "utils/transform.hpp"
#include "utils/utils.h"
#include <gtest/gtest.h>

using namespace vernon;

struct CartpoleParam {
    double mc;
    double mp;
    double l;
};

/// \brief continuous time dynamics for a cartpole, the state is
/// x = [p, θ, ṗ, θ̇]
/// where p is the horizontal position, and θ is the angle
/// where θ = 0 has the pole hanging down, and θ = 180 is up.

/// The cartpole is parametrized by a cart mass `mc`, pole
/// mass `mp`, and pole length `l`. These parameters are loaded
/// into a `params::NamedTuple`. We are going to design the
/// controller for a estimated `params_est`, and simulate with
/// `params_real`.

template <typename T>
Eigen::VectorX<T> dynamics(const CartpoleParam &params, const Eigen::VectorX<T> &x, const Eigen::VectorX<T> &u) {
    // cartpole ODE, parametrized by params.

    // cartpole physical parameters
    double mc = params.mc;
    double mp = params.mp;
    double l = params.l;

    double g = 9.81;

    Eigen::VectorX<T> x_dot(4);

    Eigen::VectorX<T> q = x.segment(0, 2);
    Eigen::VectorX<T> qd = x.segment(2, 2);

    x_dot.segment(0, 2) = qd;

    T s = std::sin(q(1));
    T c = std::cos(q(1));

    Eigen::MatrixX<T> H(2, 2);
    H << mc + mp, mp * l * c, mp * l * c, mp * l * l;

    Eigen::MatrixX<T> C(2, 2);
    C << 0, -mp * qd(1) * l * s, 0, 0;

    Eigen::VectorX<T> G(2);
    G << 0, mp * g * l * s;

    Eigen::VectorXd B(2);
    B << 1, 0;
    // qdd
    x_dot.segment(2, 2) = -H.inverse() * (C * qd + G - B * u(0));
    return x_dot;
}

TEST(LQRForNonlinearSystemTest, Equilibrium) {
    int nx = 4;
    int nu = 1;
    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::VectorXd ugoal = Eigen::VectorXd::Zero(nu);
    // initial condition (slightly off of our linearization point)
    Eigen::Vector4d x0 = xgoal + Eigen::Vector4d(1.5, utils::radians(-20.0), 0.3, 0);

    double dt = 0.1;
    double tf = 5.0;
    int N = tf / dt;
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    X.col(0) = x0;

    // estimated parameters (design our controller with these)
    CartpoleParam param_est{1.0, 0.2, 0.5};

    // real parameters (simulate our system with these)
    CartpoleParam param_real{1.2, 0.16, 0.55};

    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.05, 0.1);

    Eigen::MatrixXd R = 0.1 * Eigen::MatrixXd::Identity(nu, nu);

    auto jacobi = ForwardDiff::jacobian(
        [&param_est](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(param_est, x, u); }, xgoal,
        ugoal);
    auto [Ad, Bd] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
    auto result = robotics::discreteTimeLinearQuadraticRegulator(Ad, Bd, Q, R);
    Eigen::MatrixXd Kinf = result.K;

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -Kinf * (X.col(i) - xgoal) + ugoal;
        X.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&param_real, &u](const Eigen::VectorXd &x) { return dynamics(param_real, x, u); }, X.col(i), dt);
    }
    // test if reach the xgoal
    EXPECT_LT((X.col(N - 1) - xgoal).norm(), 0.1);
}

std::tuple<std::vector<Eigen::Vector4d>, Eigen::VectorXd, Eigen::VectorXd> createInitialConditions() {
    int M = 20;
    Eigen::VectorXd ps = Eigen::VectorXd::LinSpaced(M, -7, 7);
    Eigen::VectorXd thetas =
        Eigen::VectorXd::LinSpaced(M, utils::radians<double>(180 - 60), utils::radians<double>(180 + 60));

    std::vector<Eigen::Vector4d> initial_conditions;
    for (int i = 0; i < ps.size(); ++i) {
        for (int j = 0; j < thetas.size(); ++j) {
            initial_conditions.emplace_back(Eigen::Vector4d(ps(i), thetas(j), 0, 0));
        }
    }
    return {initial_conditions, ps, thetas};
}

/// \brief check convergence
/// \param params_real: model dynamics parameter
/// \param initial_condition: X0, length 4 vector
/// \param Kinf: IHLQR feedback gain
/// \param xgoal: desired state, length 4 vector
/// \param N: number of simulation steps
/// \param dt: time between steps
/// \return is_controlled: bool
bool checkSimulationConvergence(const CartpoleParam &params_real, const Eigen::Vector4d &initial_condition,
                                const Eigen::MatrixXd &Kinf, const Eigen::Vector4d &xgoal, int N, double dt) {
    Eigen::Vector4d x0 = initial_condition;
    bool is_controlled = false;

    int nx = x0.size();
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    X.col(0) = x0;
    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -Kinf * (X.col(i) - xgoal);
        X.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&params_real, &u](const Eigen::VectorXd &x) { return dynamics(params_real, x, u); }, X.col(i), dt);
        if ((X.col(i + 1) - xgoal).norm() < 0.1) {
            is_controlled = true;
            break;
        }
    }
    return is_controlled;
}

TEST(LQRForNonlinearSystemTest, Attraction) {
    int nx = 4;
    int nu = 1;
    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::VectorXd ugoal = Eigen::VectorXd::Zero(nu);

    double dt = 0.1;
    double tf = 5.0;
    int N = tf / dt;
    // estimated parameters (design our controller with these)
    CartpoleParam param_est{1.0, 0.2, 0.5};

    // real parameters (simulate our system with these)
    CartpoleParam param_real{1.2, 0.16, 0.55};

    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.05, 0.1);

    Eigen::MatrixXd R = 0.1 * Eigen::MatrixXd::Identity(nu, nu);

    auto jacobi = ForwardDiff::jacobian(
        [&param_est](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(param_est, x, u); }, xgoal,
        ugoal);
    auto [Ad, Bd] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
    auto result = robotics::discreteTimeLinearQuadraticRegulator(Ad, Bd, Q, R);
    Eigen::MatrixXd Kinf = result.K;

    // create the set of initial conditions we want to test for convergence
    auto [initial_conditions, ps, thetas] = createInitialConditions();
    std::vector<bool> convergence_list;
    int convergence_num = 0;
    for (auto &initial_condition : initial_conditions) {
        bool convergence = checkSimulationConvergence(param_real, initial_condition, Kinf, xgoal, N, dt);
        convergence_list.emplace_back(convergence);
        convergence_num += convergence;
    }

    std::cout << "convergence_num=" << convergence_num << std::endl;

    // test convergence
    EXPECT_LT(convergence_num, 190);
    EXPECT_GT(convergence_num, 180);
    EXPECT_EQ(convergence_list.size(), 400);
    EXPECT_EQ(initial_conditions.size(), 400);
}

TEST(LQRForNonlinearSystemTest, CostTuning) {
    int nx = 4;
    int nu = 1;
    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::VectorXd ugoal = Eigen::VectorXd::Zero(nu);
    // initial condition (slightly off of our linearization point)
    Eigen::Vector4d x0 = xgoal + Eigen::Vector4d(0.5, utils::radians(-10.0), 0.3, 0);

    double dt = 0.1;
    double tf = 5.0;
    int N = tf / dt;
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    X.col(0) = x0;

    // estimated parameters (design our controller with these)
    CartpoleParam param_est{1.0, 0.2, 0.5};

    // real parameters (simulate our system with these)
    CartpoleParam param_real{1.2, 0.16, 0.55};

    // cost terms
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.01, 0.01);

    Eigen::MatrixXd R = 1 * Eigen::MatrixXd::Identity(nu, nu);

    auto jacobi = ForwardDiff::jacobian(
        [&param_est](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(param_est, x, u); }, xgoal,
        ugoal);
    auto [Ad, Bd] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
    auto result = robotics::discreteTimeLinearQuadraticRegulator(Ad, Bd, Q, R);
    Eigen::MatrixXd Kinf = result.K;

    std::cout << "Kinf=" << Kinf << std::endl;

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -Kinf * (X.col(i) - xgoal) + ugoal;
        std::cout << "u=" << u << std::endl;
        for (int k = 0; k < nu; ++k) {
            u(k) = std::clamp(u(k), -3.0, 3.0);
        }
        std::cout << "clamp u=" << u << std::endl;
        X.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&param_real, &u](const Eigen::VectorXd &x) { return dynamics(param_real, x, u); }, X.col(i), dt);
    }
    std::cout << "X=" << X.col(N - 1) << std::endl;
    EXPECT_LT((X.col(N - 1) - xgoal).norm(), 0.1);
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> generateTraj(int N, double dt) {
    int nx = 4;
    int nu = 1;
    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::VectorXd ugoal = Eigen::VectorXd::Zero(nu);
    // initial condition (slightly off of our linearization point)
    Eigen::Vector4d x0 = xgoal + Eigen::Vector4d(1.5, utils::radians(-20.0), 0.3, 0);

    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    X.col(0) = x0;

    Eigen::MatrixXd Ubar = Eigen::MatrixXd::Zero(nx, N - 1);

    // estimated parameters (design our controller with these)
    CartpoleParam param_est{1.0, 0.2, 0.5};

    // real parameters (simulate our system with these)
    CartpoleParam param_real{1.2, 0.16, 0.55};

    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.05, 0.1);

    Eigen::MatrixXd R = 0.1 * Eigen::MatrixXd::Identity(nu, nu);

    auto jacobi = ForwardDiff::jacobian(
        [&param_est](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(param_est, x, u); }, xgoal,
        ugoal);
    auto [Ad, Bd] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
    auto result = robotics::discreteTimeLinearQuadraticRegulator(Ad, Bd, Q, R);
    Eigen::MatrixXd Kinf = result.K;

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -Kinf * (X.col(i) - xgoal) + ugoal;
        Ubar.col(i) = u;
        X.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&param_real, &u](const Eigen::VectorXd &x) { return dynamics(param_real, x, u); }, X.col(i), dt);
    }
    return {X, Ubar};
}

TEST(LQRForNonlinearSystemTest, TVLQR) {
    int nx = 4;
    int nu = 1;
    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::VectorXd ugoal = Eigen::VectorXd::Zero(nu);
    // initial condition (slightly off of our linearization point)
    Eigen::Vector4d x0 = xgoal + Eigen::Vector4d(1.5, utils::radians(-20.0), 0.3, 0);

    double dt = 0.05;
    double tf = 4.0;
    int N = tf / dt;
    // generate trajectory
    auto [Xbar, Ubar] = generateTraj(N, dt);

    // states (initial condition of zeros)
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(nx, N);
    X.col(0) = x0;

    // estimated parameters (design our controller with these)
    CartpoleParam param_est{1.0, 0.2, 0.5};

    // real parameters (simulate our system with these)
    CartpoleParam param_real{1.2, 0.16, 0.55};

    // cost terms
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.05, 0.1);

    Eigen::MatrixXd Qf = 10 * Q;
    Eigen::MatrixXd R = 0.05 * Eigen::MatrixXd::Identity(nu, nu);

    std::vector<Eigen::MatrixXd> A_list(N - 1);
    std::vector<Eigen::MatrixXd> B_list(N - 1);
    for (int i = 0; i < N - 1; ++i) {
        auto jacobi = ForwardDiff::jacobian(
            [&param_est](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(param_est, x, u); },
            Xbar.col(i + 1), Ubar.col(i));
        auto [A, B] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
        A_list[i] = std::move(A);
        B_list[i] = std::move(B);
    }

    const auto &K = robotics::discreteTimeVaryLinearQuadraticRegulator(A_list, B_list, Q, R, Qf, N).K;

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -K[i] * (X.col(i) - Xbar.col(i + 1)) + Ubar.col(i);
        X.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&param_real, &u](const Eigen::VectorXd &x) { return dynamics(param_real, x, u); }, X.col(i), dt);
    }
    double gap = (X.col(N - 1) - xgoal).norm();
    EXPECT_LT(gap, 0.2);
    EXPECT_GT(gap, 1e-6);
}

// optimal rendezvous and docking

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> createDynamics(double dt) {
    double mu = 3.986004418e14; // standard gravitational parameter
    double a = 6971100.0;       // semi-major axis of ISS
    double n = std::sqrt(mu / (std::pow(a, 3)));

    // continuous time dynamics
    Eigen::MatrixXd A(6, 6);
    A << 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 3 * n * n, 0, 0, 0, 2 * n, 0, 0, 0, 0, -2 * n, 0, 0, 0,
        0, -n * n, 0, 0, 0;
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(6, 3);
    B.block(3, 0, 3, 3) = 0.1 * Eigen::Matrix3d::Identity();

    return robotics::zeroOrderHold(A, B, dt);
}

std::vector<Eigen::Vector3d> createCircle(int N_circ) {
    const double R = 1.1;
    std::vector<Eigen::Vector3d> points;
    points.reserve(N_circ);

    // 生成角度范围 [-π/2, 2π + π/2]
    for (int i = 0; i < N_circ; ++i) {
        double theta = (-M_PI_2) + (2 * M_PI + M_PI) * i / (N_circ - 1.0);
        double x = R * std::cos(theta);
        double y = -3.0;
        double z = R * std::sin(theta) + 3.0;
        points.emplace_back(x, y, z);
    }
    return points;
}

std::vector<Eigen::Vector3d> linearInterpolate(const Eigen::Vector3d &start, const Eigen::Vector3d &end,
                                               int num_points) {
    std::vector<Eigen::Vector3d> segment;
    segment.reserve(num_points);
    for (int i = 0; i < num_points; ++i) {
        double t = static_cast<double>(i) / (num_points - 1);
        segment.push_back(start + t * (end - start));
    }
    return segment;
}

std::vector<Eigen::VectorXd> desiredTrajectory(const Eigen::VectorXd &x0, const Eigen::VectorXd &xg, int N, double dt) {
    const int N_circle = 65;
    const int N_pre = 10;
    const int N_post1 = 9;
    const int N_post2 = 18;

    // 生成轨迹段
    auto circle = createCircle(N_circle);
    auto pre_circle = linearInterpolate(x0.head<3>(), circle.front(), N_pre + 1);

    Eigen::Vector3d intermediate_end(xg[0], -3.0, xg[2]);
    auto post1 = linearInterpolate(circle.back(), intermediate_end, N_post1);
    auto post2 = linearInterpolate(intermediate_end, xg.head<3>(), N_post2);

    // 合并轨迹点
    std::vector<Eigen::Vector3d> positions;
    positions.insert(positions.end(), pre_circle.begin(), pre_circle.end());
    positions.insert(positions.end(), circle.begin() + 1, circle.end() - 1);
    positions.insert(positions.end(), post1.begin(), post1.end());
    positions.insert(positions.end(), post2.begin() + 1, post2.end());

    // 计算速度
    std::vector<Eigen::Vector3d> velocities;
    for (size_t i = 0; i < positions.size() - 1; ++i) {
        velocities.push_back((positions[i + 1] - positions[i]) / dt);
    }
    velocities.push_back(Eigen::Vector3d::Zero()); // 补零

    // 组合状态向量 [位置; 速度]
    std::vector<Eigen::VectorXd> X_desired;
    X_desired.reserve(N);
    for (int i = 0; i < N; ++i) {
        Eigen::VectorXd state(6);
        state << positions[i], velocities[i];
        X_desired.push_back(state);
    }

    return X_desired;
}

std::vector<Eigen::VectorXd> desiredTrajectoryLong(const Eigen::VectorXd &x0, const Eigen::VectorXd &xg, int N,
                                                   double dt) {
    VERNON_EXPECT(N % 2 == 0, "N must be even");

    auto first_half = desiredTrajectory(x0, xg, N / 2, dt);
    std::vector<Eigen::VectorXd> full_traj = first_half;

    // 填充后半部分为目标状态
    for (int i = 0; i < N / 2; ++i) {
        full_traj.push_back(xg);
    }

    return full_traj;
}

TEST(LQRForNonlinearSystemTest, RendezvousAndDocking) {
    double dt = 1.0;
    auto [A, B] = createDynamics(dt);
    int nx = B.rows();
    int nu = B.cols();
    Eigen::VectorXd x(nx);
    x << 1, 3, -0.3, 0.2, 0.4, -0.5;
    Eigen::VectorXd u(nu);
    u << -0.1, 0.5, 0.3;

    Eigen::VectorXd ref_x(nx);
    ref_x << 1.195453, 3.424786, -0.78499972, 0.190925, 0.4495759, -0.4699993;
    EXPECT_TRUE((A * x + B * u).isApprox(ref_x, 1e-3));
    EXPECT_TRUE(std::abs(A.determinant() - 1) < 1e-8);
    EXPECT_TRUE(std::abs(B.lpNorm<Eigen::Infinity>() - 0.0999999803) < 1e-5);

    Eigen::VectorXd x0(nx);
    x0 << -2, -4, 2, 0, 0, 0;
    Eigen::VectorXd xg(nx);
    xg << 0, -0.68, 3.05, 0, 0, 0;

    Eigen::VectorXd u_max = 0.4 * Eigen::VectorXd::Ones(nu);
    Eigen::VectorXd u_min = -u_max;

    int N = 120;
    std::vector<Eigen::VectorXd> X_ref = desiredTrajectoryLong(x0, xg, 200, dt);

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    auto result = robotics::discreteTimeFiniteHorizonLinearQuadraticRegulator(A, B, Q, R, Qf, N);

    Eigen::MatrixXd X_sim = Eigen::MatrixXd::Zero(nx, N);
    Eigen::MatrixXd U_sim = Eigen::MatrixXd::Zero(nx, N - 1);
    X_sim.col(0) = x0;

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -result.K[i] * (X_sim.col(i) - X_ref[i]);
        for (int i = 0; i < nu; ++i) {
            u(i) = std::clamp(u(i), u_min(i), u_max(i));
        }
        U_sim.col(i) = u;

        X_sim.col(i + 1) = A * X_sim.col(i) + B * U_sim.col(i);
    }

    Eigen::Vector3d max_xyz(X_sim.row(0).maxCoeff(), X_sim.row(1).maxCoeff(), X_sim.row(2).maxCoeff());
    Eigen::Vector3d min_xyz(X_sim.row(0).minCoeff(), X_sim.row(1).minCoeff(), X_sim.row(2).minCoeff());
    EXPECT_LT((X_sim.col(N - 1) - xg).norm(), 0.01);
    EXPECT_GE(max_xyz.z(), 4);
    EXPECT_LE(min_xyz.z(), 2);
    EXPECT_GE(max_xyz.x(), 1);
    EXPECT_LE(U_sim.lpNorm<Eigen::Infinity>(), 0.4);
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> convexTrajopt(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                                          const std::vector<Eigen::VectorXd> &X_ref,
                                                          const Eigen::VectorXd &x0, const Eigen::VectorXd &xg,
                                                          const Eigen::VectorXd &u_min, const Eigen::VectorXd &u_max,
                                                          int N) {
    int nx = B.rows();
    int nu = B.cols();

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);

    MathematicalProgram prog;
    // x[0], x[1], ..., x[N-1]
    MatrixXDecisionVariable X = prog.newContinuousVariables(nx, N, "x");
    // u[0], u[1], ..., u[N-2]
    MatrixXDecisionVariable U = prog.newContinuousVariables(nu, N - 1, "u");

    for (int i = 0; i < N - 1; ++i) {
        // cost += 0.5*(x[i]-X_ref[i])^T*Q*(x[i]-X_ref[i])+0.5*u[i]^T*R*u[i];
        prog.addQuadraticCost(Q, -Q * X_ref[i], X.col(i));
        prog.addQuadraticCost(R, Eigen::VectorXd::Zero(nu), U.col(i));
    }
    // = (x[i]^T*Q - x_ref[i]^T*Q)(x[i]-x_ref[i])
    // = x[i]^T*Q*x[i] - x[i]^T*Q*x_ref[i] - x_ref[i]^T*Q*x[i] + x_ref[i]^T*Q*x_ref[i]

    // x[0] = x_icp
    prog.addBoundingBoxConstraint(x0, x0, X.col(0));
    // x[N-1] = xg
    prog.addBoundingBoxConstraint(xg, xg, X.col(N - 1));

    for (int i = 0; i < N - 1; ++i) {
        // u_min <= u[i]<=u_max
        prog.addBoundingBoxConstraint(u_min, u_max, U.col(i));
        // symbolic x[i+1] = A*x[i]+B*u[i];
        prog.addConstraint(X.col(i + 1) - A * X.col(i) - B * U.col(i), Eigen::VectorXd::Zero(nx),
                           Eigen::VectorXd::Zero(nx));
    }
    // x[i](1) <= xg(1)
    prog.addBoundingBoxConstraint(-std::numeric_limits<double>::infinity(), xg(1), X.row(1));

    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
    MathematicalProgramResult result = solver.solve(prog, std::nullopt, solver_options);

    VERNON_EXPECT(result.is_success(), "Sovler failed!");
    return {result.getSolution(X), result.getSolution(U)};
}

TEST(LQRForNonlinearSystemTest, RendezvousAndDockingConvexTrajopt) {
    double dt = 1.0;
    auto [A, B] = createDynamics(dt);
    int nx = B.rows();
    int nu = B.cols();

    Eigen::VectorXd x0(nx);
    x0 << -2, -4, 2, 0, 0, 0;
    Eigen::VectorXd xg(nx);
    xg << 0, -0.68, 3.05, 0, 0, 0;

    Eigen::VectorXd u_max = 0.4 * Eigen::VectorXd::Ones(nu);
    Eigen::VectorXd u_min = -u_max;

    int N = 100;
    std::vector<Eigen::VectorXd> X_ref = desiredTrajectory(x0, xg, N, dt);

    auto [X_cvx, U_cvx] = convexTrajopt(A, B, X_ref, x0, xg, u_min, u_max, N);

    Eigen::MatrixXd X_sim = Eigen::MatrixXd::Zero(nx, N);
    X_sim.col(0) = x0;

    for (int i = 0; i < N - 1; ++i) {
        X_sim.col(i + 1) = A * X_sim.col(i) + B * U_cvx.col(i);
    }
    EXPECT_LT((X_sim.col(N - 1) - xg).norm(), 0.01);
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> convexMpc(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                                      const std::vector<Eigen::VectorXd> &X_ref_window,
                                                      const Eigen::VectorXd &xic, const Eigen::VectorXd &xg,
                                                      const Eigen::VectorXd &u_min, const Eigen::VectorXd &u_max,
                                                      int N_mpc) {
    int nx = B.rows();
    int nu = B.cols();

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    MathematicalProgram prog;
    // x[0], x[1], ..., x[N-1]
    MatrixXDecisionVariable X = prog.newContinuousVariables(nx, N_mpc, "x");
    // u[0], u[1], ..., u[N-2]
    MatrixXDecisionVariable U = prog.newContinuousVariables(nu, N_mpc - 1, "u");

    for (int i = 0; i < N_mpc - 1; ++i) {
        // cost += 0.5*(x[i]-X_ref[i])^T*Q*(x[i]-X_ref[i])+0.5*u[i]^T*R*u[i];
        prog.addQuadraticCost(Q, -Q * X_ref_window[i], X.col(i));
        prog.addQuadraticCost(R, Eigen::VectorXd::Zero(nu), U.col(i));
    }
    // = (x[i]^T*Q - x_ref[i]^T*Q)(x[i]-x_ref[i])
    // = x[i]^T*Q*x[i] - x[i]^T*Q*x_ref[i] - x_ref[i]^T*Q*x[i] + x_ref[i]^T*Q*x_ref[i]
    prog.addQuadraticCost(Qf, -Qf * X_ref_window[N_mpc - 1], X.col(N_mpc - 1));
    // x[0] = x_icp
    prog.addBoundingBoxConstraint(xic, xic, X.col(0));

    for (int i = 0; i < N_mpc - 1; ++i) {
        // u_min <= u[i]<=u_max
        prog.addBoundingBoxConstraint(u_min, u_max, U.col(i));
        // symbolic x[i+1] = A*x[i]+B*u[i];
        prog.addConstraint(X.col(i + 1) - A * X.col(i) - B * U.col(i), Eigen::VectorXd::Zero(nx),
                           Eigen::VectorXd::Zero(nx));
    }
    // x[i](1) <= xg(1)
    prog.addBoundingBoxConstraint(-std::numeric_limits<double>::infinity(), xg(1), X.row(1));
    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
    MathematicalProgramResult result = solver.solve(prog, std::nullopt, solver_options);

    VERNON_EXPECT(result.is_success(), "Sovler failed!");
    return {result.getSolution(X), result.getSolution(U)};
}

// 根据旋转向量生成方向余弦矩阵 (罗德里格斯公式)
Eigen::Matrix3d dcmFromPhi(const Eigen::Vector3d &phi) {
    const double theta = phi.norm();

    if (theta < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }

    const Eigen::Vector3d r = phi / theta;
    const Eigen::Matrix3d S = utils::euclideanCross(r);

    return Eigen::Matrix3d::Identity() + std::sin(theta) * S + (1 - std::cos(theta)) * S * S;
}

// 状态估计函数
Eigen::VectorXd stateEstimate(const Eigen::VectorXd &xi, const Eigen::VectorXd &xg) {
    static std::random_device rd;
    static std::mt19937 gen(rd());

    if ((xi - xg).norm() < 1.0) {
        return xi;
    } else {
        // 配置随机数分布
        // std::normal_distribution<double> pos_dist(0.0, 0.01);   // 位置噪声
        // std::normal_distribution<double> vel_dist(0.0, 0.0001); // 速度噪声

        // Eigen::VectorXd noisy = xi;
        // // 添加位置噪声
        // for (int i = 0; i < 3; ++i)
        //     noisy(i) += pos_dist(gen);
        // // 添加速度噪声
        // for (int i = 3; i < 6; ++i)
        //     noisy(i) += vel_dist(gen);
        // return noisy;
        double position_delta = 0.01;
        double velocity_delta = 0.0001;
        Eigen::VectorXd noisy = xi;
        noisy.segment(0, 3) = position_delta * utils::randn<double>(3);
        noisy.segment(3, 3) = velocity_delta * utils::randn<double>(3);
        return xi + noisy;
    }
}

// 推进器模型
Eigen::Vector3d thrusterModel(const Eigen::VectorXd &xi, const Eigen::VectorXd &xg, const Eigen::Vector3d &u) {
    if ((xi - xg).norm() < 1.0) {
        return u;
    } else {
        // 创建3度旋转扰动
        const Eigen::Vector3d phi = utils::radians(3.0) * Eigen::Vector3d(0.3, 0.6, -0.8);
        const Eigen::Matrix3d misalignment = dcmFromPhi(phi);

        // 创建缩放矩阵
        const Eigen::DiagonalMatrix<double, 3> scale(0.95, 1.03, 1.01);

        return misalignment * scale * u;
    }
}

TEST(LQRForNonlinearSystemTest, RendezvousAndDockingConvexMpc) {
    double dt = 1.0;
    auto [A, B] = createDynamics(dt);
    int nx = B.rows();
    int nu = B.cols();

    Eigen::VectorXd x0(nx);
    x0 << -2, -4, 2, 0, 0, 0;
    Eigen::VectorXd xg(nx);
    xg << 0, -0.68, 3.05, 0, 0, 0;

    Eigen::VectorXd u_max = 0.4 * Eigen::VectorXd::Ones(nu);
    Eigen::VectorXd u_min = -u_max;

    int N = 100;
    std::vector<Eigen::VectorXd> X_ref = desiredTrajectory(x0, xg, N, dt);
    for (int i = 0; i < N; ++i) {
        X_ref.emplace_back(xg);
    }

    int N_mpc = 20;

    int N_sim = N + 20;

    Eigen::MatrixXd X_sim = Eigen::MatrixXd::Zero(nx, N_sim);
    X_sim.col(0) = x0;
    Eigen::MatrixXd U_sim = Eigen::MatrixXd::Zero(nu, N_sim - 1);

    for (int i = 0; i < N_sim - 1; ++i) {
        // get state estimate
        Eigen::VectorXd xi_estimate = stateEstimate(X_sim.col(i), xg);

        std::vector<Eigen::VectorXd> X_ref_tilde(X_ref.begin() + i, X_ref.begin() + i + N_mpc);
        auto [X_cvx, U_cvx] = convexMpc(A, B, X_ref_tilde, xi_estimate, xg, u_min, u_max, N_mpc);
        Eigen::VectorXd u_mpc = U_cvx.col(0);
        U_sim.col(i) = thrusterModel(X_sim.col(i), xg, u_mpc);
        X_sim.col(i + 1) = A * X_sim.col(i) + B * U_sim.col(i);
    }
    EXPECT_LT((X_sim.col(N_sim - 1) - xg).norm(), 1e-3);
}

// class LQRTest : public AppTestEnvironment {};

// TEST_F(LQRTest, InfiniteLQR) {
//     URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
//     std::shared_ptr<Robot> robot = std::make_shared<Robot>();
//     loader >> *robot;
//     auto multibody = static_cast<physics::MultiBody *>(robot->physicsMaterial());
//     std::shared_ptr<LinearQuadraticRegulator<physics::MultiBody>> controller =
//         std::make_shared<LinearQuadraticRegulator<physics::MultiBody>>(multibody);
//     controller->setAffineSystem();
//     controller->setTargetPosition();
//     EXPECT_NO_THROW(controller->step());
//     std::cout << "LQR_force = " << multibody->generalizedForce() << std::endl;
// }
