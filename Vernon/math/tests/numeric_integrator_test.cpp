#include "macro.h"
#include "math/integrator/numeric_integrator.hpp"
#include <gtest/gtest.h>

using namespace Vernon;

struct DoublePendulumParam {
    double m1;
    double m2;
    double L1;
    double L2;
    double g;
};

template <typename T>
Eigen::Vector4<T> doublePendulumDynamics(const DoublePendulumParam &params, const Eigen::Vector4<T> &x) {
    // θ1,θ̇1,θ2,θ̇2 = x
    T theta_1 = x(0);
    T theta_1_dot = x(1);
    T theta_2 = x(2);
    T theta_2_dot = x(3);

    // system parameters
    double m1 = params.m1;
    double m2 = params.m2;
    double L1 = params.L1;
    double L2 = params.L2;
    double g = params.g;

    // dynamics
    T c = std::cos(theta_1 - theta_2);
    T s = std::sin(theta_1 - theta_2);

    Eigen::Vector4<T> x_dot;
    x_dot(0) = theta_1_dot;
    x_dot(1) = (m2 * g * std::sin(theta_2) * c -
                m2 * s * (L1 * c * theta_1_dot * theta_1_dot + L2 * theta_2_dot * theta_2_dot) -
                (m1 + m2) * g * std::sin(theta_1)) /
               (L1 * (m1 + m2 * s * s));

    x_dot(2) = theta_2_dot;
    x_dot(3) = ((m1 + m2) * (L1 * theta_1_dot * theta_1_dot * s - g * std::sin(theta_2) + g * std::sin(theta_1) * c) +
                m2 * L2 * theta_2_dot * theta_2_dot * s * c) /
               (L2 * (m1 + m2 * s * s));

    return x_dot;
}

double doublePendulumEnergy(const DoublePendulumParam &params, const Eigen::VectorXd &x) {
    // calculate the total energy(kinetic + potential) of a double pendulum given a state x

    // θ1,θ̇1,θ2,θ̇2 = x
    double theta_1 = x(0);
    double theta_1_dot = x(1);
    double theta_2 = x(2);
    double theta_2_dot = x(3);

    // system parameters
    const double &m1 = params.m1;
    const double &m2 = params.m2;
    const double &L1 = params.L1;
    const double &L2 = params.L2;
    const double &g = params.g;

    // cartesian positions / velocities of the masses
    Eigen::Vector3d r1(L1 * std::sin(theta_1), 0, -params.L1 * std::cos(theta_1) + 2);
    Eigen::Vector3d r2 = r1 + Eigen::Vector3d(params.L2 * std::sin(theta_2), 0, -params.L2 * std::cos(theta_2));
    Eigen::Vector3d v1(L1 * theta_1_dot * std::cos(theta_1), 0, L1 * theta_1_dot * std::sin(theta_1));
    Eigen::Vector3d v2 =
        v1 + Eigen::Vector3d(L2 * theta_2_dot * std::cos(theta_2), 0, L2 * theta_2_dot * std::sin(theta_2));

    // energy calculation
    double kinetic = 0.5 * (m1 * v1.dot(v1) + m2 * v2.dot(v2));
    double potential = m1 * g * r1(2) + m2 * g * r2(2);
    return kinetic + potential;
}

template <typename T>
using IntegratorFunc = std::function<Eigen::VectorXd(NumericIntegrator::ODEBase<T>, const Eigen::VectorXd &, double)>;
template <typename T>
std::vector<double> simulate(const IntegratorFunc<T> &integrator, const DoublePendulumParam &params,
                             const Eigen::Vector4d &x0, int N, double dt) {
    // store the trajectory in a vector of vectors
    std::vector<Eigen::Vector4d> X(N);
    for (int i = 0; i < N; ++i) {
        X[i].setZero();
    }
    X[0] = x0;

    // simulate the double pendulum with `forward_euler`
    for (int k = 0; k < N - 1; ++k) {
        X[k + 1] = integrator(
            [&params](const Eigen::VectorX<T> &x_k) -> Eigen::VectorX<T> {
                return doublePendulumDynamics<T>(params, x_k);
            },
            X[k], dt);
    }
    // calculate energy
    std::vector<double> E(N);
    for (int k = 0; k < N; ++k) {
        E[k] = doublePendulumEnergy(params, X[k]);
    }
    return E;
}

TEST(NumericIntegratorTest, EulerMethodCheck) {
    DoublePendulumParam params{/*m1*/ 1.0, /*m2*/ 1.0, /*L1*/ 1.0, /*L2*/ 1.0, /*g*/ 9.8};

    // initial condition
    Eigen::Vector4d x0{M_PI / 1.6, 0, M_PI / 1.8, 0};

    // time step size(s)
    double dt = 0.01;
    double tf = 2.0;

    size_t N = tf / dt;
    std::vector<double> t_vec(N);
    for (int i = 0; i < N; ++i) {
        t_vec[i] = dt * N;
    }

    // simulate the double pendulum with `forward_euler`
    std::vector<double> E1 = simulate<double>(NumericIntegrator::forwardEuler, params, x0, N, dt);
    // simulate the double pendulum with `backward_euler`
    std::vector<double> E2 = simulate<AutoDiffXd>(NumericIntegrator::backwardEuler, params, x0, N, dt);
    // simulate the double pendulum with `midpoint_implicit`
    std::vector<double> E3 = simulate<AutoDiffXd>(NumericIntegrator::midpointImplicit, params, x0, N, dt);
    // simulate the double pendulum with `hermite_simpson`
    std::vector<double> E4 = simulate<AutoDiffXd>(NumericIntegrator::hermiteSimpson, params, x0, N, dt);
    // simulate the double pendulum with `midpoint_explicit`
    std::vector<double> E5 = simulate<double>(NumericIntegrator::midpointExplicit, params, x0, N, dt);
    // simulate the double pendulum with `rk4`
    std::vector<double> E6 = simulate<double>(NumericIntegrator::fourthOrderRungeKutta, params, x0, N, dt);

    double E0 = E1[0];

    EXPECT_GT(E1.back() - E0, 2.5);
    EXPECT_LT(E1.back() - E0, 3.0);

    EXPECT_GT(E2.back() - E0, -3.0);
    EXPECT_LT(E2.back() - E0, -2.5);

    EXPECT_LT(std::abs(E3.back() - E0), 1e-2);
    EXPECT_LT(std::abs(E0 - E4.back()), 1e-4);
    EXPECT_LT(std::abs(E0 - E5.back()), 1e-1);
    EXPECT_LT(std::abs(E0 - E6.back()), 1e-4);

    // display(plot(t_vec, hcat(X...)',xlabel = "time (s)", label = ["θ₁" "θ̇₁ dot" "θ₂" "θ̇₂ dot"]))
    // display(plot(t_vec, E, xlabel = "time (s)", ylabel = "energy (J)"))
    // meshcat_animate(params,X,dt,N)
}
