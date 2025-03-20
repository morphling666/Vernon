#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/solvers/nlopt_solver.h"
// #include "math/symbolic/symbolic.h""
#include "robotics/planning/mathematical_program.h"
#include "utils/transform.hpp"
#include "utils/utils.h"
#include <gtest/gtest.h>
#include <unsupported/Eigen/MatrixFunctions>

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

Eigen::VectorXd dynamics(const CartpoleParam &params, const Eigen::VectorXd &x, const Eigen::VectorXd &u) {
    // cartpole ODE, parametrized by params.

    // cartpole physical parameters
    double mc = params.mc;
    double mp = params.mp;
    double l = params.l;

    double g = 9.81;

    Eigen::VectorXd q = x.segment(0, 2);
    Eigen::VectorXd qd = x.segment(2, 2);

    double s = std::sin(q(1));
    double c = std::cos(q(1));

    Eigen::MatrixXd H(2, 2);
    H << mc + mp, mp * l * c, mp * l * c, mp * l * l;

    Eigen::MatrixXd C(2, 2);
    C << 0, -mp * qd(1) * l * s, 0, 0;

    Eigen::VectorXd G(2);
    G << 0, mp * g * l * s;

    Eigen::VectorXd B(2);
    B << 1, 0;

    Eigen::VectorXd qdd = -H.inverse() * (C * qd + G - B * u(0));

    Eigen::VectorXd x_dot(4);
    x_dot.segment(0, 2) = qd;
    x_dot.segment(2, 2) = qdd;
    return x_dot;
}

TEST(LQRForNonlinearSystemTest, Equilibrium) {
    int nx = 4;
    int nu = 1;

    Eigen::Vector4d xgoal(0, M_PI, 0, 0);
    Eigen::Vector<double, 1> ugoal(0);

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

    Eigen::MatrixXd Kinf = Eigen::MatrixXd::Zero(nu, nx);
}
