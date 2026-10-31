#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/optimization/mathematical_program.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/controller/finite_horizon_linear_quadratic_regulator.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "test_dynamics.h"
#include "utils/format.hpp"
#include <gtest/gtest.h>

template <typename T>
Eigen::VectorX<T> hermiteSimpson(const CartpoleParam &params, const Eigen::VectorX<T> &x1, const Eigen::VectorX<T> &x2,
                                 const Eigen::VectorX<T> &u, double dt) {
    // x_{(k+1)/2} = (x_k + x_{k+1}) / 2 + (dt / 8) * (f(x_k) - f(x_{k+1}))
    // x_k + (dt / 6) * (f(x_k) + 4*f(x_{(k+1)/2}) + f(x_{k+1})) - x_{k+1} = 0
    Eigen::VectorX<T> x_k_dot = dynamics<T>(params, x1, u);
    Eigen::VectorX<T> x_k_next_dot = dynamics<T>(params, x2, u);
    Eigen::VectorX<T> x_mid = (x1 + x2) / 2 + dt * (x_k_dot - x_k_next_dot) / 8;
    Eigen::VectorX<T> val = x1 + dt * (x_k_dot + 4 * dynamics<T>(params, x_mid, u) + x_k_next_dot) / 6 - x2;
    return val;
}

class DynamicsConstraint : public Constraint {
public:
    DynamicsConstraint(std::function<AutoDiffVecXd(const AutoDiffVecXd &)> eval_value, int constraint_num, int var_num)
        : Constraint(constraint_num, var_num, Eigen::VectorXd::Zero(constraint_num),
                     Eigen::VectorXd::Zero(constraint_num)),
          eval_value_(std::move(eval_value)) {}

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override {
        AutoDiffVecXd autodiff_y = eval_value_(x);
        for (int i = 0; i < autodiff_y.size(); ++i) {
            (*y)(i) = autodiff_y(i).value();
        }
    }

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override { *y = eval_value_(x); }

private:
    std::function<AutoDiffVecXd(const AutoDiffVecXd &)> eval_value_;
};

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> solveTraj(const CartpoleParam &params, const Eigen::MatrixXd &Q,
                                                      const Eigen::MatrixXd &R, const Eigen::MatrixXd &Qf,
                                                      const Eigen::VectorXd &x0, const Eigen::VectorXd &xg, int N,
                                                      double dt) {
    int nx = Q.rows();
    int nu = R.cols();

    MathematicalProgram prog;
    // x[0], x[1], ..., x[N-1]
    MatrixXDecisionVariable X = prog.newContinuousVariables(nx, N, "x");
    // u[0], u[1], ..., u[N-2]
    MatrixXDecisionVariable U = prog.newContinuousVariables(nu, N - 1, "u");

    for (int i = 0; i < N - 1; ++i) {
        // cost += 0.5*(x[i]-xgoal[i])^T*Q*(x[i]-xgoal[i])+0.5*u[i]^T*R*u[i];
        prog.addQuadraticCost(Q, -Q * xg, X.col(i));
        prog.addQuadraticCost(R, Eigen::VectorXd::Zero(nu), U.col(i));
    }
    // 0.5*(x[N-1]-xgoal[i])^T*Q*(x[N-1]-xgoal[i])
    prog.addQuadraticCost(Qf, -Qf * xg, X.col(N - 1));

    // x[0] = x_icp
    prog.addBoundingBoxConstraint(x0, x0, X.col(0));
    // x[N-1] = xg
    prog.addBoundingBoxConstraint(xg, xg, X.col(N - 1));

    for (int i = 0; i < N - 1; ++i) {
        // -10 <= u[i]<=10
        prog.addBoundingBoxConstraint(-10, 10, U.col(i));
        auto dynamics_constraint = std::make_shared<DynamicsConstraint>(
            [dt, nx, nu, &params](const AutoDiffVecXd &z) {
                AutoDiffVecXd x1 = z.segment(0, nx);
                AutoDiffVecXd x2 = z.segment(nx, nx);
                AutoDiffVecXd u = z.segment(2 * nx, nu);
                return hermiteSimpson<AutoDiffXd>(params, x1, x2, u, dt);
            },
            nx, 2 * nx + nu);
        prog.addConstraint(Binding<DynamicsConstraint>(dynamics_constraint, {X.col(i), X.col(i + 1), U.col(i)}));
    }

    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
    MathematicalProgramResult result = solver.solve(prog, std::nullopt, solver_options);

    VERNON_EXPECT(result.is_success(), "Sovler failed!");
    return {result.getSolution(X), result.getSolution(U)};
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> solveCartpoleSwingup() {
    // problem size
    int nx = 4;
    int nu = 1;
    double dt = 0.05;
    double tf = 2.0;
    int N = tf / dt;

    // LQR cost
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = 0.1 * Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Eigen::MatrixXd::Identity(nx, nx);

    // initial and goal states
    Eigen::Vector4d xic(0, 0, 0, 0);
    Eigen::Vector4d xg(0, M_PI, 0, 0);

    // load all useful things into params
    CartpoleParam params{1.0, 0.2, 0.5};
    return solveTraj(params, Q, R, Qf, xic, xg, N, dt);
}

TEST(DirectCollocationTest, CartpoleSwingup) {
    auto [X, U] = solveCartpoleSwingup();
    int N = X.cols();

    EXPECT_TRUE(X.col(0).isApprox(Eigen::Vector4d(0, 0, 0, 0), 1e-4));
    EXPECT_TRUE(X.col(N - 1).isApprox(Eigen::Vector4d(0, M_PI, 0, 0), 1e-4));
}

TEST(DirectCollocationTest, TrackTrajectory) {
    // problem size
    int nx = 4;
    int nu = 1;
    CartpoleParam params{1.0, 0.2, 0.5};
    auto [X, U] = solveCartpoleSwingup();
    int N = X.cols();
    double dt = 0.05;
    Eigen::VectorXd x0 = X.col(0);

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Q.diagonal() = Eigen::Vector4d(1, 1, 0.05, 0.1);
    Eigen::MatrixXd R = 0.01 * Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 100 * Q;

    Eigen::MatrixXd Xsim = Eigen::MatrixXd::Zero(nx, N);
    Eigen::MatrixXd Usim = Eigen::MatrixXd::Zero(nu, N - 1);
    Xsim.col(0) = x0;

    std::vector<Eigen::MatrixXd> A_list(N - 1);
    std::vector<Eigen::MatrixXd> B_list(N - 1);
    for (int i = 0; i < N - 1; ++i) {
        auto jacobi = ForwardDiff::jacobian(
            [&params](const AutoDiffVecXd &x, const AutoDiffVecXd &u) { return dynamics(params, x, u); }, X.col(i + 1),
            U.col(i));
        auto [A, B] = robotics::zeroOrderHold(jacobi[0], jacobi[1], dt);
        A_list[i] = std::move(A);
        B_list[i] = std::move(B);
    }

    const auto &K = robotics::discreteTimeVaryLinearQuadraticRegulator(A_list, B_list, Q, R, Qf, N).K;

    CartpoleParam params_real{1.05, 0.21, 0.48};

    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u = -K[i] * (Xsim.col(i) - X.col(i + 1)) + U.col(i);
        Xsim.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&params_real, &u](const Eigen::VectorXd &x) { return dynamics(params_real, x, u); }, Xsim.col(i), dt);
    }

    auto gap = Xsim.col(N - 1) - X.col(N - 1);
    EXPECT_GT(gap.norm(), 1e-6);
    EXPECT_LT(gap.norm(), 0.8);
}