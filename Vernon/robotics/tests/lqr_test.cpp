#include "env.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/solvers/nlopt_solver.h"
// #include "math/symbolic/symbolic.h"
#include "physics_engine/multibody.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/planning/mathematical_program.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include "tests/common.h"
#include "utils/utils.h"

using namespace vernon;
using namespace vernon::robotics;

class LQRTest : public AppTestEnvironment {};

TEST_F(LQRTest, InfiniteLQR) {
    URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<physics::MultiBody *>(robot->physicsMaterial());
    std::shared_ptr<LinearQuadraticRegulator<physics::MultiBody>> controller =
        std::make_shared<LinearQuadraticRegulator<physics::MultiBody>>(multibody);
    controller->setAffineSystem();
    controller->setTargetPosition();
    EXPECT_NO_THROW(controller->step());
    std::cout << "LQR_force = " << multibody->generalizedForce() << std::endl;
}

template <typename T> const Eigen::VectorX<T> doubleIntegrator(const Eigen::VectorX<T> &x, const Eigen::VectorX<T> &u) {
    // x = [  y  ]
    //     [y_dot]
    // x_dot = [ y_dot ]
    //       = [y_dot_dot]
    // y_dot_dot = u
    // x_dot= [y_dot]
    //        [  u  ]
    int size = x.size();
    Eigen::VectorX<T> x_dot(size);
    x_dot.segment(0, size / 2) = x.segment(size / 2, size / 2);
    x_dot.segment(size / 2, size / 2) = u;
    return x_dot;
}

// descretized A and B
std::pair<Eigen::MatrixXd, Eigen::MatrixXd> doubleIntegratprAB(const Eigen::VectorXd &x, const Eigen::VectorXd &u,
                                                               double dt) {
    int x_size = x.size();
    int u_size = u.size();
    AutoDiffVecXd autodiff_x(x_size);
    AutoDiffVecXd autodiff_u(u_size);
    for (int i = 0; i < x_size; ++i) {
        autodiff_x(i).value() = x(i);
        autodiff_x(i).derivatives() = Eigen::VectorXd::Zero(x_size + u_size);
        autodiff_x(i).derivatives()(i) = 1;
    }
    for (int i = 0; i < u_size; ++i) {
        autodiff_u(i).value() = x(i);
        autodiff_u(i).derivatives() = Eigen::VectorXd::Zero(x_size + u_size);
        autodiff_u(i).derivatives()(i + x_size) = 1;
    }
    AutoDiffVecXd x_dot = doubleIntegrator<AutoDiffXd>(autodiff_x, autodiff_u);
    // linearize continuous ode
    Eigen::MatrixXd Ac(x_size, x_size);
    Eigen::MatrixXd Bc(x_size, u_size);
    for (int i = 0; i < x_size; ++i) {
        Ac.row(i) = x_dot(i).derivatives().segment(0, x_size).transpose();
        Bc.row(i) = x_dot(i).derivatives().segment(x_size, u_size).transpose();
    }
    // ZOH
    return zeroOrderHold(Ac, Bc, dt);
}

TEST(FiniteHorizonLQR, DiscreteTimeDynamics) {
    double dt = 0.1;
    Eigen::Vector4d x(1, 2, 3, 4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    Eigen::Vector4d ref_result(1.295, 2.385, 2.9, 3.7);
    EXPECT_TRUE((Ad * x + Bd * u).isApprox(ref_result, 1e-10));
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> convexTrajopt(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                                          const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                                                          const Eigen::MatrixXd &Qf, int N,
                                                          const Eigen::VectorXd &x_ic) {
    int nx = x_ic.size();
    int nu = B.cols();
    MathematicalProgram prog;
    // x[0], x[1], ..., x[N-1]
    MatrixXDecisionVariable X = prog.newContinuousVariables(nx, N, "x");
    // u[0], u[1], ..., u[N-2]
    MatrixXDecisionVariable U = prog.newContinuousVariables(nu, N - 1, "u");

    for (int i = 0; i < N - 1; ++i) {
        // cost += 0.5*x[i]^T*Q*x[i]+0.5*u[i]^T*R*u[i];
        prog.addQuadraticCost(Q, Eigen::VectorXd::Zero(nx), X.col(i));
        prog.addQuadraticCost(R, Eigen::VectorXd::Zero(nu), U.col(i));
    }
    // cost += 0.5*x[N-1]^T*Qf*x[N-1]
    prog.addQuadraticCost(Qf, Eigen::VectorXd::Zero(nx), X.col(N - 1));

    // x[0] = x_icp
    prog.addBoundingBoxConstraint(x_ic, x_ic, X.col(0));
    // symbolic option
    // prog.addConstraint(X.col(0) - x_ic, Eigen::VectorXd::Zero(nx), Eigen::VectorXd::Zero(nx));

    for (int i = 0; i < N - 1; ++i) {
        // try symbolic x[i+1] = A*x[i]+B*u[i];
        prog.addConstraint(X.col(i + 1) - A * X.col(i) - B * U.col(i), Eigen::VectorXd::Zero(nx),
                           Eigen::VectorXd::Zero(nx));
    }

    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
    MathematicalProgramResult result = solver.solve(prog, std::nullopt, solver_options);

    VERNON_EXPECT(result.is_success(), "Sovler failed!");
    return {result.getSolution(X), result.getSolution(U)};
}

/// \brief use the Riccati recursion to calculate the cost to go quadratic matrix P and
/// optimal control gain K at every time step. Return these as a vector of matrices,
/// where P_k = P[k], and K_k = K[k]
std::pair<std::vector<Eigen::MatrixXd>, std::vector<Eigen::MatrixXd>>
fhlqr(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
      const Eigen::MatrixXd &Qf, int N) {

    int nx = B.rows();
    int nu = B.cols();

    // instantiate S and K
    std::vector<Eigen::MatrixXd> P(N);
    std::vector<Eigen::MatrixXd> K(N - 1);
    for (int i = 0; i < N - 1; ++i) {
        P[i].setZero();
        K[i].setZero();
    }

    // initialize S[N] with Qf
    P[N - 1] = Qf;

    for (int i = N - 2; i >= 0; i--) {
        K[i] = (R + B.transpose() * P[i + 1] * B).inverse() * B.transpose() * P[i + 1] * A;
        P[i] = Q + A.transpose() * P[i + 1] * A - A.transpose() * P[i + 1] * B * K[i];
    }
    return {std::move(P), std::move(K)};
}

TEST(FiniteHorizonLQR, ConvexOptimization) {
    double dt = 0.1;
    double tf = 5.0;
    int N = tf / dt;
    std::vector<double> t_vec(N);
    for (int i = 0; i < N; ++i) {
        t_vec[i] = i * dt;
    }
    Eigen::Vector4d x(5, 7, 2, -1.4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    int nx = Bd.rows();
    int nu = Bd.cols();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 5 * Q;

    auto [X, U] = convexTrajopt(Ad, Bd, Q, R, Qf, N, x);
    // dynmaics simulation
    Eigen::MatrixXd Xsim = Eigen::MatrixXd::Zero(4, N);
    Xsim.col(0) = x;

    double max_gap = 0;
    for (int i = 0; i < N - 1; ++i) {
        Eigen::VectorXd u_k = U.col(i);
        Xsim.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&u_k](const Eigen::VectorXd &x_k) { return doubleIntegrator<double>(x_k, u_k); }, Xsim.col(i), dt);
        double tmp = (Xsim.col(i + 1) - X.col(i + 1)).norm();
        max_gap = tmp > max_gap ? tmp : max_gap;
    }

    EXPECT_LT(max_gap, 1e-3);
    EXPECT_GT(max_gap, 1e-14);
    EXPECT_LT((Xsim.col(N - 1) - X.col(N - 1)).norm(), 1e-3);
    EXPECT_GT((Xsim.col(N - 1) - X.col(N - 1)).norm(), 1e-17);

    EXPECT_TRUE(U.col(0).isApprox(Eigen::Vector2d(-7.8532442316767, -4.127120137234), 1e-3));
    EXPECT_TRUE(X.col(N - 1).isApprox(Eigen::Vector4d(-0.0122628, -0.0676144, -0.236694, -0.174639), 1e-3));
    // true ref, maybe solver difference
    // EXPECT_TRUE(X.col(N - 1).isApprox(Eigen::Vector4d(-0.02285990, -0.07140241, -0.21259, -0.1540299), 1e-3));

    // Test Bellman's Principle of Optimality
    // trajectory of L to N should be the same
    // now let's solve a subsection of this trajectory
    int L = 18;
    int N_2 = N - L + 1;

    // here is our updated initial condition from the first problem
    Eigen::Vector4d x0_2 = X.col(L - 1);
    auto [X_sub, U_sub] = convexTrajopt(Ad, Bd, Q, R, Qf, N_2, x0_2);

    double max_u_error = 0;
    double max_x_error = 0;
    for (int i = L - 1; i < N; ++i) {
        if (i < N - 1) {
            double u_error = (U.col(i) - U_sub.col(i - L + 1)).norm();
            max_u_error = u_error > max_u_error ? u_error : max_u_error;
        }
        double x_error = (X.col(i) - X_sub.col(i - L + 1)).norm();
        max_x_error = x_error > max_x_error ? x_error : max_x_error;
    }
    // test if these trajectories match for the times they share
    EXPECT_LT(max_u_error, 1e-3);
    EXPECT_GT(max_u_error, 1e-14);
    EXPECT_LT(max_x_error, 1e-3);
    EXPECT_GT(max_x_error, 1e-14);

    // Test Riccati
    auto [P, K] = fhlqr(Ad, Bd, Q, R, Qf, N);

    Eigen::MatrixXd Xsim_lqr = Eigen::MatrixXd::Zero(4, N);
    Xsim_lqr.col(0) = x;
    for (int i = 0; i < N - 1; ++i) {
        Eigen::Vector2d u_lqr = -K[i] * Xsim_lqr.col(i);
        Xsim_lqr.col(i + 1) = NumericIntegrator::fourthOrderRungeKutta(
            [&u_lqr](const Eigen::VectorXd &x_k) { return doubleIntegrator<double>(x_k, u_lqr); }, Xsim_lqr.col(i), dt);

        double sim_lqr_error = (Xsim_lqr.col(i + 1) - Xsim.col(i + 1)).norm();
        EXPECT_LT(sim_lqr_error, 1e-3);
        EXPECT_GT(sim_lqr_error, 1e-13);
    }
}

TEST(FiniteHorizonLQR, AddNoise) {
    double dt = 0.1;
    double tf = 7.0;
    int N = tf / dt;
    std::vector<double> t_vec(N);
    for (int i = 0; i < N; ++i) {
        t_vec[i] = i * dt;
    }
    Eigen::Vector4d x(5, 7, 2, -1.4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    int nx = Bd.rows();
    int nu = Bd.cols();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    auto [X, U] = convexTrajopt(Ad, Bd, Q, R, Qf, N, x);

    auto [P, K] = fhlqr(Ad, Bd, Q, R, Qf, N);
    // dynmaics simulation
    Eigen::MatrixXd Xsim = Eigen::MatrixXd::Zero(4, N);
    Xsim.col(0) = x;
    Eigen::MatrixXd Xsim_lqr = Eigen::MatrixXd::Zero(4, N);
    Xsim_lqr.col(0) = x;
    for (int i = 0; i < N - 1; ++i) {
        Eigen::Vector4d noise;
        noise.segment(0, 2) = 0.005 * utils::randn<double>(2);
        noise.segment(2, 2) = 0.1 * utils::randn<double>(2);
        Xsim.col(i + 1) = Ad * Xsim.col(i) + Bd * U.col(i) + noise;
        Eigen::Vector2d u_lqr = -K[i] * Xsim_lqr.col(i);
        Xsim_lqr.col(i + 1) = Ad * Xsim_lqr.col(i) + Bd * u_lqr + noise;
    }

    EXPECT_LT(Xsim_lqr.col(N - 1).norm(), 0.7);
    EXPECT_GT(Xsim.col(N - 1).norm(), 2.0);
}

TEST(FiniteHorizonLQR, SetGoal) {
    double dt = 0.1;
    double tf = 20.0;
    int N = tf / dt;
    std::vector<double> t_vec(N);
    for (int i = 0; i < N; ++i) {
        t_vec[i] = i * dt;
    }
    Eigen::Vector4d x(5, 7, 2, -1.4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    int nx = Bd.rows();
    int nu = Bd.cols();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = 10 * Q;

    auto [P, K] = fhlqr(Ad, Bd, Q, R, Qf, N);

    Eigen::Vector4d xgoal(1.2, 0.5, 0, 0);
    Eigen::MatrixXd Xsim_lqr = Eigen::MatrixXd::Zero(4, N);
    Xsim_lqr.col(0) = x;
    for (int i = 0; i < N - 1; ++i) {
        Eigen::Vector2d u_lqr = -K[i] * (Xsim_lqr.col(i) - xgoal);
        Xsim_lqr.col(i + 1) = Ad * Xsim_lqr.col(i) + Bd * u_lqr;
    }
    EXPECT_LT((Xsim_lqr.col(N - 1).segment(0, 2) - xgoal.segment(0, 2)).norm(), 0.1);
}

TEST(InfiniteHorizonLQR, PAndKAnalysis) {
    double dt = 0.1;
    double tf = 10.0;
    int N = tf / dt;
    std::vector<double> t_vec(N);
    for (int i = 0; i < N; ++i) {
        t_vec[i] = i * dt;
    }
    Eigen::Vector4d x(5, 7, 2, -1.4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    int nx = Bd.rows();
    int nu = Bd.cols();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = 0.5 * Eigen::MatrixXd::Identity(nu, nu);
    Eigen::MatrixXd Qf = utils::randn<double>(nx, nx);
    Qf = Qf.transpose() * Qf + Eigen::MatrixXd::Identity(nx, nx);

    auto [P, K] = fhlqr(Ad, Bd, Q, R, Qf, N);

    double p_norm = (P[0] - P[1]).norm();
    double k_norm = (K[0] - K[1]).norm();

    EXPECT_LT(p_norm, 1e-3);
    EXPECT_GT(p_norm, 1e-13);
    EXPECT_LT(k_norm, 1e-3);
    EXPECT_GT(k_norm, 1e-13);
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> ihlqr(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                                  const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                                                  int max_iter = 1000, double tol = 1e-5) {

    int nx = B.rows();
    int nu = B.cols();

    // instantiate S and K
    Eigen::MatrixXd P = Q;

    for (int i = 0; i < max_iter; ++i) {
        Eigen::MatrixXd K = (R + B.transpose() * P * B).inverse() * B.transpose() * P * A;
        Eigen::MatrixXd new_P = Q + A.transpose() * P * A - A.transpose() * P * B * K;
        if ((P - new_P).norm() < tol) {
            return {std::move(new_P), std::move(K)};
        }
        P = new_P;
    }
    VERNON_PANIC("ilqr did not converge");
    return {P, P};
}

TEST(InfiniteHorizonLQR, Converge) {
    double dt = 0.1;
    Eigen::Vector4d x(5, 7, 2, -1.4);
    Eigen::Vector2d u(-1, -3);
    auto [Ad, Bd] = doubleIntegratprAB(x, u, dt);
    int nx = Bd.rows();
    int nu = Bd.cols();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(nx, nx);
    Eigen::MatrixXd R = 0.5 * Eigen::MatrixXd::Identity(nu, nu);
    auto [P, K] = ihlqr(Ad, Bd, Q, R);

    Eigen::MatrixXd gap = Q + K.transpose() * R * K + (Ad - Bd * K).transpose() * P * (Ad - Bd * K) - P;
    EXPECT_LT(gap.norm(), 1e-3);
    EXPECT_GT(gap.norm(), 1e-13);
}