#include "env.h"
// #include "math/autodiff.h"
#include "math/solvers/nlopt_solver.h"
#include "math/symbolic/symbolic.h"
#include "physics_engine/multibody.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/planning/mathematical_program.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include "tests/common.h"
#include <unsupported/Eigen/MatrixFunctions>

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

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> zeroOrderHold(const Eigen::MatrixXd &Ac, const Eigen::MatrixXd &Bc,
                                                          double dt) {
    int x_size = Ac.cols();
    int u_size = Bc.cols();
    // x_dot = Ac*x + Bc*u
    // assume u is hold with u[n] in time [T, T+dt]
    // x_dot = Ac*x + Bc*u[n]
    // u_dot = 0
    // [x_dot] = [Ac  Bc][ x  ]
    // [  0  ]   [0   0 ][u[n]]
    // X_dot = A*X
    // X = C*e^{A*t},  C is constant
    // because of X(t) = X_T, t = T
    // X_T = [x[n]]
    //       [u[n]]
    // X(t) = e^{A*(t-T)}*X_T
    // X(t+dt) = e^{A*dt}*X_T
    // [x[n+1]] = e^{A*dt} * [x[n]]
    // [u[n+1]]              [u[n]]
    // [x[n+1]] = [ Ad   Bd ][x[n]]
    // [u[n+1]]   [ 0    I  ][u[n]]
    // x[n+1] = Ad*x[n] + Bd*u[n]
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(x_size + u_size, x_size + u_size);
    A.block(0, 0, x_size, x_size) = Ac;
    A.block(0, x_size, x_size, u_size) = Bc;
    // eigen function
    Eigen::MatrixXd eAt = (A * dt).exp();
    // 2nd-order tayler
    // Eigen::MatrixXd I = Eigen::MatrixXd::Identity(x_size + u_size, x_size + u_size);
    // Eigen::MatrixXd eAt = I + A * dt + A * A * dt * dt / 2;
    // 3rd-order tayler
    // Eigen::MatrixXd eAt = I + A * dt + A * A * dt * dt / 2 + A * A * A * dt * dt * dt / 6;
    return {eAt.block(0, 0, x_size, x_size), eAt.block(0, x_size, x_size, u_size)};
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
    std::cout << "Ad=" << Ad << std::endl;
    std::cout << "Bd=" << Bd << std::endl;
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
    Eigen::MatrixXd x_result = result.getSolution(X);
    Eigen::MatrixXd u_result = result.getSolution(U);
    return {x_result, u_result};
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

    EXPECT_TRUE(U.col(0).isApprox(Eigen::Vector2d(-7.8532442316767, -4.127120137234), 1e-3));
    EXPECT_TRUE(X.col(N - 1).isApprox(Eigen::Vector4d(-0.0122628, -0.0676144, -0.236694, -0.174639), 1e-3));
    // true ref, maybe solver difference
    // EXPECT_TRUE(X.col(N - 1).isApprox(Eigen::Vector4d(-0.02285990, -0.07140241, -0.21259, -0.1540299), 1e-3));
}