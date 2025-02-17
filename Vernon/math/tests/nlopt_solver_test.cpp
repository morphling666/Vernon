//
// Created by teh on 11/17/2024.
//
#include <gtest/gtest.h>
#include <regex>

#include "math/solvers/constraint_general.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/planning/mathematical_program.h"

#include "arch/ui_system/application.h"
#include "env.h"
#include "physics_engine/multibody.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"

using namespace Vernon;
using namespace Vernon::Robotics;

GTEST_TEST(NloptSolverTest, SetAlgorithm) {
    Vernon::Symbolic::SymbolicEnv::initialize();
    {
        MathematicalProgram prog;
        auto x = prog.NewContinuousVariables<2>();
        prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x, true /*is_convex */);
        prog.AddBoundingBoxConstraint(1, 2, x);
        NloptSolver solver;
        SolverOptions solver_options;
        solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_CCSAQ");
        const auto result = solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options);
        EXPECT_TRUE(result.is_success());

        // solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "FOO_BAR");
        // EXPECT_DEATH_IF_SUPPORTED(solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options),
        //                          "Unknown NLopt algorithm FOO_BAR");
    }
    Vernon::Symbolic::SymbolicEnv::finalize();
}

class GeneralConstraintTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.
    GeneralConstraintTest() : app("Test", 1024, 1024) {}
    Application app;
};

bool isLinear(const std::vector<Eigen::VectorXd> &x_traj_sample, double tolerance = 1e-4) {
    if (x_traj_sample.size() < 2)
        return true; // A single point is trivially linear

    Eigen::VectorXd diff = x_traj_sample[1] - x_traj_sample[0]; // Reference difference

    for (size_t i = 1; i <= 5; ++i) {
        Eigen::VectorXd current_diff = x_traj_sample[i + 1] - x_traj_sample[i];
        if (!current_diff.isApprox(diff, tolerance)) {
            return false; // Differences are not constant
        }
    }
    return true;
}

TEST_F(GeneralConstraintTest, TrajTest) {

    Vernon::Robotics::URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<PhysicsEngine::MultiBody *>(robot->physicsMaterial());

    // a hack for the targetPosition
    int dof = multibody->degreeOfFreedom();
    // fetch start state
    Eigen::VectorXd startState(2 * dof);
    startState.setZero();
    // startState.segment(0, dof) = static_cast<PhysicsEngine::MultiBody
    // *>(_robots[key]->physicsMaterial())->generalizedPosition();
    // decide target state
    Eigen::VectorXd targetState(2 * dof);
    targetState.setZero();
    targetState[0] = -0.4;
    // start end time and time interval
    int N = 21;
    double start_time = 0;
    double end_time = 0.4;

    PiecewisePolynomial<double> x_trajectory;
    PiecewisePolynomial<double> u_trajectory;
    float time_step = (end_time - start_time) / (N - 1);

    Vernon::Symbolic::SymbolicEnv::initialize();
    {
        MathematicalProgram prog;

        // const auto time_step_var = prog.NewContinuousVariables(1, N, "x");
        auto time_step_var = prog.NewContinuousVariables(1, N, "t");
        auto x = prog.NewContinuousVariables(2 * dof, N, "x");
        auto u = prog.NewContinuousVariables(dof, N, "u");

        // Eigen::VectorXd guess_time_step_var = Eigen::VectorXd::Constant(time_step_var.size(), time_step);
        // Eigen::VectorXd guess_x(x.size());
        // Eigen::VectorXd guess_x = Eigen::VectorXd::LinSpaced(x.size(), 0.0, 0.5);

        Eigen::MatrixXd guess_x = Eigen::MatrixXd::Zero(2 * dof, N); // Initialize a 4x20 matrix with zeros
        guess_x.row(0) =
            Eigen::VectorXd::LinSpaced(guess_x.cols(), 0.0, -0.5).transpose(); // Set second row to linear values
        Eigen::VectorXd guess_u(u.size());
        Eigen::RowVectorXd guess_time_step_var = Eigen::RowVectorXd::Constant(time_step_var.size(), time_step);

        prog.SetInitialGuess(time_step_var, guess_time_step_var);
        prog.SetInitialGuess(x, guess_x);

        // Define lower and upper bounds for control input u
        Eigen::VectorXd lower_bound = Eigen::VectorXd::Constant(dof, -1000); // Vector of [-1, -1]
        Eigen::VectorXd upper_bound = Eigen::VectorXd::Constant(dof, 1000);  // Vector of [1, 1]
        Eigen::VectorXd xf = Eigen::VectorXd::Constant(dof, 0.5);
        // Eigen::VectorXd equal_contraint = Eigen::VectorXd::Constant(2 * dof, 0);
        assert(startState.size() == 2 * dof && "Size mismatch: start_state.size() must be equal to dof");
        assert(targetState.size() == 2 * dof && "Size mismatch: target_state.size() must be equal to dof");
        Eigen::VectorXd time_internal_contraint = Eigen::VectorXd::Constant(1, time_step);
        Eigen::Matrix<double, 1, 2> Aeq;
        Aeq << 1, -1;
        Eigen::VectorXd beq = Eigen::VectorXd::Constant(1, 0);

        for (int i = 0; i < N - 1; i++) {

            // add contraint time_step[i+1] - time_step[i] = 0
            prog.AddLinearEqualityConstraint(Aeq, beq,
                                             {time_step_var.block(0, i + 1, 1, 1), time_step_var.block(0, i, 1, 1)});

            shared_ptr<DirectCollocationConstraint> direct_collocation_constraint =
                std::make_shared<DirectCollocationConstraint>(robot.get(), 2 * dof, dof);

            // add FK constraint

            // prog.AddLinearEqualityConstraint(
            //         state(i + 1).cast<symbolic::Expression>() ==
            //         system->A(t) * state(i).cast<symbolic::Expression>() +
            //         system->B(t) * input(i).cast<symbolic::Expression>());
            //  Add constraint x[n + 1] = A(t) * x[n] + B(t) * u[n]
            //  x[t+1] = A(t)x[t] + B(t)u[t]
            //  x[t+1] - A(t)x[t] + B(t)u[t] = 0
            //  x[n+1] = x[n] + fk(x[n], u[n]) * time_step
            //  fk(x[n], u[n]) * time_step - x[n+1] = 0
            //  A[n]x[n] + A[n+1]x[n+1] + b = 0
            //  prog.AddConstraint(x.block(0, i + 1, 2 * dof, 1), system->A(t) * x.block(0, i, 2 * dof, 1) +
            //  system->B(t) * u.block(0, i, dof, 1));
            //  5x+3y: A=(5,3) * Var=(x,y) nlopt : A=(symbol, symbol)\
            // multibody.set(x,u)
            //  for n in N
            //  prog.AddConstraint(x[n + 1], A.dot(x[n]) + B.dot(u[n]))
            //  prog.AddConstraint(1 * x[1] - A.dot(x[0]) + B.dot(u[0]))
            //  A_new = (1, A, B), var_list=(x[0], x[1], u[0])
            //  prog.AddConstraint(x[2], A.dot(x[1]) + B.dot(u[1]))
            //  A[0]*x[0] + A[1]*x[1] = y
            //  multibody->getAB();
            //  A = 5x, B =3u, 5x^2 + 3*u^2
            //  auto A = multibody->getA();
            //  auto B = multibody->getB();
            //  prog.AddConstraint(x.block(0, i + 1, 2 * dof, 1) - A * x.block(0, i, 2 * dof, 1) + B * u.block(0, i,
            //  dof, 1), equal_contraint, equal_contraint); auto constraint = new
            //  DirectCollocationConstraint(robot.get(), 2*dof, dof);

            // x[n+1] = Ax[n] + Bu[n]
            // (Ax[n] + Bu[n]) - x[n+1] = y -> nlopt -> y=0
            // fk(x[n], u[n]) = xdot0_1
            // fk(x[n], u[n]) -> fk_result.[q,q_dot] = x[n+1]
            // x[n+1] = x[n] + time_step * fk(x[n], u[n]) = x[n] + time_step * [q_dot, q_dot_dot]
            // xdot0_1 - x[n+1] = y
            // fk(x[n], u[n])=xdot=x[n+1]-x[n]/time_step
            AddDirectCollocationConstraint(direct_collocation_constraint, time_step_var.block(0, i, 1, 1),
                                           x.block(0, i + 1, 2 * dof, 1), x.block(0, i, 2 * dof, 1),
                                           u.block(0, i, dof, 1), &prog);

            // Add bounding box constraint element-wise for u[:, i]
            // u[N-1] is left
            prog.AddBoundingBoxConstraint(lower_bound, upper_bound, u.block(0, i, dof, 1));

            // Add quadratic cost on u[n] (control effort)
            // u^2: u[0]^2 + u[1]^2.. + u[N]^2
            prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), u.block(0, i, dof, 1), true);
        }

        // Add bounding box constraint: t[0] = time_step
        prog.AddBoundingBoxConstraint(time_internal_contraint, time_internal_contraint,
                                      time_step_var.block(0, 0, 1, 1));
        // Add bounding box constraint: x[0] = start_state
        prog.AddBoundingBoxConstraint(startState, startState, x.block(0, 0, 2 * dof, 1));

        // Add bounding box constraint: x[N-1] = target_state
        // xf is a loose constraint only for test
        // prog.AddBoundingBoxConstraint(xf, xf, x.block(0, N - 1, dof, 1));
        prog.AddBoundingBoxConstraint(targetState, targetState, x.block(0, N - 1, 2 * dof, 1));

        NloptSolver solver;
        SolverOptions solver_options;
        solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_SLSQP");
        const auto result = solver.Solve(prog, std::nullopt, solver_options);
        assert(result.is_success());
        x_trajectory = ReconstructInputTrajectory(result, time_step, N, x);
        u_trajectory = ReconstructInputTrajectory(result, time_step, N, u);
    }
    Vernon::Symbolic::SymbolicEnv::finalize();

    // double aton_time_step = 20.0/1000;
    // int aton_N = (end_time - start_time) / aton_time_step;
    // for (const auto &[key, value] : _controller_flqr) {
    //    value->solve(x_trajectory, u_trajectory, aton_N, aton_time_step);
    //}

    double sampled_time_step = time_step / 10;
    int enhanced_N = N * 10;
    std::vector<Eigen::VectorXd> x_traj_sample;
    for (int i = 0; i <= enhanced_N; i++) {
        double i_time = i * sampled_time_step;
        EXPECT_NO_THROW(x_trajectory.value(i_time));
        Eigen::VectorXd x_step = x_trajectory.value(i_time);
        x_traj_sample.emplace_back(x_step);
    }

    // for (size_t i = 0; i < x_traj_sample.size(); ++i) {
    //    std::cout << "Step " << i << ":\n" << x_traj_sample[i].transpose() << "\n\n";
    //}

    EXPECT_TRUE(isLinear(x_traj_sample));
}