//
// Created by teh on 11/17/2024.
//
#include <gtest/gtest.h>
#include <regex>

#include "math/solvers/constraint_general.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/controller/MP_controller.h"
#include "robotics/planning/mathematical_program.h"

#include "arch/ui_system/application.h"
#include "env.h"
#include "physics_engine/multibody.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"

using namespace Vernon;
using namespace Vernon::Robotics;

TEST(NloptSolverTest, SetAlgorithm) {
    MathematicalProgram prog;
    auto x = prog.NewContinuousVariables<2>();
    prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x, true /*is_convex */);
    prog.AddBoundingBoxConstraint(1, 2, x);
    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_CCSAQ");
    const auto result = solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options);
    EXPECT_EQ(result.GetSolution(x), Eigen::Vector2d::Ones());
    EXPECT_TRUE(result.is_success());

    // solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "FOO_BAR");
    // EXPECT_DEATH_IF_SUPPORTED(solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options),
    //                          "Unknown NLopt algorithm FOO_BAR");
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

TEST_F(GeneralConstraintTest, FiveStep) {

    Vernon::Robotics::URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<PhysicsEngine::MultiBody *>(robot->physicsMaterial());
    int dof = multibody->degreeOfFreedom();

    // set start state
    Eigen::VectorXd startState(2 * dof);
    startState.setZero();
    startState[0] = 1.0;
    // set target state
    Eigen::VectorXd targetState(2 * dof);
    targetState.setZero();
    targetState[0] = 1.1;

    // start end time and time interval
    int N = 5;
    float time_step = 20.0 / 1000;

    // try first 5 steps
    auto mpc = std::make_unique<MP_Controller>(dof, N, time_step, multibody->getMultibodyAutodiff());
    mpc->initConstraints(startState, targetState);
    EXPECT_NO_THROW(mpc->solve());
    auto result = mpc->getResult();
    auto given_u = mpc->getSolutionU();
    std::cout << "u" << given_u << endl;
    auto result_x = mpc->getSolutionX();
    std::cout << "x" << result_x << endl;
    EXPECT_EQ(result_x.col(result_x.cols() - 1), targetState);

    // keep at the target state
    mpc->updateStates(targetState, targetState);
    EXPECT_NO_THROW(mpc->solve());
    auto given_u_stop = mpc->getSolutionU();
    auto result_x_stop = mpc->getSolutionX();
    EXPECT_EQ(result_x_stop.col(result_x_stop.cols() - 1), targetState);
}

TEST_F(GeneralConstraintTest, TrajTest) {

    Vernon::Robotics::URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<PhysicsEngine::MultiBody *>(robot->physicsMaterial());
    int dof = multibody->degreeOfFreedom();

    // set start state
    Eigen::VectorXd startState(2 * dof);
    startState.setZero();
    // set target state
    Eigen::VectorXd targetState(2 * dof);
    targetState.setZero();
    targetState[0] = -0.4;

    // start end time and time interval
    int N = 21;
    double start_time = 0;
    double end_time = 0.4;
    float time_step = (end_time - start_time) / (N - 1);

    auto mpc = std::make_unique<MP_Controller>(dof, N, time_step, multibody->getMultibodyAutodiff());
    mpc->initConstraints(startState, targetState);
    mpc->solve();
    const auto result = mpc->getResult();
    assert(result.is_success());

    PiecewisePolynomial<double> x_trajectory;
    PiecewisePolynomial<double> u_trajectory;
    x_trajectory = mpc->ReconstructStateTrajectory();
    u_trajectory = mpc->ReconstructInputTrajectory();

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