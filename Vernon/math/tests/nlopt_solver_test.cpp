//
// Created by teh on 11/17/2024.
//
#include <gtest/gtest.h>
#include <regex>

#include "math/solvers/nlopt_solver.h"
#include "robotics/planning/mathematical_program.h"

using namespace Vernon;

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

// TEST_F(QuadraticEqualityConstrainedProgram1, Test) {
//    NloptSolver solver;
//    if (solver.is_available()) {
//        CheckSolution(solver, Eigen::Vector2d(0.5, 0.8), std::nullopt, 1E-4,
//                      false /* check dual */);
//    }
//}