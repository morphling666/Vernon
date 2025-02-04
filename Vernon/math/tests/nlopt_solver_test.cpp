//
// Created by teh on 11/17/2024.
//
#include <gtest/gtest.h>
#include <regex>

// #include "drake/common/test_utilities/expect_throws_message.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/planning/mathematical_program.h"

using namespace Vernon;
// TEST_F(UnboundedLinearProgramTest0, TestNlopt) {
//    prog_->SetInitialGuessForAllVariables(Eigen::Vector2d::Zero());
//    NloptSolver solver;
//    if (solver.available()) {
//        MathematicalProgramResult result;
//        solver.Solve(*prog_, {}, {}, &result);
//        EXPECT_FALSE(result.is_success());
//        EXPECT_EQ(result.get_optimal_cost(),
//                  -std::numeric_limits<double>::infinity());
//        SolverOptions solver_options;
//        solver_options.SetOption(solver.solver_id(), NloptSolver::MaxEvalName(), 1);
//        solver.Solve(*prog_, {}, solver_options, &result);
//        const int NLOPT_MAXEVAL_REACHED = 5;
//        EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
//                  NLOPT_MAXEVAL_REACHED);
//    }
//}

// GTEST_TEST(QPtest, TestUnitBallExample) {
//    NloptSolver solver;
//    if (solver.available()) {
//        TestQPonUnitBallExample(solver);
//    }
//}

// GTEST_TEST(NloptSolverTest, TestNonconvexQP) {
//    NloptSolver solver;
//    if (solver.available()) {
//        TestNonconvexQP(solver, false);
//    }
//}

#define DRAKE_EXPECT_THROWS_MESSAGE_HELPER(expression, regexp, must_throw, fatal_failure)                              \
    do {                                                                                                               \
        try {                                                                                                          \
            static_cast<void>(expression);                                                                             \
            if (must_throw) {                                                                                          \
                std::string message = "\tExpected: " #expression " throws an exception.\n"                             \
                                      " Actual: it throws nothing";                                                    \
                if (fatal_failure) {                                                                                   \
                    GTEST_FATAL_FAILURE_(message.c_str());                                                             \
                } else {                                                                                               \
                    GTEST_NONFATAL_FAILURE_(message.c_str());                                                          \
                }                                                                                                      \
            }                                                                                                          \
        } catch (const std::exception &err) {                                                                          \
            auto matcher = [](const char *s, const std::string &re) { return std::regex_match(s, std::regex(re)); };   \
            if (fatal_failure) {                                                                                       \
                ASSERT_PRED2(matcher, err.what(), regexp);                                                             \
            } else {                                                                                                   \
                EXPECT_PRED2(matcher, err.what(), regexp);                                                             \
            }                                                                                                          \
        } catch (...) {                                                                                                \
            std::string message = "\tExpected: " #expression " throws an exception.\n"                                 \
                                  " Actual: it throws a non-exception object.";                                        \
            if (fatal_failure) {                                                                                       \
                GTEST_FATAL_FAILURE_(message.c_str());                                                                 \
            } else {                                                                                                   \
                GTEST_NONFATAL_FAILURE_(message.c_str());                                                              \
            }                                                                                                          \
        }                                                                                                              \
    } while (0)

#define DRAKE_EXPECT_THROWS_MESSAGE(expression, regexp)                                                                \
    DRAKE_EXPECT_THROWS_MESSAGE_HELPER(expression, regexp, true /*must_throw*/, false /*non-fatal*/)

GTEST_TEST(NloptSolverTest, SetAlgorithm) {
    Symbolic::SymbolicEnv::initialize();
    {
        MathematicalProgram prog;
        auto x = prog.NewContinuousVariables<2>();
        prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x, true /*is_convex */);
        prog.AddBoundingBoxConstraint(1, 2, x);
        NloptSolver solver;
        SolverOptions solver_options;
        solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_CCSAQ");
        const auto result = solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options);
        ASSERT_TRUE(result.is_success());

        solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "FOO_BAR");
        // ASSERT_THROW(solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options), "Unknown algorithm");
        DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options),
                                    ".*Unknown.*algorithm.*");
    }
    Symbolic::SymbolicEnv::finalize();
}

// TEST_F(QuadraticEqualityConstrainedProgram1, Test) {
//    NloptSolver solver;
//    if (solver.is_available()) {
//        CheckSolution(solver, Eigen::Vector2d(0.5, 0.8), std::nullopt, 1E-4,
//                      false /* check dual */);
//    }
//}