#include "math/solvers/ipopt_solver.h"
#include <gtest/gtest.h>
using namespace vernon;

TEST(IpoptTest, Optimize) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x, true /*is_convex */);
    prog.addBoundingBoxConstraint(1, 2, x);
    IpoptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), IpoptSolver::algorithmName(), "LD_CCSAQ");
    const auto result = solver.solve(prog, Eigen::VectorXd::Ones(2), solver_options);
    EXPECT_EQ(result.getSolution(x), Eigen::Vector2d::Ones());
    EXPECT_TRUE(result.is_success());
}