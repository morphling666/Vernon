#include "math/solvers/ipopt_solver.h"
#include "math/solvers/nlopt_solver.h"
#include <gtest/gtest.h>
using namespace vernon;

TEST(IpoptTest, SolveLP) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    Eigen::Vector2d q(1, 1);
    prog.addLinearCost(q, x);
    Eigen::Matrix2d A;
    A << 1, 2, 1, 1;
    Eigen::Vector2d b;
    b << 3, 2;
    prog.addLinearEqualityConstraint(A, b, x);
    Eigen::Matrix2d G;
    G << 1, 0, 0, 1;
    Eigen::Vector2d h;
    h << 3.4, 2.1;
    auto inf = std::numeric_limits<double>::infinity();
    prog.addConstraint(G * x, Eigen::Vector2d(-inf, -inf), h);
    NloptSolver solver;
    SolverOptions solver_options;
    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
    const auto result = solver.solve(prog, Eigen::VectorXd::Ones(2), solver_options);
    EXPECT_EQ(result.getSolution(x), Eigen::Vector2d::Ones());
    EXPECT_TRUE(result.is_success());
}
