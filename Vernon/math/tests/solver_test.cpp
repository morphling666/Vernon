#include <gtest/gtest.h>

#include <limits>
#include <utility>

#include "math/optimization/mathematical_program.h"
#include "math/solvers/interior_point_solver.h"
#include "math/solvers/osqp_solver.h"

using namespace vernon;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

/// Scalar cost from a generic functor evaluated for both double and AutoDiffXd inputs.
template <typename F> class FunctionCost : public Cost {
public:
    FunctionCost(int num_vars, F f) : Cost(num_vars), f_(std::move(f)) {}

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override {
        y->resize(1);
        (*y)(0) = f_(x);
    }
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override {
        y->resize(1);
        (*y)(0) = f_(x);
    }

private:
    F f_;
};

/// Vector constraint lb <= f(x) <= ub from a generic functor.
template <typename F> class FunctionConstraint : public Constraint {
public:
    FunctionConstraint(int num_vars, const Eigen::VectorXd &lb, const Eigen::VectorXd &ub, F f)
        : Constraint(static_cast<int>(lb.size()), num_vars, lb, ub), f_(std::move(f)) {}

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override { *y = f_(x); }
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override { *y = f_(x); }

private:
    F f_;
};

template <typename F> std::shared_ptr<Cost> makeCost(int num_vars, F f) {
    return std::make_shared<FunctionCost<F>>(num_vars, std::move(f));
}

template <typename F>
std::shared_ptr<Constraint> makeConstraint(int num_vars, const Eigen::VectorXd &lb, const Eigen::VectorXd &ub, F f) {
    return std::make_shared<FunctionConstraint<F>>(num_vars, lb, ub, std::move(f));
}

struct Quartic {
    template <typename T> typename T::Scalar operator()(const T &v) const { return v(0) * v(0) * v(0) * v(0); }
};

struct Rosenbrock {
    template <typename T> typename T::Scalar operator()(const T &v) const {
        using S = typename T::Scalar;
        const S a = S(1.0) - v(0);
        const S b = v(1) - v(0) * v(0);
        return S(a * a + 100.0 * b * b);
    }
};

struct Hs71Cost {
    template <typename T> typename T::Scalar operator()(const T &v) const {
        using S = typename T::Scalar;
        return S(v(0) * v(3) * (v(0) + v(1) + v(2)) + v(2));
    }
};

struct Hs71Rows {
    template <typename T> Eigen::Matrix<typename T::Scalar, Eigen::Dynamic, 1> operator()(const T &v) const {
        using S = typename T::Scalar;
        Eigen::Matrix<S, Eigen::Dynamic, 1> c(2);
        c(0) = v(0) * v(1) * v(2) * v(3);
        c(1) = v(0) * v(0) + v(1) * v(1) + v(2) * v(2) + v(3) * v(3);
        return c;
    }
};

/// Points on the unit circle: x0^2 + x1^2 = 1.
struct UnitCircle {
    template <typename T> Eigen::Matrix<typename T::Scalar, Eigen::Dynamic, 1> operator()(const T &v) const {
        Eigen::Matrix<typename T::Scalar, Eigen::Dynamic, 1> c(1);
        c(0) = v(0) * v(0) + v(1) * v(1);
        return c;
    }
};

} // namespace

TEST(OsqpSolverTest, SolvesLinearProgram) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addLinearCost(Eigen::Vector2d(1, 1), x);
    Eigen::Matrix2d A;
    A << 1, 2, 1, 1;
    prog.addLinearEqualityConstraint(A, Eigen::Vector2d(3, 2), x);
    prog.addLinearConstraint(Eigen::Matrix2d::Identity(), Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(3.4, 2.1), x);

    const auto result = OsqpSolver().solve(prog);
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(result.getSolution(x).isApprox(Eigen::Vector2d::Ones(), 1e-6));
    EXPECT_NEAR(result.get_optimal_cost(), 2.0, 1e-6);
}

TEST(OsqpSolverTest, SolvesBoundedQuadraticProgramExactlyOnActiveBounds) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x, true);
    prog.addBoundingBoxConstraint(1, 2, x);

    const auto result = OsqpSolver().solve(prog);
    ASSERT_TRUE(result.is_success());
    EXPECT_EQ(result.getSolution(x), Eigen::Vector2d::Ones());
}

TEST(OsqpSolverTest, RejectsNonlinearPrograms) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<1>();
    prog.addCost(Binding<Cost>(makeCost(1, Quartic{}), x));

    EXPECT_EQ(OsqpSolver().solve(prog).get_solution_result(), SolutionResult::InvalidInput);
}

TEST(OsqpSolverTest, ReportsInfeasibleConstraints) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), x, true);
    prog.addBoundingBoxConstraint(2, 3, x);
    prog.addLinearConstraint(Eigen::RowVector2d(1, 1), Eigen::VectorXd::Constant(1, -kInf),
                             Eigen::VectorXd::Constant(1, 1.0), x);

    EXPECT_EQ(OsqpSolver().solve(prog).get_solution_result(), SolutionResult::InfeasibleConstraints);
}

TEST(InteriorPointSolverTest, MinimizesRosenbrock) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addCost(Binding<Cost>(makeCost(2, Rosenbrock{}), x));

    const auto result = InteriorPointSolver().solve(prog, Eigen::Vector2d(-1.2, 1.0));
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(result.getSolution(x).isApprox(Eigen::Vector2d::Ones(), 1e-6));
}

// Hock-Schittkowski problem 71, the standard small NLP with nonlinear cost, inequality and equality.
TEST(InteriorPointSolverTest, SolvesHockSchittkowski71) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<4>();
    prog.addCost(Binding<Cost>(makeCost(4, Hs71Cost{}), x));
    prog.addConstraint(
        Binding<Constraint>(makeConstraint(4, Eigen::Vector2d(25, 40), Eigen::Vector2d(kInf, 40), Hs71Rows{}), x));
    prog.addBoundingBoxConstraint(1, 5, x);

    const auto result = InteriorPointSolver().solve(prog, Eigen::Vector4d(1, 5, 5, 1));
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(result.getSolution(x).isApprox(Eigen::Vector4d(1.0, 4.74299963, 3.82114998, 1.37940829), 1e-6));
    EXPECT_NEAR(result.get_optimal_cost(), 17.0140173, 1e-6);
}

// The Lagrangian Hessian of min x0 + x1 on the unit circle is indefinite away from the optimum when started near the
// maximizer, so the step relies on the inertia correction.
TEST(InteriorPointSolverTest, LeavesTheMaximizerOfANonlinearEqualityProblem) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addLinearCost(Eigen::Vector2d(1, 1), x);
    prog.addConstraint(
        Binding<Constraint>(makeConstraint(2, Eigen::VectorXd::Ones(1), Eigen::VectorXd::Ones(1), UnitCircle{}), x));

    const auto result = InteriorPointSolver().solve(prog, Eigen::Vector2d(0.8, 0.6));
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(result.getSolution(x).isApprox(Eigen::Vector2d::Constant(-std::sqrt(0.5)), 1e-6));
}

// A non-convex quadratic cost with linear equalities, linear inequalities and bounds.
TEST(InteriorPointSolverTest, SolvesNonConvexQuadraticProgram) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<4>();
    Eigen::Matrix4d Q;
    Q << 1, 0.3, 0, 0, 0.3, 1, std::sqrt(2), 0, 0, std::sqrt(2), 0, 0, 0, 0, 0, 2;
    prog.addQuadraticCost(Q, Eigen::Vector4d(-2, 3.4, 2, 4), x);
    Eigen::MatrixXd A(2, 4);
    A << 0, 0, 1, 1, -1, 2.3, 1, -2;
    prog.addLinearEqualityConstraint(A, Eigen::Vector2d(1, 3), x);
    prog.addLinearConstraint(Eigen::Matrix2d::Identity(), Eigen::Vector2d(-0.5, -0.5), Eigen::Vector2d(1, 1),
                             x.head<2>());
    prog.addBoundingBoxConstraint(-1, 1, x.tail<2>());

    const auto result = InteriorPointSolver().solve(prog);
    ASSERT_TRUE(result.is_success());
    const Eigen::VectorXd solution = result.getSolution(x);
    EXPECT_LT((A * solution - Eigen::Vector2d(1, 3)).norm(), 1e-6);
    EXPECT_TRUE(solution.isApprox(Eigen::Vector4d(-0.5, 0.652174, 1, 0), 1e-5)) << solution.transpose();
}

TEST(InteriorPointSolverTest, AgreesWithOsqpOnConvexQuadraticProgram) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<3>();
    Eigen::Matrix3d Q;
    Q << 4, 1, 0, 1, 3, 1, 0, 1, 2;
    prog.addQuadraticCost(Q, Eigen::Vector3d(-1, 2, -3), x, true);
    prog.addLinearEqualityConstraint(Eigen::RowVector3d(1, 1, 1), Eigen::VectorXd::Constant(1, 1.0), x);
    prog.addBoundingBoxConstraint(-0.2, 0.9, x);

    const auto qp = OsqpSolver().solve(prog);
    const auto ip = InteriorPointSolver().solve(prog);
    ASSERT_TRUE(qp.is_success());
    ASSERT_TRUE(ip.is_success());
    EXPECT_TRUE(ip.getSolution(x).isApprox(qp.getSolution(x), 1e-6));
}

// Norm costs have no dedicated container, so addCost must file them as generic costs.
TEST(InteriorPointSolverTest, MinimizesL2NormCostOverAHalfPlane) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<2>();
    prog.addCost(Binding<Cost>(std::make_shared<L2NormCost>(Eigen::Matrix2d::Identity(), Eigen::Vector2d(-2, -2)), x));
    prog.addCost(Binding<Cost>(std::make_shared<L1NormCost>(Eigen::Matrix2d::Zero(), Eigen::Vector2d(0.5, 0)), x));
    prog.addLinearConstraint(Eigen::RowVector2d(1, 1), Eigen::VectorXd::Constant(1, -kInf),
                             Eigen::VectorXd::Constant(1, 1.0), x);
    ASSERT_EQ(prog.getAllCosts().size(), 2U);

    const auto result = InteriorPointSolver().solve(prog, Eigen::Vector2d::Zero());
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(result.getSolution(x).isApprox(Eigen::Vector2d::Constant(0.5), 1e-6));
    EXPECT_NEAR(result.get_optimal_cost(), 1.5 * std::sqrt(2.0) + 0.5, 1e-6);
}

TEST(InteriorPointSolverTest, ReportsInconsistentBounds) {
    MathematicalProgram prog;
    auto x = prog.newContinuousVariables<1>();
    prog.addBoundingBoxConstraint(1, 2, x);
    prog.addBoundingBoxConstraint(3, 4, x);

    EXPECT_EQ(InteriorPointSolver().solve(prog).get_solution_result(), SolutionResult::InfeasibleConstraints);
}
