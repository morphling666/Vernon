#ifndef VERNON_OSQP_SOLVER_H
#define VERNON_OSQP_SOLVER_H

#include "math/solvers/solver_base.h"
#include "utils/option.hpp"
#include <Eigen/Eigen>

namespace vernon {

/// Dense convenience wrapper for small real-time QPs that do not go through MathematicalProgram.
class OSQPSolverInternal {
public:
    // constraint: lb<=C*x<=ub
    struct Constraint {
        Eigen::MatrixXd C;
        Eigen::VectorXd ub;
        Eigen::VectorXd lb;
    };
    struct Result {
        Eigen::VectorXd x;
    };
    OSQPSolverInternal(Eigen::MatrixXd Q, Eigen::MatrixXd q, Option<Constraint> constraint = std::nullopt);
    void setQuatraticCost(Eigen::MatrixXd Q, Eigen::MatrixXd q);
    void setConstraint(Constraint constraint);
    Result solve();

private:
    Eigen::MatrixXd Q_;
    Eigen::VectorXd q_;
    Option<Constraint> constraint_;
};

/**
 * Solves a MathematicalProgram that is a convex QP (or LP): linear and convex quadratic costs, linear,
 * linear equality and bounding box constraints. Anything else yields SolutionResult::InvalidInput; use
 * InteriorPointSolver for nonlinear programs.
 *
 * Options (SolverOptions under OsqpSolver::id()): "eps_abs" (double), "eps_rel" (double), "max_iter" (int).
 */
class OsqpSolver final : public SolverBase {
public:
    OsqpSolver();
    ~OsqpSolver();

    static SolverId id();
    static bool is_available();

private:
    void solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess, const SolverOptions *options,
                   MathematicalProgramResult *result) const override;
};

} // namespace vernon

#endif
