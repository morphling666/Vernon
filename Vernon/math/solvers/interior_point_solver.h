#ifndef VERNON_INTERIOR_POINT_SOLVER_H
#define VERNON_INTERIOR_POINT_SOLVER_H

#include "math/solvers/solver_base.h"

namespace vernon {

/**
 * Primal-dual interior-point method for smooth nonlinear programs, following IPOPT (Waechter & Biegler, "On the
 * implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming",
 * Mathematical Programming 106, 2006).
 *
 * Handles every cost and constraint MathematicalProgram can hold: rows with equal bounds and fixed variables become
 * equalities, every finite side of a constraint row becomes an inequality with a slack, and variable bounds are
 * handled directly. Bounds of magnitude >= 1e19 are infinite. The objective and constraint rows are scaled by their
 * gradients at the initial point. Newton steps use the exact Lagrangian Hessian and a sparse LDL' factorization of
 * the condensed KKT system, whose inertia decides the Hessian regularization; steps are globalized by a filter line
 * search with second-order corrections and a feasibility restoration phase.
 *
 * Options (SolverOptions under InteriorPointSolver::id()):
 *   "max_iterations" (int, 300), "tol" (double, 1e-8) on the scaled dual residual and complementarity,
 *   "constraint_tol" (double, 1e-8) on the constraint violation, "mu_init" (double, 0.1) the initial rho,
 *   "verbose" (int, 0).
 */
class InteriorPointSolver final : public SolverBase {
public:
    InteriorPointSolver();
    ~InteriorPointSolver();

    static SolverId id();
    static bool is_available();

private:
    void solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess, const SolverOptions *options,
                   MathematicalProgramResult *result) const override;
};

} // namespace vernon

#endif // VERNON_INTERIOR_POINT_SOLVER_H
