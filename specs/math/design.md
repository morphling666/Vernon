# Math Design Notes

## No runtime symbolic algebra

`math/` once wrapped SymEngine (`math/symbolic`) so `MathematicalProgram` could take Drake-style
expression constraints such as `addConstraint(X.col(i + 1) - A * X.col(i) - B * U.col(i), 0, 0)`.
Only affine expressions were ever parsed, and only tests used them, so the wrapper and the SymEngine
dependency were removed.

- `DecisionVariable` is a plain handle: a process-unique id, a type and a shared name. Identity is the
  id, not the name; the SymEngine version keyed variables by `name_type`, so two variables with the
  same name collided.
- Constraints and costs are added in matrix form only (`addLinearConstraint(A, lb, ub, vars)`,
  `addLinearEqualityConstraint(Aeq, beq, vars)`, `addQuadraticCost(Q, b, vars)`). A stacked system
  such as `x[i+1] - A x[i] - B u[i] = 0` is written as `[I, -A, -B]` over `{x[i+1], x[i], u[i]}`.
- Derivatives at runtime come from `math/autodiff.h` (Eigen AutoDiffScalar) or VernonDSL autodiff.
  Symbolic derivations (dynamics, Jacobians) belong offline in Python with SymPy, emitting code or
  numeric tables; SymPy is far more complete than SymEngine's C++ API and keeps a heavy native
  dependency out of the engine build.

## Evaluators carry values only; derivatives come from autodiff

`EvaluatorBase` (costs, constraints) implements `eval` on doubles and on `AutoDiffXd`, nothing else.
`ProgramModel` seeds autodiff per binding for Jacobians and differences those gradients for element Hessians,
so the Drake-era per-evaluator hooks (`evalGradient`, `evalHessian`, gradient/Hessian sparsity patterns,
`supportHessian`, thread-safety flags) and the program-level `ProgramAttributes` were never consulted and were
removed. Add structure to `ProgramModel` (it already reads `LinearCost`, `QuadraticCost` and linear rows
directly) rather than reviving per-evaluator hooks.

- Linear constraints and L2 norm costs store `A` as `Eigen::SparseMatrix<double>`; the dense+sparse cache
  (`SparseAndDenseMatrix`) is gone.
- Eigen 3.4's `Eigen::VectorX<T>` / `MatrixX<T>` / `Vector<T, N>` replace the Drake `eigen_type.h` aliases.
- Autodiff math (`sin`, `cos`, `exp`, `pow`, `min`, `max`, ...) is Eigen's, found by ADL. Templated code calls
  it unqualified after `using std::sin;`; overloads must not be added to `namespace std` (undefined behavior).
- Bad dimensions and non-finite coefficients panic (`VERNON_EXPECT`): they are programming errors, and nothing
  caught the exceptions these paths used to throw.

## Solvers: OSQP for QPs, an in-house interior-point method for NLPs

OSQP is the single third-party solver; NLopt (only its SLSQP was used) and an empty Ipopt stub were removed.
OSQP's sparse ADMM with warm starts is what real-time QPs (convex MPC, Jacobian IK, LQR trajectories) need,
and NLopt's SLSQP is dense, ignores sparsity and scaled poorly on trajectory problems.

- `sparse_qp.h` is the one entry point to OSQP (status, primal and dual, warm start). The dense
  `OSQPSolverInternal` keeps OSQP's default 1e-3 tolerances for the real-time callers; `OsqpSolver` uses 1e-6
  with polishing.
- `OsqpSolver` solves a `MathematicalProgram` that is a convex QP/LP and rejects anything else.
- `InteriorPointSolver` solves general smooth NLPs (direct collocation, `MPController`). It follows IPOPT
  (Waechter & Biegler, Math. Programming 106, 2006), on `ProgramModel` with Eigen's sparse LDL':
  - Primal-dual with separate slacks and multipliers and the fraction-to-boundary rule
    (tau = max(0.99, 1 - rho)); variable bounds are handled directly, row inequalities get slacks; bounds of
    magnitude >= 1e19 are infinite. Objective and rows are scaled so their initial gradients are <= 100.
  - Exact Lagrangian Hessian (element Hessians by central differences of autodiff gradients), inertia
    correction from the LDL' pivots (first shift 1e-4, x100 then x8, decay /3).
  - Monotone barrier update rho <- max(rho_min, min(0.2 rho, rho^1.5)) once the barrier error is <= 10 rho.
  - Filter line search with switching condition, Armijo on the barrier objective, up to 4 second-order
    corrections, and a restoration phase whose metric is sqrt(rho) D^2, D = diag(min(1, 1/|x_R|)).
- Rejected alternatives, with the failures that decided it:
  - SQP over OSQP: collocation multipliers reach 1e4-1e5 and the Lagrangian Hessian is strongly indefinite, so a
    convex QP subproblem needs Hessian convexification; damped BFGS blocks, penalty rules and elastic mode
    fixed one test and broke another.
  - Log-domain interior point (Permenter, "Log-domain interior-point methods for convex quadratic programming",
    Optimization Letters, 2023; s = sqrt(rho) e^sigma, lambda = sqrt(rho) e^-sigma): elegant for convex QPs, but
    on NLPs (1) the Newton step linearizes e^sigma and slacks overshoot even on linear bounds, (2) lambda = rho / s
    is tied to the slack, so near an active bound lambda is quantized by the double spacing of x and the dual
    residual stalls, and (3) s carries a relative rounding error of eps |sigma|, which for bounds like 1e12
    swamps any merit function.
  - L1 exact-penalty merit: on badly scaled problems (acrobot MPC, multipliers ~1e5) the penalty must exceed the
    multipliers and then rejects nearly every step; the filter needs no penalty parameter.
- Not pursued: linking Ipopt itself (heavy, needs MUMPS/HSL; reconsider for large offline NLPs) and
  ProxQP/HPIPM (add when dense small QPs or structured MPC become a bottleneck).
