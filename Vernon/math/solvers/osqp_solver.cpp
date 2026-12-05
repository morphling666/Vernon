#include "osqp_solver.h"

#include <limits>

#include "math/solvers/program_model.h"
#include "math/solvers/sparse_qp.h"

namespace vernon {

OSQPSolverInternal::OSQPSolverInternal(Eigen::MatrixXd Q, Eigen::MatrixXd q, Option<Constraint> constraint)
    : Q_(std::move(Q)), q_(std::move(q)), constraint_(std::move(constraint)) {}

void OSQPSolverInternal::setQuatraticCost(Eigen::MatrixXd Q, Eigen::MatrixXd q) {
    Q_ = std::move(Q);
    q_ = std::move(q);
}

void OSQPSolverInternal::setConstraint(Constraint constraint) { constraint_ = std::move(constraint); }

OSQPSolverInternal::Result OSQPSolverInternal::solve() {
    const auto n = Q_.rows();
    SparseQp qp;
    qp.P = Q_.sparseView();
    qp.q = q_;
    if (constraint_.has_value()) {
        qp.A = constraint_->C.sparseView();
        qp.l = constraint_->lb;
        qp.u = constraint_->ub;
    } else {
        qp.A.resize(0, n);
        qp.l.resize(0);
        qp.u.resize(0);
    }
    // OSQP's own defaults: the real-time callers (convex MPC, Jacobian IK) trade accuracy for speed.
    SparseQpSettings settings;
    settings.eps_abs = 1e-3;
    settings.eps_rel = 1e-3;
    settings.max_iter = 4000;
    settings.polish = false;

    Result result;
    const SparseQpSolution solution = solveSparseQp(qp, settings);
    if (solution.status == SparseQpStatus::Solved) {
        result.x = solution.x;
    }
    return result;
}

OsqpSolver::OsqpSolver() : SolverBase(id(), &is_available) {}

OsqpSolver::~OsqpSolver() = default;

SolverId OsqpSolver::id() {
    static const SolverId singleton("OSQP");
    return singleton;
}

bool OsqpSolver::is_available() { return true; }

void OsqpSolver::solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                           const SolverOptions *options, MathematicalProgramResult *result) const {
    const internal::ProgramModel model(prog);
    if (!model.isConvexQuadraticProgram()) {
        result->set_solution_result(SolutionResult::InvalidInput);
        return;
    }
    const int n = model.numVars();
    SparseQpSettings settings;
    const auto &values = options->getOptions(id());
    auto read = [&values](const std::string &key, auto &target) {
        auto it = values.find(key);
        if (it != values.end() && std::holds_alternative<std::decay_t<decltype(target)>>(it->second)) {
            target = std::get<std::decay_t<decltype(target)>>(it->second);
        }
    };
    read("eps_abs", settings.eps_abs);
    read("eps_rel", settings.eps_rel);
    read("max_iter", settings.max_iter);

    // Every row of a convex QP is linear, so linearizing at x = 0 gives the exact problem.
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(n);
    internal::ProgramModel::Linearization lin = model.linearize(zero, true);
    SparseQp qp;
    qp.P = model.convexQuadraticHessian();
    qp.q = lin.cost_gradient;
    model.assembleRows(zero, lin, &qp.A, &qp.l, &qp.u);

    Option<SparseQpWarmStart> warm_start;
    if (!initial_guess.hasNaN()) {
        warm_start = SparseQpWarmStart{initial_guess, Eigen::VectorXd()};
    }
    const SparseQpSolution solution = solveSparseQp(qp, settings, warm_start);
    switch (solution.status) {
    case SparseQpStatus::Solved:
    case SparseQpStatus::SolvedInaccurate: {
        const Eigen::VectorXd x = model.clampToBounds(solution.x);
        result->set_x_val(x);
        result->set_optimal_cost(model.cost(x));
        result->set_solution_result(SolutionResult::SolutionFound);
        return;
    }
    case SparseQpStatus::PrimalInfeasible:
        result->set_optimal_cost(MathematicalProgram::kGlobalInfeasibleCost);
        result->set_solution_result(SolutionResult::InfeasibleConstraints);
        return;
    case SparseQpStatus::DualInfeasible:
        result->set_optimal_cost(MathematicalProgram::UnboundedCost);
        result->set_solution_result(SolutionResult::Unbounded);
        return;
    case SparseQpStatus::IterationLimit:
        result->set_solution_result(SolutionResult::IterationLimit);
        return;
    case SparseQpStatus::InvalidInput:
        result->set_solution_result(SolutionResult::InvalidInput);
        return;
    case SparseQpStatus::Failed:
        result->set_solution_result(SolutionResult::SolverSpecificError);
        return;
    }
}

} // namespace vernon
