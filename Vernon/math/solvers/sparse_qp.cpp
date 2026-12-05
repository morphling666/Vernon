#include "sparse_qp.h"

#include <memory>
#include <vector>

#include "osqp.h"

namespace vernon {

namespace {

/// Holds index arrays converted to OSQPInt; OSQP keeps pointers into them until cleanup.
struct CscView {
    std::vector<OSQPInt> outer;
    std::vector<OSQPInt> inner;
    OSQPCscMatrix csc{};

    explicit CscView(Eigen::SparseMatrix<double> &m) {
        m.makeCompressed();
        outer.assign(m.outerIndexPtr(), m.outerIndexPtr() + m.outerSize() + 1);
        inner.assign(m.innerIndexPtr(), m.innerIndexPtr() + m.nonZeros());
        csc.m = static_cast<OSQPInt>(m.rows());
        csc.n = static_cast<OSQPInt>(m.cols());
        csc.nzmax = static_cast<OSQPInt>(m.nonZeros());
        csc.nz = -1;
        csc.p = outer.data();
        csc.i = inner.data();
        csc.x = m.valuePtr();
    }
};

Eigen::VectorXd clampToOsqpInfinity(const Eigen::VectorXd &v) { return v.cwiseMax(-OSQP_INFTY).cwiseMin(OSQP_INFTY); }

SparseQpStatus toStatus(OSQPInt status) {
    switch (status) {
    case OSQP_SOLVED:
        return SparseQpStatus::Solved;
    case OSQP_SOLVED_INACCURATE:
        return SparseQpStatus::SolvedInaccurate;
    case OSQP_PRIMAL_INFEASIBLE:
    case OSQP_PRIMAL_INFEASIBLE_INACCURATE:
        return SparseQpStatus::PrimalInfeasible;
    case OSQP_DUAL_INFEASIBLE:
    case OSQP_DUAL_INFEASIBLE_INACCURATE:
        return SparseQpStatus::DualInfeasible;
    case OSQP_MAX_ITER_REACHED:
    case OSQP_TIME_LIMIT_REACHED:
        return SparseQpStatus::IterationLimit;
    case OSQP_NON_CVX:
        return SparseQpStatus::InvalidInput;
    default:
        return SparseQpStatus::Failed;
    }
}

} // namespace

SparseQpSolution solveSparseQp(const SparseQp &qp, const SparseQpSettings &settings,
                               const Option<SparseQpWarmStart> &warm_start) {
    SparseQpSolution solution;
    const auto n = static_cast<OSQPInt>(qp.q.size());
    if (qp.P.rows() != n || qp.P.cols() != n || qp.A.cols() != n || qp.l.size() != qp.A.rows() ||
        qp.u.size() != qp.A.rows()) {
        solution.status = SparseQpStatus::InvalidInput;
        return solution;
    }

    Eigen::SparseMatrix<double> P = qp.P.triangularView<Eigen::Upper>();
    Eigen::SparseMatrix<double> A = qp.A;
    Eigen::VectorXd l = clampToOsqpInfinity(qp.l);
    Eigen::VectorXd u = clampToOsqpInfinity(qp.u);
    // OSQP rejects a problem without constraint rows; one free empty row is equivalent.
    if (A.rows() == 0) {
        A.resize(1, n);
        l = Eigen::VectorXd::Constant(1, -OSQP_INFTY);
        u = Eigen::VectorXd::Constant(1, OSQP_INFTY);
    }
    const auto m = static_cast<OSQPInt>(A.rows());
    CscView P_csc(P);
    CscView A_csc(A);
    Eigen::VectorXd q = qp.q;

    OSQPSettings osqp_settings;
    osqp_set_default_settings(&osqp_settings);
    osqp_settings.verbose = settings.verbose ? 1 : 0;
    osqp_settings.eps_abs = settings.eps_abs;
    osqp_settings.eps_rel = settings.eps_rel;
    osqp_settings.max_iter = settings.max_iter;
    osqp_settings.polishing = settings.polish ? 1 : 0;
    osqp_settings.warm_starting = warm_start.has_value() ? 1 : 0;

    OSQPSolver *raw_solver = nullptr;
    if (osqp_setup(&raw_solver, &P_csc.csc, q.data(), &A_csc.csc, l.data(), u.data(), m, n, &osqp_settings) != 0 ||
        raw_solver == nullptr) {
        if (raw_solver != nullptr) {
            osqp_cleanup(raw_solver);
        }
        solution.status = SparseQpStatus::InvalidInput;
        return solution;
    }
    const std::unique_ptr<OSQPSolver, decltype(&osqp_cleanup)> solver(raw_solver, &osqp_cleanup);

    if (warm_start.has_value() && warm_start->x.size() == n) {
        Eigen::VectorXd y = Eigen::VectorXd::Zero(m);
        if (warm_start->y.size() == qp.A.rows() && qp.A.rows() == m) {
            y = warm_start->y;
        }
        osqp_warm_start(solver.get(), warm_start->x.data(), y.data());
    }

    osqp_solve(solver.get());
    solution.status = toStatus(solver->info->status_val);
    solution.objective = solver->info->obj_val;
    solution.iterations = static_cast<int>(solver->info->iter);
    solution.polished = solver->info->status_polish == OSQP_POLISH_SUCCESS;
    if (solver->solution->x != nullptr) {
        solution.x = Eigen::Map<const Eigen::VectorXd>(solver->solution->x, n);
    }
    if (solver->solution->y != nullptr) {
        solution.y = Eigen::Map<const Eigen::VectorXd>(solver->solution->y, m).head(qp.A.rows());
    }
    return solution;
}

} // namespace vernon
