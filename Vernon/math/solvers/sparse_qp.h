#ifndef VERNON_SPARSE_QP_H
#define VERNON_SPARSE_QP_H

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "utils/option.hpp"

namespace vernon {

/// min 0.5 x'Px + q'x  s.t.  l <= Ax <= u. Infinite bounds are allowed.
struct SparseQp {
    Eigen::SparseMatrix<double> P; ///< Upper triangle of a positive semidefinite matrix.
    Eigen::VectorXd q;
    Eigen::SparseMatrix<double> A;
    Eigen::VectorXd l;
    Eigen::VectorXd u;
};

struct SparseQpSettings {
    double eps_abs{1e-6};
    double eps_rel{1e-6};
    int max_iter{50000};
    /// Re-solves the KKT system on the active set found by ADMM, which is exact when that set is right.
    bool polish{true};
    bool verbose{false};
};

enum class SparseQpStatus {
    Solved,
    SolvedInaccurate,
    PrimalInfeasible,
    DualInfeasible,
    IterationLimit,
    InvalidInput,
    Failed,
};

struct SparseQpSolution {
    SparseQpStatus status{SparseQpStatus::Failed};
    Eigen::VectorXd x;
    /// Multipliers of the rows of A, signed so that P x + q + A' y = 0 at the solution: positive at an active
    /// upper bound, negative at an active lower bound.
    Eigen::VectorXd y;
    double objective{0.0};
    int iterations{0};
    bool polished{false};

    [[nodiscard]] bool solved() const {
        return status == SparseQpStatus::Solved || status == SparseQpStatus::SolvedInaccurate;
    }
};

struct SparseQpWarmStart {
    Eigen::VectorXd x;
    Eigen::VectorXd y;
};

/// Solves the QP with OSQP. x and y are filled whenever the solver produced an iterate.
SparseQpSolution solveSparseQp(const SparseQp &qp, const SparseQpSettings &settings = {},
                               const Option<SparseQpWarmStart> &warm_start = std::nullopt);

} // namespace vernon

#endif // VERNON_SPARSE_QP_H
