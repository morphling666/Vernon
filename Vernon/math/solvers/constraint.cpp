#include "constraint.h"

#include <utility>

#include "utils/format.hpp"

namespace vernon {

namespace {

Eigen::SparseMatrix<double> sparseIdentity(Eigen::Index rows) {
    Eigen::SparseMatrix<double> identity(rows, rows);
    identity.setIdentity();
    return identity;
}

bool allFinite(const Eigen::SparseMatrix<double> &A) {
    return Eigen::Map<const Eigen::VectorXd>(A.valuePtr(), A.nonZeros()).allFinite();
}

} // namespace

void Constraint::checkBounds() const {
    VERNON_EXPECT(lower_bound_.size() == num_constraints() && upper_bound_.size() == num_constraints(),
                  "Constraint {} expects bounds of size {}, got lower bound of size {} and upper bound of size {}.",
                  description(), num_constraints(), lower_bound_.size(), upper_bound_.size());
}

void Constraint::set_bounds(const Eigen::Ref<const Eigen::VectorXd> &lb, const Eigen::Ref<const Eigen::VectorXd> &ub) {
    lower_bound_ = lb;
    upper_bound_ = ub;
    checkBounds();
}

LinearConstraint::LinearConstraint(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                   const Eigen::Ref<const Eigen::VectorXd> &lb,
                                   const Eigen::Ref<const Eigen::VectorXd> &ub)
    : LinearConstraint(Eigen::SparseMatrix<double>(A.sparseView()), lb, ub) {}

LinearConstraint::LinearConstraint(Eigen::SparseMatrix<double> A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                                   const Eigen::Ref<const Eigen::VectorXd> &ub)
    : Constraint(static_cast<int>(A.rows()), static_cast<int>(A.cols()), lb, ub), A_(std::move(A)) {
    A_.makeCompressed();
    VERNON_EXPECT(allFinite(A_), "LinearConstraint {} has a non-finite coefficient.", description());
}

LinearConstraint::~LinearConstraint() = default;

void LinearConstraint::updateCoefficients(Eigen::SparseMatrix<double> new_A,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_ub) {
    VERNON_EXPECT(new_A.cols() == A_.cols(), "LinearConstraint {} cannot change its {} variables to {}.", description(),
                  A_.cols(), new_A.cols());
    new_A.makeCompressed();
    VERNON_EXPECT(allFinite(new_A), "LinearConstraint {} has a non-finite coefficient.", description());
    A_ = std::move(new_A);
    set_num_outputs(static_cast<int>(A_.rows()));
    set_bounds(new_lb, new_ub);
}

void LinearConstraint::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const { *y = A_ * x; }

void LinearConstraint::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const { *y = A_ * x; }

BoundingBoxConstraint::BoundingBoxConstraint(const Eigen::Ref<const Eigen::VectorXd> &lb,
                                             const Eigen::Ref<const Eigen::VectorXd> &ub)
    : LinearConstraint(sparseIdentity(lb.rows()), lb, ub) {}

BoundingBoxConstraint::~BoundingBoxConstraint() = default;

void BoundingBoxConstraint::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const { *y = x; }

void BoundingBoxConstraint::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const { *y = x; }

} // namespace vernon
