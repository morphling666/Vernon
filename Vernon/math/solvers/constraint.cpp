//
// Created by teh on 11/2/2024.
//
#include "constraint.h"
#include "utils/format.hpp"
#include "utils/numeric.h"
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace vernon {

LinearConstraint::LinearConstraint(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                   const Eigen::Ref<const Eigen::VectorXd> &lb,
                                   const Eigen::Ref<const Eigen::VectorXd> &ub)
    : Constraint(A.rows(), A.cols(), lb, ub), A_(A) {
    set_is_thread_safe(true);
    assert(A.rows() == lb.rows());
    assert(A.array().allFinite());
    // set sparsity hint
    buildGradientNonZeroPattern();
    buildHessianNonZeroPattern();
}

LinearConstraint::LinearConstraint(const Eigen::SparseMatrix<double> &A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                                   const Eigen::Ref<const Eigen::VectorXd> &ub)
    : Constraint(A.rows(), A.cols(), lb, ub), A_(A) {
    set_is_thread_safe(true);
    assert(A.rows() == lb.rows());
    assert(A_.IsFinite());
    // set sparsity hint
    buildGradientNonZeroPattern();
    buildHessianNonZeroPattern();
}

LinearConstraint::~LinearConstraint() = default;

void Constraint::check(int num_constraints) const {
    if (lower_bound_.size() != num_constraints || upper_bound_.size() != num_constraints) {
        VERNON_PANIC("Constraint {} expects lower and upper bounds of size {}, got lower bound of size {} and upper "
                     "bound of size {}.",
                     this->description(), num_constraints, lower_bound_.size(), upper_bound_.size());
    }
}

void LinearConstraint::UpdateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_ub) {
    if (new_A.rows() != new_lb.rows() || new_lb.rows() != new_ub.rows()) {
        throw std::runtime_error("New constraints have invalid dimensions");
    }

    if (new_A.cols() != A_.get_as_sparse().cols()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }

    A_ = new_A;

    set_num_outputs(A_.get_as_sparse().rows());
    set_bounds(new_lb, new_ub);
    // set sparsity hint
    buildGradientNonZeroPattern();
}

void LinearConstraint::UpdateCoefficients(const Eigen::SparseMatrix<double> &new_A,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                                          const Eigen::Ref<const Eigen::VectorXd> &new_ub) {
    if (new_A.rows() != new_lb.rows() || new_lb.rows() != new_ub.rows()) {
        throw std::runtime_error("New constraints have invalid dimensions");
    }

    if (new_A.cols() != A_.get_as_sparse().cols()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    A_ = new_A;
    set_num_outputs(A_.get_as_sparse().rows());
    set_bounds(new_lb, new_ub);

    buildGradientNonZeroPattern();
}

// void LinearConstraint::RemoveTinyCoefficient(double tol) {
//    if (tol < 0) {
//        throw std::invalid_argument(
//                "RemoveTinyCoefficient: tol should be non-negative");
//    }
//    std::vector<Eigen::Triplet<double>> new_A_triplets;
//    const auto& A_sparse = A_.get_as_sparse();
//    new_A_triplets.reserve(A_sparse.nonZeros());
//    for (int i = 0; i < A_sparse.outerSize(); ++i) {
//        for (Eigen::SparseMatrix<double>::InnerIterator it(A_sparse, i); it; ++it) {
//            if (std::abs(it.value()) > tol) {
//                new_A_triplets.emplace_back(it.row(), it.col(), it.value());
//            }
//        }
//    }
//    Eigen::SparseMatrix<double> new_A(A_sparse.rows(), A_sparse.cols());
//    new_A.setFromTriplets(new_A_triplets.begin(), new_A_triplets.end());
//    UpdateCoefficients(new_A, lower_bound(), upper_bound());
//}

Eigen::MatrixXd LinearConstraint::evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    return A_.GetAsDense();
}

Option<std::vector<Eigen::MatrixXd>> LinearConstraint::evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    return std::vector<Eigen::MatrixXd>(num_constraints(), Eigen::MatrixXd::Zero(x.size(), x.size()));
}

template <typename DerivedX, typename ScalarY>
void LinearConstraint::evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<ScalarY> *y) const {
    y->resize(num_constraints());
    (*y) = A_.get_as_sparse() * x.template cast<ScalarY>();
}

void LinearConstraint::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    evalGeneric(x, y);
}

void LinearConstraint::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const { evalGeneric(x, y); }

// void LinearConstraint::evalImpl(
//        const Eigen::Ref<const VectorX<Symbol>>& x,
//        VectorX<Expression>* y) const {
//    evalGeneric(x, y);
//}

void LinearConstraint::buildGradientNonZeroPattern() {
    std::vector<std::pair<int, int>> pattern;
    auto dense_A = A_.GetAsDense();
    for (int i = 0; i < dense_A.rows(); ++i) {
        for (int j = 0; j < dense_A.cols(); ++j) {
            if (!utils::isZero(dense_A(i, j))) {
                pattern.emplace_back(i, j);
            }
        }
    }
    setGradientNonZeroPattern(std::move(pattern));
}

void LinearConstraint::buildHessianNonZeroPattern() {
    setHessianNonZeroPattern(std::vector<std::tuple<int, int, int>>{});
}

Eigen::SparseMatrix<double> ConstructSparseIdentity(int rows) {
    Eigen::SparseMatrix<double> mat(rows, rows);
    mat.setIdentity();
    return mat;
}

BoundingBoxConstraint::~BoundingBoxConstraint() = default;

BoundingBoxConstraint::BoundingBoxConstraint(const Eigen::Ref<const Eigen::VectorXd> &lb,
                                             const Eigen::Ref<const Eigen::VectorXd> &ub)
    : LinearConstraint(ConstructSparseIdentity(lb.rows()), lb, ub) {}

template <typename DerivedX, typename ScalarY>
void BoundingBoxConstraint::evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<ScalarY> *y) const {
    y->resize(num_constraints());
    (*y) = x.template cast<ScalarY>();
}

void BoundingBoxConstraint::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    evalGeneric(x, y);
}

void BoundingBoxConstraint::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    evalGeneric(x, y);
}

} // namespace vernon