//
// Created by teh on 11/16/2024.
//
#include "cost.h"
#include "math/autodiff_gradient.h"
#include "utils/numeric.h"

#include <memory>

using Eigen::MatrixXd;
using Eigen::VectorXd;
using std::make_shared;
using std::shared_ptr;

namespace vernon {

LinearCost::~LinearCost() = default;

void LinearCost::updateCoefficients(const Eigen::Ref<const Eigen::VectorXd> &new_a, double new_b) {
    if (new_a.rows() != a_.rows()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    a_ = new_a;
    b_ = new_b;

    buildGradientNonZeroPattern();
}

void LinearCost::updateCoefficientEntry(int i, double val) {
    assert(i >= 0 && i < a_.rows());
    a_[i] = val;

    buildGradientNonZeroPattern();
}

void LinearCost::updateConstantTerm(double new_b) { b_ = new_b; }

Eigen::MatrixXd LinearCost::evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const { return a_; }

Option<std::vector<Eigen::MatrixXd>> LinearCost::evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(x.size(), x.size());
    return std::vector{std::move(hessian)};
}

template <typename DerivedX, typename U>
void LinearCost::evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<U> *y) const {
    y->resize(1);
    (*y)(0) = a_.dot(x) + b_;
}

void LinearCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const { evalGeneric(x, y); }
void LinearCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const { evalGeneric(x, y); }

// void LinearCost::evalImpl(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
//                        VectorX<symbolic::Expression>* y) const {
//    evalGeneric(x, y);
//}

void LinearCost::buildGradientNonZeroPattern() {
    std::vector<std::pair<int, int>> pattern;
    for (int i = 0; i < a_.size(); ++i) {
        if (!utils::isZero(a_(i))) {
            pattern.emplace_back(i, 0);
        }
    }
    setGradientNonZeroPattern(std::move(pattern));
}

void LinearCost::buildHessianNonZeroPattern() { setHessianNonZeroPattern(std::vector<std::tuple<int, int, int>>{}); }

L1NormCost::L1NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(A.cols()), A_(A), b_(b) {
    set_is_thread_safe(true);
    assert(A_.rows() == b_.rows());
}

L1NormCost::~L1NormCost() = default;

void L1NormCost::updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                                    const Eigen::Ref<const Eigen::VectorXd> &new_b) {
    if (new_A.cols() != A_.cols()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    if (new_A.rows() != new_b.rows()) {
        throw std::runtime_error("A and b must have the same number of rows.");
    }

    A_ = new_A;
    b_ = new_b;
}

void L1NormCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    y->resize(1);
    (*y)(0) = (A_ * x + b_).lpNorm<1>();
}

void L1NormCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    y->resize(1);
    (*y)(0) = (A_ * x + b_).lpNorm<1>();
}

L2NormCost::L2NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(A.cols()), A_(A), b_(b) {
    set_is_thread_safe(true);
}

L2NormCost::L2NormCost(const Eigen::SparseMatrix<double> &A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(A.cols()), A_(A), b_(b) {
    set_is_thread_safe(true);
}

L2NormCost::~L2NormCost() = default;

void L2NormCost::updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                                    const Eigen::Ref<const Eigen::VectorXd> &new_b) {
    if (new_A.cols() != A_.get_as_sparse().cols()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    if (new_A.rows() != new_b.rows()) {
        throw std::runtime_error("A and b must have the same number of rows.");
    }
    A_ = new_A;
    b_ = new_b;
}

void L2NormCost::updateCoefficients(const Eigen::SparseMatrix<double> &new_A,
                                    const Eigen::Ref<const Eigen::VectorXd> &new_b) {
    if (new_A.cols() != A_.get_as_sparse().cols()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    if (new_A.rows() != new_b.rows()) {
        throw std::runtime_error("A and b must have the same number of rows.");
    }
    A_ = new_A;
    b_ = new_b;
}

void L2NormCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    y->resize(1);
    (*y)(0) = (A_.get_as_sparse() * x + b_).norm();
}

/** The 2-norm function |x| is not differentiable at x=0 (its gradient is
 x/|x|, which has a division-by-zero problem). On the other hand, x=0 happens
 very often. Hence we return a subgradient x/(|x| + ε) when x is
 almost 0, and returns the original gradient, x/|x|, otherwise. */
template <typename Derived> typename Derived::Scalar differentiableNorm(const Eigen::MatrixBase<Derived> &x) {
    // We only support vectors for now.
    static_assert(Derived::ColsAtCompileTime == 1);

    const double kEps = std::numeric_limits<double>::epsilon();
    if constexpr (std::is_same_v<typename Derived::Scalar, AutoDiffXd>) {
        const Eigen::Matrix<double, Derived::RowsAtCompileTime, Derived::ColsAtCompileTime> x_val = extractValue(x);
        const double norm_val = x_val.norm();
        if (norm_val > 100 * kEps) {
            return x.norm();
        } else {
            return AutoDiffXd(norm_val, extractGradient(x).transpose() * x_val / (norm_val + 10 * kEps));
        }
    } else {
        return x.norm();
    }
}

void L2NormCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    y->resize(1);
    (*y)(0) = differentiableNorm(A_.get_as_sparse() * x + b_);
}

// void L2NormCost::DoEval(const Eigen::Ref<const VectorX<symbolic::Symbol>> &x,
//                         VectorX<symbolic::Expression> *y) const {
//     y->resize(1);
//     (*y)(0) = sqrt((A_.get_as_sparse() * x + b_).squaredNorm());
// }

QuadraticCost::~QuadraticCost() = default;

void QuadraticCost::updateHessianEntry(int i, int j, double val, std::optional<bool> is_hessian_psd) {
    assert(i >= 0 && i < Q_.rows());
    assert(j >= 0 && j < Q_.rows());
    Q_(i, j) = val;
    Q_(j, i) = val;
    if (is_hessian_psd.has_value()) {
        is_convex_ = is_hessian_psd.value();
    } else {
        is_convex_ = checkHessianPsd();
    }
}

void QuadraticCost::updateLinearCoefficientEntry(int i, double val) {
    assert(i >= 0 && i < b_.rows());
    b_(i) = val;
}

void QuadraticCost::updateConstantTerm(double new_c) { c_ = new_c; }

Eigen::MatrixXd QuadraticCost::evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const { return Q_ * x + b_; }

Option<std::vector<Eigen::MatrixXd>> QuadraticCost::evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    return std::vector{Q_};
}

template <typename DerivedX, typename U>
void QuadraticCost::evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<U> *y) const {
    y->resize(1);
    *y = .5 * x.transpose() * Q_ * x + b_.transpose() * x;
    (*y)(0) += c_;
}

void QuadraticCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    evalGeneric(x, y);
}

void QuadraticCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    // Specialized evaluation of cost and gradient
    const MatrixXd dx = extractGradient(x);
    const Eigen::VectorXd x_val = extractValue(x);
    const Eigen::RowVectorXd xT_times_Q = x_val.transpose() * Q_;
    const Vector1d result(.5 * xT_times_Q.dot(x_val) + b_.dot(x_val) + c_);
    const Eigen::RowVectorXd dy = xT_times_Q + b_.transpose();

    // If dx is the identity matrix (very common here), then skip the chain rule
    // multiplication dy * dx
    if (dx.rows() == x.size() && dx.cols() == x.size() && dx == MatrixXd::Identity(x.size(), x.size())) {
        *y = initializeAutoDiff(result, dy);
    } else {
        *y = initializeAutoDiff(result, dy * dx);
    }
}

void QuadraticCost::buildHessianNonZeroPattern() {
    std::vector<std::tuple<int, int, int>> pattern;
    for (int i = 0; i < Q_.rows(); ++i) {
        for (int j = 0; j < Q_.cols(); ++j) {
            if (!utils::isZero(Q_(i, j))) {
                pattern.emplace_back(0, i, j);
            }
        }
    }
}

shared_ptr<QuadraticCost> makeQuadraticErrorCost(const Eigen::Ref<const MatrixXd> &Q,
                                                 const Eigen::Ref<const VectorXd> &x_desired) {
    const double c = x_desired.dot(Q * x_desired);
    return make_shared<QuadraticCost>(2 * Q, -2 * Q * x_desired, c);
}

bool QuadraticCost::checkHessianPsd() {
    Eigen::LDLT<Eigen::MatrixXd> ldlt_solver;
    ldlt_solver.compute(Q_);
    return ldlt_solver.isPositive();
}

} // namespace vernon

// void L1NormCost::DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
//                        VectorX<symbolic::Expression>* y) const {
//    y->resize(1);
//    (*y)(0) = (A_ * x + b_).cwiseAbs().sum();
//}