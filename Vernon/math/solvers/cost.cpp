#include "cost.h"

#include <limits>

#include <Eigen/Cholesky>

namespace vernon {

LinearCost::~LinearCost() = default;

void LinearCost::updateCoefficients(const Eigen::Ref<const Eigen::VectorXd> &new_a, double new_b) {
    VERNON_EXPECT(new_a.rows() == a_.rows(), "LinearCost cannot change its {} variables to {}.", a_.rows(),
                  new_a.rows());
    a_ = new_a;
    b_ = new_b;
}

void LinearCost::updateCoefficientEntry(int i, double val) {
    VERNON_EXPECT(i >= 0 && i < a_.rows(), "LinearCost coefficient {} is out of range {}.", i, a_.rows());
    a_(i) = val;
}

void LinearCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    y->resize(1);
    (*y)(0) = a_.dot(x) + b_;
}

void LinearCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    y->resize(1);
    (*y)(0) = a_.dot(x) + b_;
}

L1NormCost::L1NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(static_cast<int>(A.cols())), A_(A), b_(b) {
    VERNON_EXPECT(A_.rows() == b_.rows(), "L1NormCost expects A and b with equal rows, got {} and {}.", A_.rows(),
                  b_.rows());
}

L1NormCost::~L1NormCost() = default;

void L1NormCost::updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                                    const Eigen::Ref<const Eigen::VectorXd> &new_b) {
    VERNON_EXPECT(new_A.cols() == A_.cols(), "L1NormCost cannot change its {} variables to {}.", A_.cols(),
                  new_A.cols());
    VERNON_EXPECT(new_A.rows() == new_b.rows(), "L1NormCost expects A and b with equal rows, got {} and {}.",
                  new_A.rows(), new_b.rows());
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
    : L2NormCost(Eigen::SparseMatrix<double>(A.sparseView()), b) {}

L2NormCost::L2NormCost(Eigen::SparseMatrix<double> A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(static_cast<int>(A.cols())), A_(std::move(A)), b_(b) {
    VERNON_EXPECT(A_.rows() == b_.rows(), "L2NormCost expects A and b with equal rows, got {} and {}.", A_.rows(),
                  b_.rows());
}

L2NormCost::~L2NormCost() = default;

void L2NormCost::updateCoefficients(Eigen::SparseMatrix<double> new_A, const Eigen::Ref<const Eigen::VectorXd> &new_b) {
    VERNON_EXPECT(new_A.cols() == A_.cols(), "L2NormCost cannot change its {} variables to {}.", A_.cols(),
                  new_A.cols());
    VERNON_EXPECT(new_A.rows() == new_b.rows(), "L2NormCost expects A and b with equal rows, got {} and {}.",
                  new_A.rows(), new_b.rows());
    A_ = std::move(new_A);
    b_ = new_b;
}

void L2NormCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    y->resize(1);
    (*y)(0) = (A_ * x + b_).norm();
}

void L2NormCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    const AutoDiffVecXd r = A_ * x + b_;
    const Eigen::VectorXd value = extractValue(r);
    const double norm = value.norm();
    constexpr double kEps = std::numeric_limits<double>::epsilon();
    y->resize(1);
    // x/|x| is singular at the origin, where Ax + b = 0 is common, so the subgradient x/(|x| + ε) is used there.
    if (norm > 100 * kEps) {
        (*y)(0) = r.norm();
    } else {
        (*y)(0) = AutoDiffXd(norm, extractGradient(r).transpose() * value / (norm + 10 * kEps));
    }
}

QuadraticCost::~QuadraticCost() = default;

void QuadraticCost::updateHessianEntry(int i, int j, double val, std::optional<bool> is_hessian_psd) {
    VERNON_EXPECT(i >= 0 && i < Q_.rows() && j >= 0 && j < Q_.rows(),
                  "QuadraticCost entry ({}, {}) is out of range {}.", i, j, Q_.rows());
    Q_(i, j) = val;
    Q_(j, i) = val;
    is_convex_ = is_hessian_psd ? *is_hessian_psd : checkHessianPsd();
}

void QuadraticCost::updateLinearCoefficientEntry(int i, double val) {
    VERNON_EXPECT(i >= 0 && i < b_.rows(), "QuadraticCost coefficient {} is out of range {}.", i, b_.rows());
    b_(i) = val;
}

void QuadraticCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    y->resize(1);
    (*y)(0) = 0.5 * x.dot(Q_ * x) + b_.dot(x) + c_;
}

void QuadraticCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    // Chain rule on the closed-form gradient avoids autodiff through the O(n^2) product.
    const Eigen::VectorXd value = extractValue(x);
    const Eigen::MatrixXd dx = extractGradient(x);
    const Eigen::RowVectorXd xT_Q = value.transpose() * Q_;
    const Eigen::RowVectorXd dy = xT_Q + b_.transpose();
    const Eigen::Matrix<double, 1, 1> result(0.5 * xT_Q.dot(value) + b_.dot(value) + c_);
    *y = initializeAutoDiff(result, dy * dx);
}

bool QuadraticCost::checkHessianPsd() const { return Eigen::LDLT<Eigen::MatrixXd>(Q_).isPositive(); }

std::shared_ptr<QuadraticCost> makeQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                      const Eigen::Ref<const Eigen::VectorXd> &x_desired) {
    const double c = x_desired.dot(Q * x_desired);
    return std::make_shared<QuadraticCost>(2 * Q, -2 * Q * x_desired, c);
}

} // namespace vernon
