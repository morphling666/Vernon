//
// Created by teh on 11/16/2024.
//
#include "cost.h"

#include <memory>

#include "math/autodiff_gradient.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;
using std::make_shared;
using std::shared_ptr;

namespace vernon {

LinearCost::~LinearCost() = default;

void LinearCost::UpdateCoefficients(const Eigen::Ref<const Eigen::VectorXd> &new_a, double new_b) {
    if (new_a.rows() != a_.rows()) {
        throw std::runtime_error("Can't change the number of decision variables");
    }
    a_ = new_a;
    b_ = new_b;
}

void LinearCost::update_coefficient_entry(int i, double val) {
    assert(i >= 0 && i < a_.rows());
    a_[i] = val;
}

void LinearCost::update_constant_term(double new_b) { b_ = new_b; }

template <typename DerivedX, typename U>
void LinearCost::evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<U> *y) const {
    y->resize(1);
    (*y)(0) = a_.dot(x) + b_;
}

void LinearCost::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const { evalGeneric(x, y); }
void LinearCost::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const { evalGeneric(x, y); }

// void LinearCost::evalImpl(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
//                        VectorX<symbolic::Expression>* y) const {
//    DoEvalGeneric(x, y);
//}

L1NormCost::L1NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b)
    : Cost(A.cols()), A_(A), b_(b) {
    set_is_thread_safe(true);
    assert(A_.rows() == b_.rows());
}

L1NormCost::~L1NormCost() = default;

void L1NormCost::UpdateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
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

QuadraticCost::~QuadraticCost() = default;

void QuadraticCost::UpdateHessianEntry(int i, int j, double val, std::optional<bool> is_hessian_psd) {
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

void QuadraticCost::update_linear_coefficient_entry(int i, double val) {
    assert(i >= 0 && i < b_.rows());
    b_(i) = val;
}

void QuadraticCost::update_constant_term(double new_c) { c_ = new_c; }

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