//
// Created by teh on 11/2/2024.
//
#include "evaluator_base.h"

#include <Eigen/Sparse>
#include <set>
#include <unsupported/Eigen/CXX11/Tensor>

namespace vernon {

size_t EvaluatorBase::gradientSparsity() {
    if (gradient_nonzero_pattern_) {
        return gradient_nonzero_pattern_->size();
    }
    return num_vars_ * num_outputs_;
}

Option<size_t> EvaluatorBase::hessianSparsity() {
    auto hessian = evalHessian(Eigen::VectorXd::Zero(num_vars_));
    if (!hessian) {
        // if not provide hessian, return nullopt
        return std::nullopt;
    }
    // has hessian and has sparsity pattern
    if (hessian_nonzero_pattern_) {
        return hessian_nonzero_pattern_->size();
    }
    // has hessian but no sparsity pattern
    return num_outputs_ * num_vars_ * num_vars_;
}

Eigen::MatrixXd EvaluatorBase::evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    return ForwardDiff::jacobian(
        [this](const AutoDiffVecXd &x) {
            AutoDiffVecXd y;
            evalImpl(x, &y);
            return y;
        },
        x)[0];
}

Option<std::vector<Eigen::MatrixXd>> EvaluatorBase::evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const {
    return std::nullopt;
}

bool EvaluatorBase::supportHessian() const { return evalHessian(Eigen::VectorXd::Zero(num_vars_)).has_value(); }

EvaluatorBase::~EvaluatorBase() = default;

} // namespace vernon