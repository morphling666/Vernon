//
// Created by teh on 11/2/2024.
//

#ifndef VERNON_EVALUATOR_BASE_H
#define VERNON_EVALUATOR_BASE_H

#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "math/autodiff.h"
#include "math/symbolic/expression.h"

namespace vernon {

using symbolic::Expression;
using symbolic::Symbol;

/// \brief mapping R^m -> R^n
class EvaluatorBase {
public:
    virtual ~EvaluatorBase();

    /// \brief Evaluates the expression.
    /// \param x: A `num_vars` x 1 input vector.
    /// \param y: A `num_outputs` x 1 output vector.
    void eval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        evalImpl(x, y);
        assert(y->rows() == num_outputs_);
    }

    /// \brief Evaluates the expression with autodiff.
    /// \param x: A `num_vars` x 1 input vector.
    /// \param y: A `num_outputs` x 1 output vector.
    void eval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        evalImpl(x, y);
        assert(y->rows() == num_outputs_);
    }

    /// \brief Evaluates the expression with symbolic.
    /// \param x: A `num_vars` x 1 input vector.
    /// \param y: A `num_outputs` x 1 output vector.
    // void eval(const Eigen::Ref<const VectorX<Symbol>>& x,
    //          VectorX<Expression>* y) const {
    //    assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
    //    evalImpl(x, y);
    //    assert(y->rows() == num_outputs_);
    //}
    /// \brief get the maximum possible non-zero element number of gradient.
    size_t gradientSparsity();

    /// \brief If and only if providing hessian matrix, then get the maximum possible non-zero element number of
    /// hessian.
    Option<size_t> hessianSparsity();

    const Option<std::vector<std::pair<int, int>>> &gradientNonZeroPattern() const { return gradient_nonzero_pattern_; }

    const Option<std::vector<std::tuple<int, int, int>>> &hessianNonZeroPattern() const {
        return hessian_nonzero_pattern_;
    }

    /// \brief eval gradient which is default calculated by autodiff, but developers can override this function for
    /// different use case
    virtual Eigen::MatrixXd evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const;

    /// \brief option to provide hessian matrix for newton's method
    virtual Option<std::vector<Eigen::MatrixXd>> evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const;

    /// \brief check hessian supportable
    bool supportHessian() const;

    /// \brief mutable description for the evaluator.
    std::string &description() { return description_; }

    /// \brief immutable description for the evaluator.
    const std::string &description() const { return description_; }

    /// \brief Getter for the number of variables, namely the number of rows in x, as used in eval(x, y).
    int num_vars() const { return num_vars_; }

    /// \brief Getter for the number of outputs, namely the number of rows in y, as used in eval(x, y)
    int num_outputs() const { return num_outputs_; }

    /**
     * Returns whether it is safe to call Eval in parallel.
     */
    bool is_thread_safe() const { return is_thread_safe_; }

protected:
    /// \brief Constructs a evaluator.
    /// \param num_outputs: The number of rows in the output.
    /// \param num_vars: The number of rows in the input.
    /// If the input dimension is not known, then set `num_vars` to Eigen::Dynamic.
    /// \param description: A human-friendly description.
    EvaluatorBase(int num_outputs, int num_vars, std::string description = "")
        : num_vars_(num_vars), num_outputs_(num_outputs), description_(std::move(description)) {}

    /// \brief Implements expression evaluation for scalar type double.
    /// \param x: Input vector.
    /// \param y: Output vector.
    /// x must be of size `num_vars` x 1.
    /// y will be of size `num_outputs` x 1.
    virtual void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const = 0;

    /// \brief Implements expression evaluation for scalar type AutoDiffXd.
    /// \param x: Input vector.
    /// \param y: Output vector.
    /// x must be of size `num_vars` x 1.
    /// y will be of size `num_outputs` x 1.
    virtual void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const = 0;

    /// \brief Implements expression evaluation for scalar type Symbol.
    /// \param x: Input vector.
    /// \param y: Output vector.
    /// x must be of size `num_vars` x 1.
    /// y will be of size `num_outputs` x 1.
    // virtual void evalImpl(const Eigen::Ref<const VectorX<Symbol>>& x,
    //                    VectorX<Expression>* y) const = 0;

    // Setter for the number of outputs.
    // This method is only meant to be called, if the sub-class structure permits
    // to change the number of outputs. One example is LinearConstraint in
    // solvers/Constraint.h, which can change the number of outputs, if the
    // matrix in the linear constraint is resized.
    void set_num_outputs(int num_outputs) { num_outputs_ = num_outputs; }

    // Changes the thread safety of this constraint. Subclasses for which it is
    // threadsafe to call Eval should use this method to change the value of
    // is_thread_safe_ in the constructor. It should not be possible to change the
    // thread-safety of the constraint after construction, so this method is
    // intentionally protected.
    void set_is_thread_safe(bool is_thread_safe) { is_thread_safe_ = is_thread_safe; }

    virtual void buildGradientNonZeroPattern() {}
    virtual void buildHessianNonZeroPattern() {}

    void setGradientNonZeroPattern(std::vector<std::pair<int, int>> pattern) {
        gradient_nonzero_pattern_ = std::move(pattern);
    }
    void setHessianNonZeroPattern(std::vector<std::tuple<int, int, int>> pattern) {
        hessian_nonzero_pattern_ = std::move(pattern);
    }

private:
    int num_vars_{};
    int num_outputs_{};
    std::string description_;
    bool is_thread_safe_{false};
    // mark the maximum nonzero position in gradient
    Option<std::vector<std::pair<int, int>>> gradient_nonzero_pattern_;
    // mark the non-zero position in hessian
    Option<std::vector<std::tuple<int, int, int>>> hessian_nonzero_pattern_;
};

} // namespace vernon

#endif // VERNON_EVALUATOR_BASE_H
