//
// Created by teh on 11/2/2024.
//

#ifndef VERNON_EVALUATOR_BASE_H
#define VERNON_EVALUATOR_BASE_H

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "math/autodiff.h"
#include "math/symbolic/expression.h"

using Expression = Vernon::Symbolic::Expression;
using Symbol = Vernon::Symbolic::Symbol;
using namespace std;

class EvaluatorBase {
public:
    virtual ~EvaluatorBase();

    /**
     * Evaluates the expression.
     * @param[in] x A `num_vars` x 1 input vector.
     * @param[out] y A `num_outputs` x 1 output vector.
     */
    void Eval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        DoEval(x, y);
        assert(y->rows() == num_outputs_);
    }

    /**
     * Evaluates the expression.
     * @param[in] x A `num_vars` x 1 input vector.
     * @param[out] y A `num_outputs` x 1 output vector.
     */
    void Eval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        DoEval(x, y);
        assert(y->rows() == num_outputs_);
    }

    /**
     * Evaluates the expression.
     * @param[in] x A `num_vars` x 1 input vector.
     * @param[out] y A `num_outputs` x 1 output vector.
     */
    // void Eval(const Eigen::Ref<const VectorX<Symbol>>& x,
    //          VectorX<Expression>* y) const {
    //    assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
    //    DoEval(x, y);
    //    assert(y->rows() == num_outputs_);
    //}

    /**
     * Set a human-friendly description for the evaluator.
     */
    void set_description(const std::string &description) { description_ = description; }

    /**
     * Getter for a human-friendly description for the evaluator.
     */
    const std::string &get_description() const { return description_; }

    /**
     * Getter for the number of variables, namely the number of rows in x, as
     * used in Eval(x, y).
     */
    int num_vars() const { return num_vars_; }

    /**
     * Getter for the number of outputs, namely the number of rows in y, as used
     * in Eval(x, y).
     */
    int num_outputs() const { return num_outputs_; }

    /**
     * Returns whether it is safe to call Eval in parallel.
     */
    bool is_thread_safe() const { return is_thread_safe_; }

protected:
    /**
     * Constructs a evaluator.
     * @param num_outputs. The number of rows in the output.
     * @param num_vars. The number of rows in the input.
     * If the input dimension is not known, then set `num_vars` to Eigen::Dynamic.
     * @param description A human-friendly description.
     * @see Eval(...)
     */
    EvaluatorBase(int num_outputs, int num_vars, const std::string &description = "")
        : num_vars_(num_vars), num_outputs_(num_outputs), description_(description), is_thread_safe_(false) {}

    /**
     * Implements expression evaluation for scalar type double.
     * @param x Input vector.
     * @param y Output vector.
     * @pre x must be of size `num_vars` x 1.
     * @post y will be of size `num_outputs` x 1.
     */
    virtual void DoEval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const = 0;

    /**
     * Implements expression evaluation for scalar type AutoDiffXd.
     * @param x Input vector.
     * @param y Output vector.
     * @pre x must be of size `num_vars` x 1.
     * @post y will be of size `num_outputs` x 1.
     */
    virtual void DoEval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const = 0;

    /**
     * Implements expression evaluation for scalar type symbolic::Expression.
     * @param[in] x Input vector.
     * @param[out] y Output vector.
     * @pre x must be of size `num_vars` x 1.
     * @post y will be of size `num_outputs` x 1.
     */
    // virtual void DoEval(const Eigen::Ref<const VectorX<Symbol>>& x,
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

private:
    int num_vars_{};
    int num_outputs_{};
    std::string description_;
    bool is_thread_safe_{};
};

#endif // VERNON_EVALUATOR_BASE_H
