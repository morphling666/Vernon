#ifndef VERNON_EVALUATOR_BASE_H
#define VERNON_EVALUATOR_BASE_H

#pragma once

#include <cassert>
#include <string>
#include <utility>

#include <Eigen/Core>

#include "math/autodiff.h"

namespace vernon {

/**
 * A function y = f(x) from `num_vars` inputs to `num_outputs` outputs, evaluable on doubles and on autodiff
 * scalars. Solvers take derivatives through the autodiff overload (see internal::ProgramModel), so subclasses only
 * implement the two evalImpl overloads.
 */
class EvaluatorBase {
public:
    virtual ~EvaluatorBase();

    void eval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        evalImpl(x, y);
        assert(y->rows() == num_outputs_);
    }

    void eval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
        assert(x.rows() == num_vars_ || num_vars_ == Eigen::Dynamic);
        evalImpl(x, y);
        assert(y->rows() == num_outputs_);
    }

    std::string &description() { return description_; }
    const std::string &description() const { return description_; }

    /// Number of inputs, or Eigen::Dynamic when it is not fixed.
    int num_vars() const { return num_vars_; }
    int num_outputs() const { return num_outputs_; }

protected:
    EvaluatorBase(int num_outputs, int num_vars, std::string description = "")
        : num_vars_(num_vars), num_outputs_(num_outputs), description_(std::move(description)) {}

    virtual void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const = 0;
    virtual void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const = 0;

    /// For subclasses whose output count follows their coefficients, e.g. LinearConstraint::updateCoefficients.
    void set_num_outputs(int num_outputs) { num_outputs_ = num_outputs; }

private:
    int num_vars_{};
    int num_outputs_{};
    std::string description_;
};

} // namespace vernon

#endif // VERNON_EVALUATOR_BASE_H
