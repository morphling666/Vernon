#ifndef VERNON_CONTRAINT_H
#define VERNON_CONTRAINT_H

#pragma once

#include <limits>
#include <string>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "evaluator_base.h"

namespace vernon {

/// lb <= f(x) <= ub with `num_constraints` rows. Equal bounds make an equality row; infinite bounds drop a side.
class Constraint : public EvaluatorBase {
public:
    template <typename DerivedLB, typename DerivedUB>
    Constraint(int num_constraints, int num_vars, const Eigen::MatrixBase<DerivedLB> &lb,
               const Eigen::MatrixBase<DerivedUB> &ub, const std::string &description = "")
        : EvaluatorBase(num_constraints, num_vars, description), lower_bound_(lb), upper_bound_(ub) {
        checkBounds();
    }

    /// Unbounded rows.
    Constraint(int num_constraints, int num_vars)
        : Constraint(num_constraints, num_vars,
                     Eigen::VectorXd::Constant(num_constraints, -std::numeric_limits<double>::infinity()),
                     Eigen::VectorXd::Constant(num_constraints, std::numeric_limits<double>::infinity())) {}

    const Eigen::VectorXd &lower_bound() const { return lower_bound_; }
    const Eigen::VectorXd &upper_bound() const { return upper_bound_; }

    int num_constraints() const { return num_outputs(); }

    /// Replaces both bounds; each must have num_constraints() rows.
    void set_bounds(const Eigen::Ref<const Eigen::VectorXd> &lb, const Eigen::Ref<const Eigen::VectorXd> &ub);

private:
    void checkBounds() const;

    Eigen::VectorXd lower_bound_;
    Eigen::VectorXd upper_bound_;
};

/// lb <= A x <= ub with a finite, sparse A.
class LinearConstraint : public Constraint {
public:
    LinearConstraint(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                     const Eigen::Ref<const Eigen::VectorXd> &ub);

    LinearConstraint(Eigen::SparseMatrix<double> A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                     const Eigen::Ref<const Eigen::VectorXd> &ub);

    ~LinearConstraint() override;

    const Eigen::SparseMatrix<double> &A() const { return A_; }

    /// Replaces A and the bounds. The number of rows may change; the number of variables may not.
    void updateCoefficients(Eigen::SparseMatrix<double> new_A, const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                            const Eigen::Ref<const Eigen::VectorXd> &new_ub);

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

private:
    Eigen::SparseMatrix<double> A_;
};

/// A x = b.
class LinearEqualityConstraint : public LinearConstraint {
public:
    LinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq, const Eigen::Ref<const Eigen::VectorXd> &beq)
        : LinearConstraint(Aeq, beq, beq) {}

    LinearEqualityConstraint(Eigen::SparseMatrix<double> Aeq, const Eigen::Ref<const Eigen::VectorXd> &beq)
        : LinearConstraint(std::move(Aeq), beq, beq) {}

    /// a'x = beq.
    LinearEqualityConstraint(const Eigen::Ref<const Eigen::RowVectorXd> &a, double beq)
        : LinearEqualityConstraint(Eigen::MatrixXd(a), Eigen::Matrix<double, 1, 1>(beq)) {}

    void updateCoefficients(Eigen::SparseMatrix<double> Aeq, const Eigen::Ref<const Eigen::VectorXd> &beq) {
        LinearConstraint::updateCoefficients(std::move(Aeq), beq, beq);
    }
};

/// lb <= x <= ub. Kept as its own type because solvers turn it into variable bounds instead of constraint rows.
class BoundingBoxConstraint : public LinearConstraint {
public:
    BoundingBoxConstraint(const Eigen::Ref<const Eigen::VectorXd> &lb, const Eigen::Ref<const Eigen::VectorXd> &ub);

    ~BoundingBoxConstraint() override;

private:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;
};

} // namespace vernon

#endif // VERNON_CONTRAINT_H
