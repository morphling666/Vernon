//
// Created by teh on 11/2/2024.
//

#ifndef VERNON_CONTRAINT_H
#define VERNON_CONTRAINT_H

#pragma once

#include <limits>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "evaluator_base.h"
#include "math/eigen_type.h"
#include "math/sparse_and_dense_matrix.h"
#include "math/symbolic/expression.h"

namespace vernon {

using symbolic::Expression;
using symbolic::Symbol;

class Constraint : public EvaluatorBase {
public:
    /**
     * Constructs a constraint which has `num_constraints` rows, with an input
     * `num_vars` x 1 vector.
     * @param num_constraints. The number of rows in the constraint output.
     * @param num_vars. The number of rows in the input.
     * If the input dimension is unknown, then set `num_vars` to Eigen::Dynamic.
     * @param lb Lower bound, which must be a `num_constraints` x 1 vector, lb
     * cannot contain NAN.
     * @param ub Upper bound, which must be a `num_constraints` x 1 vector, ub
     * cannot contain NAN.
     * @see Eval(...)
     */
    template <typename DerivedLB, typename DerivedUB>
    Constraint(int num_constraints, int num_vars, const Eigen::MatrixBase<DerivedLB> &lb,
               const Eigen::MatrixBase<DerivedUB> &ub, const std::string &description = "")
        : EvaluatorBase(num_constraints, num_vars, description), lower_bound_(lb), upper_bound_(ub) {
        check(num_constraints);
    }

    /**
     * Constructs a constraint which has `num_constraints` rows, with an input
     * `num_vars` x 1 vector, with no bounds.
     * @param num_constraints. The number of rows in the constraint output.
     * @param num_vars. The number of rows in the input.
     * If the input dimension is unknown, then set `num_vars` to Eigen::Dynamic.
     * @see Eval(...)
     */
    Constraint(int num_constraints, int num_vars)
        : Constraint(num_constraints, num_vars,
                     Eigen::VectorXd::Constant(num_constraints, -std::numeric_limits<double>::infinity()),
                     Eigen::VectorXd::Constant(num_constraints, std::numeric_limits<double>::infinity())) {}

    const Eigen::VectorXd &lower_bound() const { return lower_bound_; }
    const Eigen::VectorXd &upper_bound() const { return upper_bound_; }

    /** Number of rows in the output constraint. */
    int num_constraints() const { return num_outputs(); }

protected:
    /** Updates the lower bound. */
    void UpdateLowerBound(const Eigen::Ref<const Eigen::VectorXd> &new_lb) {
        if (new_lb.rows() != num_constraints()) {
            throw std::logic_error("Lower bound has invalid dimension.");
        }
        lower_bound_ = new_lb;
    }

    /** Updates the upper bound. */
    void UpdateUpperBound(const Eigen::Ref<const Eigen::VectorXd> &new_ub) {
        if (new_ub.rows() != num_constraints()) {
            throw std::logic_error("Upper bound has invalid dimension.");
        }
        upper_bound_ = new_ub;
    }

    /**
     * Set the upper and lower bounds of the constraint.
     * @param new_lb . A `num_constraints` x 1 vector.
     * @param new_ub. A `num_constraints` x 1 vector..
     */
    void set_bounds(const Eigen::Ref<const Eigen::VectorXd> &new_lb, const Eigen::Ref<const Eigen::VectorXd> &new_ub) {
        UpdateLowerBound(new_lb);
        UpdateUpperBound(new_ub);
    }

private:
    void check(int num_constraints) const;

    Eigen::VectorXd lower_bound_;
    Eigen::VectorXd upper_bound_;
};

/**
 * Implements a constraint of the form @f$ lb <= Ax <= ub @f$
 *
 * @ingroup solver_evaluators
 */
class LinearConstraint : public Constraint {
public:
    /**
     * Construct the linear constraint lb <= A*x <= ub
     * Throws if A has any entry which is not finite.
     */
    LinearConstraint(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                     const Eigen::Ref<const Eigen::VectorXd> &ub);

    /**
     * Overloads constructor with a sparse A matrix.
     * Throws if A has any entry which is not finite.
     */
    LinearConstraint(const Eigen::SparseMatrix<double> &A, const Eigen::Ref<const Eigen::VectorXd> &lb,
                     const Eigen::Ref<const Eigen::VectorXd> &ub);

    ~LinearConstraint() override;

    /**
     * Updates the linear term, upper and lower bounds in the linear constraint.
     * The updated constraint is:
     * new_lb <= new_A * x <= new_ub
     * Note that the size of constraints (number of rows) can change, but the
     * number of variables (number of cols) cannot.
     *
     * Throws if new_A has any entry which is not finite or if new_A, new_lb, and
     * new_ub don't all have the same number of rows.
     *
     * @param new_A new linear term
     * @param new_lb new lower bound
     * @param new_up new upper bound
     */
    void UpdateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                            const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                            const Eigen::Ref<const Eigen::VectorXd> &new_ub);

    /**
     * Overloads UpdateCoefficients but with a sparse A matrix.
     *
     * Throws if new_A has any entry which is not finite or if new_A, new_lb, and
     * new_ub don't all have the same number of rows.
     *
     */
    void UpdateCoefficients(const Eigen::SparseMatrix<double> &new_A, const Eigen::Ref<const Eigen::VectorXd> &new_lb,
                            const Eigen::Ref<const Eigen::VectorXd> &new_ub);

    /**
     * Sets A(i, j) to zero if abs(A(i, j)) <= tol.
     * Oftentimes the coefficient A is computed numerically with round-off errors.
     * Such small round-off errors can cause numerical issues for certain
     * optimization solvers. Hence it is recommended to remove the tiny
     * coefficients to achieve numerical robustness.
     * @param tol The entries in A with absolute value <= tol will be set to 0.
     * @note tol>= 0.
     */
    // void RemoveTinyCoefficient(double tol);

    Eigen::MatrixXd evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

    Option<std::vector<Eigen::MatrixXd>> evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

    using Constraint::set_bounds;
    using Constraint::UpdateLowerBound;
    using Constraint::UpdateUpperBound;

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void evalImpl(const Eigen::Ref<const VectorX<Symbol>>& x,
    //            VectorX<Expression>* y) const override;
    void buildGradientNonZeroPattern() override;
    void buildHessianNonZeroPattern() override;
    // std::ostream& DoDisplay(std::ostream&,
    //                        const VectorX<Symbol>&) const override;

    // std::string DoToLatex(const VectorX<Symbol>&, int) const override;

    SparseAndDenseMatrix A_;

private:
    template <typename DerivedX, typename ScalarY>
    void evalGeneric(const Eigen::MatrixBase<DerivedX> &x, Eigen::VectorX<ScalarY> *y) const;
};

/**
 * Implements a constraint of the form Ax = b
 */
class LinearEqualityConstraint : public LinearConstraint {
public:
    /**
     * Constructs the linear equality constraint Aeq * x = beq.
     * Throws is any entry in Aeq or beq is not finite.
     */
    LinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq, const Eigen::Ref<const Eigen::VectorXd> &beq)
        : LinearConstraint(Aeq, beq, beq) {}

    /**
     * Overloads the constructor with a sparse matrix Aeq.
     */
    LinearEqualityConstraint(const Eigen::SparseMatrix<double> &Aeq, const Eigen::Ref<const Eigen::VectorXd> &beq)
        : LinearConstraint(Aeq, beq, beq) {}

    /**
     * Constructs the linear equality constraint a.dot(x) = beq
     */
    LinearEqualityConstraint(const Eigen::Ref<const Eigen::RowVectorXd> &a, double beq)
        : LinearEqualityConstraint(a, Eigen::Matrix<double, 1, 1>(beq)) {}

    /*
     * @brief change the parameters of the constraint (A and b), but not the
     * variable associations.
     *
     * Note that A and b can change size in the rows only (representing a
     * different number of linear constraints, but on the same decision
     * variables).
     *
     * Throws if any entry of beq or Aeq is not finite.
     */
    void UpdateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                            const Eigen::Ref<const Eigen::VectorXd> &beq) {
        LinearConstraint::UpdateCoefficients(Aeq, beq, beq);
    }

    // private:
    ///**
    // * The user should not call this function. Call UpdateCoefficients(Aeq, beq)
    // * instead.
    // */
    // template <typename DerivedA, typename DerivedL, typename DerivedU>
    // void UpdateCoefficients(const Eigen::MatrixBase<DerivedA>&,
    //                        const Eigen::MatrixBase<DerivedL>&,
    //                        const Eigen::MatrixBase<DerivedU>&) {
    //    static_assert(
    //            !std::is_same_v<DerivedA, DerivedA>,
    //            "This method should not be called form `LinearEqualityConstraint`");
    //}
};

/**
 * Implements a constraint of the form @f$ lb <= x <= ub @f$
 *
 * Note: the base Constraint class (as implemented at the moment) could
 * play this role.  But this class enforces that it is ONLY a bounding
 * box constraint, and not something more general.  Some solvers use
 * this information to handle bounding box constraints differently than
 * general constraints, so use of this form is encouraged.
 *
 */
class BoundingBoxConstraint : public LinearConstraint {
public:
    BoundingBoxConstraint(const Eigen::Ref<const Eigen::VectorXd> &lb, const Eigen::Ref<const Eigen::VectorXd> &ub);

    ~BoundingBoxConstraint() override;

private:
    template <typename DerivedX, typename ScalarY>
    void evalGeneric(const Eigen::MatrixBase<DerivedX> &x, Eigen::VectorX<ScalarY> *y) const;

    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void evalImpl(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
    //            VectorX<symbolic::Expression>* y) const override;
};

} // namespace vernon

#endif // VERNON_CONTRAINT_H
