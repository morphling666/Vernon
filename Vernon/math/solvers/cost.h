//
// Created by teh on 11/16/2024.
//

#ifndef VERNON_COST_H
#define VERNON_COST_H

#pragma once

#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/SparseCore>

#include "math/decision_variable.h"
#include "math/solvers/evaluator_base.h"
#include "math/sparse_and_dense_matrix.h"

namespace vernon {

/// \brief Provides an abstract base for all costs.
class Cost : public EvaluatorBase {

protected:
    /// \brief Constructs a cost evaluator.
    /// \param num_vars: Number of input variables.
    /// \param description: Human-friendly description.
    explicit Cost(int num_vars, std::string description = "") : EvaluatorBase(1, num_vars, std::move(description)) {}
};

/**
 * Implements a cost of the form @f[ a'x + b @f].
 */
class LinearCost : public Cost {
public:
    /// \brief Construct a linear cost of the form f(x) = a'x + b.
    /// \param a: Linear term.
    /// \param b (optional) Constant term.
    LinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b = 0.) : Cost(a.rows()), a_(a), b_(b) {
        set_is_thread_safe(true);

        buildGradientNonZeroPattern();
        buildHessianNonZeroPattern();
    }

    ~LinearCost() override;

    // Eigen::SparseMatrix<double> GetSparseMatrix() const {
    //    // TODO(eric.cousineau): Consider storing or caching sparse matrix, such
    //    // that we can return a const lvalue reference.
    //    return a_.sparseView();
    //}

    const Eigen::VectorXd &a() const { return a_; }

    double b() const { return b_; }

    /// \brief Updates the coefficients of the cost.
    /// Note that the number of variables (size of a) cannot change.
    /// \param new_a: New linear term.
    /// \param new_b: (optional) New constant term.
    void updateCoefficients(const Eigen::Ref<const Eigen::VectorXd> &new_a, double new_b = 0.);

    /// \brief Updates one entry in the coefficient of the cost.
    /// a[i] = val.
    /// \param i The index of the coefficient to be updated.
    /// \param val The value of that updated entry.
    void updateCoefficientEntry(int i, double val);

    /// \brief Updates the constant term in the cost to `new_b`.
    void updateConstantTerm(double new_b);

    Eigen::MatrixXd evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

    Option<std::vector<Eigen::MatrixXd>> evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void evalImpl(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
    //            VectorX<symbolic::Expression>* y) const override;
    void buildGradientNonZeroPattern() override;
    void buildHessianNonZeroPattern() override;

private:
    template <typename DerivedX, typename U>
    void evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<U> *y) const;

    Eigen::VectorXd a_;
    double b_{};
};

/// \brief Implements a cost of the form ‖Ax + b‖₁. Note that this cost is
/// non-differentiable when any element of Ax + b equals zero.
class L1NormCost : public Cost {
public:
    /// \brief Construct a cost of the form ‖Ax + b‖₁.
    /// \param A Linear term.
    /// \param b Constant term.
    L1NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b);

    ~L1NormCost() override;

    const Eigen::MatrixXd &A() const { return A_; }

    const Eigen::VectorXd &b() const { return b_; }

    /// \brief Updates the coefficients of the cost.
    /// Note that the number of variables (columns of A) cannot change.
    /// \param new_A: New linear term.
    /// \param new_b: New constant term.
    void updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                            const Eigen::Ref<const Eigen::VectorXd> &new_b);

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void evalImpl(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
    //            VectorX<symbolic::Expression>* y) const override;

private:
    Eigen::MatrixXd A_;
    Eigen::VectorXd b_;
};

/// \brief Implements a cost of the form ‖Ax + b‖₂.
class L2NormCost : public Cost {
public:
    /// \brief Construct a cost of the form ‖Ax + b‖₂.
    /// \param A: Linear term.
    /// \param b: Constant term.
    /// TODO: Add an option to select an implementation that smooths the
    /// gradient discontinuity at the origin.
    L2NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b);

    /// \brief Overloads constructor with a sparse A matrix.
    L2NormCost(const Eigen::SparseMatrix<double> &A, const Eigen::Ref<const Eigen::VectorXd> &b);

    ~L2NormCost() override;

    const Eigen::SparseMatrix<double> &get_sparse_A() const { return A_.get_as_sparse(); }

    const Eigen::MatrixXd &GetDenseA() const { return A_.GetAsDense(); }

    const Eigen::VectorXd &b() const { return b_; }

    /// \brief Updates the coefficients of the cost.
    /// Note that the number of variables (columns of A) cannot change.
    /// \param new_A: New linear term.
    /// \param new_b: New constant term.
    void updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                            const Eigen::Ref<const Eigen::VectorXd> &new_b);

    /// \brief Overloads UpdateCoefficients but with a sparse A matrix.
    void updateCoefficients(const Eigen::SparseMatrix<double> &new_A, const Eigen::Ref<const Eigen::VectorXd> &new_b);

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    //  void evalImpl(const Eigen::Ref<const VectorX<symbolic::Symbol>>& x,
    //              VectorX<symbolic::Expression>* y) const override;

private:
    SparseAndDenseMatrix A_;
    Eigen::VectorXd b_;
};

/// \brief A cost of the form f(x) = 0.5x'Qx + b'x + c
class QuadraticCost : public Cost {
public:
    /// \brief Constructs a cost of the form f(x) = 0.5x'Qx + b'x + c.
    /// \param Q: Quadratic term.
    /// \param b: Linear term.
    /// \param c: (optional) Constant term.
    /// \param is_hessian_psd (optional) Indicates if the Hessian matrix Q is
    /// positive semidefinite (psd) or not. If set to true, then the user
    /// guarantees that Q is psd; if set to false, then the user guarantees that Q
    /// is not psd. If set to std::nullopt, then the constructor will check if Q is
    /// psd or not. The default is std::nullopt. To speed up the constructor, set
    /// is_hessian_psd to either true or false.
    template <typename DerivedQ, typename Derivedb>
    QuadraticCost(const Eigen::MatrixBase<DerivedQ> &Q, const Eigen::MatrixBase<Derivedb> &b, double c = 0.,
                  std::optional<bool> is_hessian_psd = std::nullopt)
        : Cost(Q.rows()), Q_((Q + Q.transpose()) / 2), b_(b), c_(c) {
        set_is_thread_safe(true);
        assert(Q_.rows() == Q_.cols());
        assert(Q_.cols() == b_.rows());
        if (is_hessian_psd.has_value()) {
            is_convex_ = is_hessian_psd.value();
        } else {
            is_convex_ = checkHessianPsd();
        }

        buildHessianNonZeroPattern();
    }

    ~QuadraticCost() override;

    /// Returns the symmetric matrix Q, as the Hessian of the cost.
    const Eigen::MatrixXd &Q() const { return Q_; }

    const Eigen::VectorXd &b() const { return b_; }

    double c() const { return c_; }

    /// \brief Returns true if this cost is convex. A quadratic cost if convex if and only
    /// if its Hessian matrix Q is positive semidefinite.
    bool isConvex() const { return is_convex_; }

    /// \brief Updates the quadratic and linear term of the constraint. The new
    /// matrices need to have the same dimension as before.
    /// \param new_Q: New quadratic term.
    /// \param new_b: New linear term.
    /// \param new_c (optional) New constant term.
    /// \param is_hessian_psd (optional) Indicates if the Hessian matrix Q is
    /// positive semidefinite (psd) or not. If set to true, then the user
    /// guarantees that Q is psd; if set to false, then the user guarantees that Q
    /// is not psd. If set to std::nullopt, then this function will check if Q is
    /// psd or not. The default is std::nullopt. To speed up the computation, set
    /// is_hessian_psd to either true or false.
    template <typename DerivedQ, typename DerivedB>
    void updateCoefficients(const Eigen::MatrixBase<DerivedQ> &new_Q, const Eigen::MatrixBase<DerivedB> &new_b,
                            double new_c = 0., std::optional<bool> is_hessian_psd = std::nullopt) {
        if (new_Q.rows() != new_Q.cols() || new_Q.rows() != new_b.rows() || new_b.cols() != 1) {
            throw std::runtime_error("New constraints have invalid dimensions");
        }

        if (new_b.rows() != b_.rows()) {
            throw std::runtime_error("Can't change the number of decision variables");
        }

        Q_ = (new_Q + new_Q.transpose()) / 2;
        b_ = new_b;
        c_ = new_c;
        if (is_hessian_psd.has_value()) {
            is_convex_ = is_hessian_psd.value();
        } else {
            is_convex_ = checkHessianPsd();
        }

        buildHessianNonZeroPattern();
    }

    /// \brief Updates both Q(i, j) and Q(j, i) to val
    /// \param is_hessian_psd: If this is `nullopt`, the new Hessian is checked (possibly expensively) for PSD-ness.  If
    /// this is set true/false, the cost's convexity is updated to that value without checking (it is the user's
    /// responsibility to make sure the flag is set correctly).
    /// \note If you have multiple entries in the Hessian matrix
    /// to update, and you don't specify is_hessian_psd, then it is much faster to call updateCoefficients(new_A, new_b)
    /// where new_A contains all the updated entries.
    void updateHessianEntry(int i, int j, double val, std::optional<bool> is_hessian_psd = std::nullopt);

    /// \brief Updates b(i)=val.
    void updateLinearCoefficientEntry(int i, double val);

    /// \brief Updates the constant term to `new_c`.
    void updateConstantTerm(double new_c);

    Eigen::MatrixXd evalGradient(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

    Option<std::vector<Eigen::MatrixXd>> evalHessian(const Eigen::Ref<const Eigen::VectorXd> &x) const override;

protected:
    template <typename DerivedX, typename U>
    void evalGeneric(const Eigen::MatrixBase<DerivedX> &x, VectorX<U> *y) const;

    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
    //            VectorX<symbolic::Expression>* y) const override;
    void buildHessianNonZeroPattern() override;

private:
    bool checkHessianPsd();

    Eigen::MatrixXd Q_;
    Eigen::VectorXd b_;
    double c_{};
    bool is_convex_{};
};

/**
 * Creates a cost term of the form (x-x_desired)'*Q*(x-x_desired).
 */
std::shared_ptr<QuadraticCost> makeQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                      const Eigen::Ref<const Eigen::VectorXd> &x_desired);

} // namespace vernon

#endif // VERNON_COST_H
