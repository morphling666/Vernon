#ifndef VERNON_COST_H
#define VERNON_COST_H

#pragma once

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "math/solvers/evaluator_base.h"
#include "utils/format.hpp"

namespace vernon {

/// A scalar objective term.
class Cost : public EvaluatorBase {
protected:
    explicit Cost(int num_vars, std::string description = "") : EvaluatorBase(1, num_vars, std::move(description)) {}
};

/// a'x + b.
class LinearCost : public Cost {
public:
    explicit LinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b = 0.)
        : Cost(static_cast<int>(a.rows())), a_(a), b_(b) {}

    ~LinearCost() override;

    const Eigen::VectorXd &a() const { return a_; }
    double b() const { return b_; }

    /// The number of variables (size of a) cannot change.
    void updateCoefficients(const Eigen::Ref<const Eigen::VectorXd> &new_a, double new_b = 0.);
    void updateCoefficientEntry(int i, double val);
    void updateConstantTerm(double new_b) { b_ = new_b; }

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

private:
    Eigen::VectorXd a_;
    double b_{};
};

/// ‖Ax + b‖₁. Non-differentiable wherever an entry of Ax + b is zero.
class L1NormCost : public Cost {
public:
    L1NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b);

    ~L1NormCost() override;

    const Eigen::MatrixXd &A() const { return A_; }
    const Eigen::VectorXd &b() const { return b_; }

    /// The number of variables (columns of A) cannot change.
    void updateCoefficients(const Eigen::Ref<const Eigen::MatrixXd> &new_A,
                            const Eigen::Ref<const Eigen::VectorXd> &new_b);

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

private:
    Eigen::MatrixXd A_;
    Eigen::VectorXd b_;
};

/// ‖Ax + b‖₂ with a sparse A. At Ax + b ≈ 0 the gradient is replaced by a bounded subgradient.
class L2NormCost : public Cost {
public:
    L2NormCost(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &b);
    L2NormCost(Eigen::SparseMatrix<double> A, const Eigen::Ref<const Eigen::VectorXd> &b);

    ~L2NormCost() override;

    const Eigen::SparseMatrix<double> &A() const { return A_; }
    const Eigen::VectorXd &b() const { return b_; }

    /// The number of variables (columns of A) cannot change.
    void updateCoefficients(Eigen::SparseMatrix<double> new_A, const Eigen::Ref<const Eigen::VectorXd> &new_b);

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

private:
    Eigen::SparseMatrix<double> A_;
    Eigen::VectorXd b_;
};

/// 0.5 x'Qx + b'x + c. Q is stored symmetrized.
class QuadraticCost : public Cost {
public:
    /// `is_hessian_psd` asserts (without checking) whether Q is positive semidefinite; std::nullopt checks it with
    /// an LDLT factorization.
    template <typename DerivedQ, typename Derivedb>
    QuadraticCost(const Eigen::MatrixBase<DerivedQ> &Q, const Eigen::MatrixBase<Derivedb> &b, double c = 0.,
                  std::optional<bool> is_hessian_psd = std::nullopt)
        : Cost(static_cast<int>(Q.rows())), Q_((Q + Q.transpose()) / 2), b_(b), c_(c) {
        VERNON_EXPECT(Q_.rows() == Q_.cols() && Q_.cols() == b_.rows(),
                      "QuadraticCost expects a square Q matching b, got {}x{} and {}.", Q_.rows(), Q_.cols(),
                      b_.rows());
        is_convex_ = is_hessian_psd ? *is_hessian_psd : checkHessianPsd();
    }

    ~QuadraticCost() override;

    const Eigen::MatrixXd &Q() const { return Q_; }
    const Eigen::VectorXd &b() const { return b_; }
    double c() const { return c_; }

    /// Convex if and only if Q is positive semidefinite.
    bool isConvex() const { return is_convex_; }

    /// Replaces Q, b and c; the number of variables cannot change. See the constructor for `is_hessian_psd`.
    template <typename DerivedQ, typename DerivedB>
    void updateCoefficients(const Eigen::MatrixBase<DerivedQ> &new_Q, const Eigen::MatrixBase<DerivedB> &new_b,
                            double new_c = 0., std::optional<bool> is_hessian_psd = std::nullopt) {
        VERNON_EXPECT(new_Q.rows() == b_.rows() && new_Q.cols() == b_.rows() && new_b.rows() == b_.rows() &&
                          new_b.cols() == 1,
                      "QuadraticCost cannot change its {} variables.", b_.rows());
        Q_ = (new_Q + new_Q.transpose()) / 2;
        b_ = new_b;
        c_ = new_c;
        is_convex_ = is_hessian_psd ? *is_hessian_psd : checkHessianPsd();
    }

    /// Sets Q(i, j) and Q(j, i). Prefer updateCoefficients() for several entries when convexity must be rechecked.
    void updateHessianEntry(int i, int j, double val, std::optional<bool> is_hessian_psd = std::nullopt);
    void updateLinearCoefficientEntry(int i, double val);
    void updateConstantTerm(double new_c) { c_ = new_c; }

protected:
    void evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;
    void evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

private:
    [[nodiscard]] bool checkHessianPsd() const;

    Eigen::MatrixXd Q_;
    Eigen::VectorXd b_;
    double c_{};
    bool is_convex_{};
};

/// (x - x_desired)' Q (x - x_desired).
std::shared_ptr<QuadraticCost> makeQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                      const Eigen::Ref<const Eigen::VectorXd> &x_desired);

} // namespace vernon

#endif // VERNON_COST_H
