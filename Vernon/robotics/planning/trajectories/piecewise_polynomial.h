//
// Created by teh on 1/5/2025.
//

#ifndef VERNON_PIECEWISE_POLYNOMIAL_H
#define VERNON_PIECEWISE_POLYNOMIAL_H

#pragma once

#include <limits>
#include <memory>
#include <tuple>
#include <vector>

#include <Eigen/Core>

#include "piecewise_trajectory.h"
#include "polynomial.h"
#include "trajectory.h"

namespace vernon {

template <typename T> class PiecewisePolynomial final : public PiecewiseTrajectory<T> {
public:
    /**
     * Constructs an empty piecewise polynomial.
     */
    PiecewisePolynomial() = default;

    typedef Eigen::MatrixX<Polynomial<T>> PolynomialMatrix;

    /**
     * Single segment, constant value constructor over the interval [-∞, ∞].
     * The constructed %PiecewisePolynomial will return `constant_value` at
     * every evaluated point (i.e., `value(t) = constant_value` ∀t ∈ [-∞, ∞]).
     */
    template <typename Derived>
    explicit PiecewisePolynomial(const Eigen::MatrixBase<Derived> &constant_value)
        : PiecewiseTrajectory<T>(
              std::vector<T>({-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()})) {
        polynomials_.push_back(constant_value.template cast<Polynomial<T>>());
    }

    /**
     * Constructs a %PiecewisePolynomial using matrix-output Polynomials defined
     * over each segment.
     *
     * @pre `polynomials.size() == breaks.size() - 1`
     */
    PiecewisePolynomial(const std::vector<PolynomialMatrix> &polynomials_matrix, const std::vector<T> &breaks);

    /**
     * Constructs a %PiecewisePolynomial using scalar-output Polynomials defined
     * over each segment.
     *
     * @pre `polynomials.size() == breaks.size() - 1`
     */
    PiecewisePolynomial(const std::vector<Polynomial<T>> &polynomials, const std::vector<T> &breaks);

    //~PiecewisePolynomial() final;

    /**
     * Constructs a piecewise linear %PiecewisePolynomial using matrix samples.
     *
     * @throws std::exception under the conditions specified under
     *         @ref coefficient_construction_methods.
     */
    static PiecewisePolynomial<T> firstOrderHold(const std::vector<T> &breaks,
                                                 const std::vector<Eigen::MatrixX<T>> &samples);

    /**
     * Returns a %PiecewisePolynomial where each segment is the specified
     * derivative of the corresponding segment in `this`. Any rules or limitations
     * of Polynomial::derivative() also apply to this function.
     *
     * Derivatives evaluated at non-differentiable points return the value at the
     * left hand side of the interval.
     * @param derivative_order The order of the derivative, namely, if
     *        `derivative_order` = n, the n'th derivative of the polynomial will
     *        be returned.
     * @warning In the event of discontinuous derivatives evaluated at breaks,
     *          it is not defined which polynomial (i.e., to the left or right
     *          of the break) will be the one that is evaluated at the break.
     */
    PiecewisePolynomial<T> derivative(int derivative_order = 1) const;

    /**
     * Returns the row count of the output matrices.
     * @throws std::exception if empty().
     */
    Eigen::Index rows() const { return do_rows(); }

    /**
     * Returns the column count of the output matrices.
     * @throws std::exception if empty().
     */
    Eigen::Index cols() const { return do_cols(); }

    /**
     * Evaluates the %PiecewisePolynomial at the given time t.
     *
     * @param t The time at which to evaluate the %PiecewisePolynomial.
     * @return The matrix of evaluated values.
     * @pre If T == symbolic::Expression, `t.is_constant()` must be true.
     *
     * @warning If t does not lie in the range that the polynomial is defined
     *          over, the polynomial will silently be evaluated at the closest
     *          point to t. For example, `value(-1)` will return `value(0)` for a
     *          polynomial defined over [0, 1].
     * @warning See warning in the @ref polynomial_warning "constructor overview"
     *          above.
     */
    MatrixX<T> value(const T &t) const { return do_value(t); }

private:
    // Trajectory overrides.
    std::unique_ptr<Trajectory<T>> cloneImpl() const;

    MatrixX<T> do_value(const T &t) const {
        const int derivative_order = 0;
        return evalDerivativeImpl(t, derivative_order);
    }
    // Evaluates the %PiecwisePolynomial derivative at the given time @p t.
    // Returns the nth derivative, where `n` is the value of @p derivative_order.
    //
    // @warning This method comes with the same caveats as value(). See value()
    // @pre derivative_order must be non-negative.
    MatrixX<T> evalDerivativeImpl(const T &t, int derivative_order) const;
    std::unique_ptr<Trajectory<T>> makeDerivativeImpl(int derivative_order) const {
        return derivative(derivative_order).clone();
    }
    bool do_has_derivative() const { return true; }
    Eigen::Index do_rows() const;
    Eigen::Index do_cols() const;

    T evaluateSegmentAbsoluteTime(int segment_index, const T &t, Eigen::Index row, Eigen::Index col,
                                  int derivative_order = 0) const;

    // a PolynomialMatrix for each piece (segment).
    std::vector<PolynomialMatrix> polynomials_;
};

// Makes a piecewise linear polynomial.
template <typename T>
PiecewisePolynomial<T> PiecewisePolynomial<T>::firstOrderHold(const std::vector<T> &breaks,
                                                              const std::vector<Eigen::MatrixX<T>> &samples) {

    std::vector<PolynomialMatrix> polys;
    polys.reserve(breaks.size() - 1);
    // For each of the breaks, creates a PolynomialMatrix which can contain joint
    // positions.
    for (int i = 0; i < static_cast<int>(breaks.size()) - 1; ++i) {
        PolynomialMatrix poly_matrix(samples[0].rows(), samples[0].cols());

        for (int j = 0; j < samples[i].rows(); ++j) {
            for (int k = 0; k < samples[i].cols(); ++k) {
                poly_matrix(j, k) = Polynomial<T>(Eigen::Matrix<T, 2, 1>(
                    samples[i](j, k), (samples[i + 1](j, k) - samples[i](j, k)) / (breaks[i + 1] - breaks[i])));
            }
        }
        polys.push_back(poly_matrix);
    }
    return PiecewisePolynomial<T>(polys, breaks);
}

} // namespace vernon

#endif // VERNON_PIECEWISE_POLYNOMIAL_H
