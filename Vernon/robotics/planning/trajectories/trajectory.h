//
// Created by teh on 1/12/2025.
//

#ifndef VERNON_TRAJECTORY_H
#define VERNON_TRAJECTORY_H

#pragma once

#include <limits>
#include <memory>
#include <random>
#include <vector>

#include "math/eigen_type.h"
#include <Eigen/Core>

namespace vernon {

/**
 * A Trajectory represents a time-varying matrix, indexed by a single scalar
 * time.
 *
 * @tparam_default_scalar
 */
template <typename T> class Trajectory {
public:
    // virtual ~Trajectory();

    /**
     * @return A deep copy of this Trajectory.
     */
    std::unique_ptr<Trajectory<T>> clone() const;

    /**
     * Evaluates the trajectory at the given time \p t.
     * @param t The time at which to evaluate the trajectory.
     * @return The matrix of evaluated values.
     */
    Eigen::MatrixX<T> value(const T &t) const { return do_value(t); }

    /**
     * If cols()==1, then evaluates the trajectory at each time @p t, and returns
     * the results as a Matrix with the ith column corresponding to the ith time.
     * Otherwise, if rows()==1, then evaluates the trajectory at each time @p t,
     * and returns the results as a Matrix with the ith row corresponding to
     * the ith time.
     * @throws std::exception if both cols and rows are not equal to 1.
     */
    Eigen::MatrixX<T> vector_values(const std::vector<T> &t) const;

    /**
     * If cols()==1, then evaluates the trajectory at each time @p t, and returns
     * the results as a Matrix with the ith column corresponding to the ith time.
     * Otherwise, if rows()==1, then evaluates the trajectory at each time @p t,
     * and returns the results as a Matrix with the ith row corresponding to
     * the ith time.
     * @throws std::exception if both cols and rows are not equal to 1.
     */
    Eigen::MatrixX<T> vector_values(const Eigen::Ref<const Eigen::VectorX<T>> &t) const;

    /**
     * Returns true iff the Trajectory provides and implementation for
     * EvalDerivative() and MakeDerivative().  The derivative need not be
     * continuous, but should return a result for all t for which value(t) returns
     * a result.
     */
    bool has_derivative() const;

    /**
     * Evaluates the derivative of `this` at the given time @p t.
     * Returns the nth derivative, where `n` is the value of @p derivative_order.
     *
     * @throws std::exception if derivative_order is negative.
     */
    Eigen::MatrixX<T> evalDerivative(const T &t, int derivative_order = 1) const;

    /**
     * Takes the derivative of this Trajectory.
     * @param derivative_order The number of times to take the derivative before
     * returning.
     * @return The nth derivative of this object.
     * @throws std::exception if derivative_order is negative.
     */
    std::unique_ptr<Trajectory<T>> makeDerivative(int derivative_order = 1) const;

    /**
     * @return The number of rows in the matrix returned by value().
     */
    Eigen::Index rows() const { return do_rows(); }

    /**
     * @return The number of columns in the matrix returned by value().
     */
    Eigen::Index cols() const { return do_cols(); }

    T start_time() const { return do_start_time(); }

    T end_time() const { return do_end_time(); }

protected:
    // Final subclasses are allowed to make copy/move/assign public.
    Trajectory() = default;

    std::unique_ptr<Trajectory<T>> cloneImpl() const;

    MatrixX<T> do_value(const T &t) const {
        std::ostringstream oss;
        oss << " implemented incorrectly: it failed to override " << __func__;
        throw std::logic_error(oss.str());
    }

    bool do_has_derivative() const;

    Eigen::MatrixX<T> evalDerivativeImpl(const T &t, int derivative_order) const;

    std::unique_ptr<Trajectory<T>> makeDerivativeImpl(int derivative_order) const;

    Eigen::Index do_rows() const;

    Eigen::Index do_cols() const;

    T do_start_time() const;

    T do_end_time() const;
};

} // namespace vernon

#endif // VERNON_TRAJECTORY_H
