//
// Created by teh on 1/12/2025.
//

#include "trajectory.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

// template <typename T>
// Trajectory<T>::~Trajectory() = default;

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::Clone() const { return DoClone(); }

template <typename T> Eigen::MatrixX<T> Trajectory<T>::vector_values(const std::vector<T> &t) const {
    return vector_values(Eigen::Map<const Eigen::VectorX<T>>(t.data(), t.size()));
}

template <typename T>
Eigen::MatrixX<T> Trajectory<T>::vector_values(const Eigen::Ref<const Eigen::VectorX<T>> &t) const {
    if (cols() != 1 && rows() != 1) {
        throw std::runtime_error("This method only supports vector-valued trajectories.");
    }
    if (cols() == 1) {
        Eigen::MatrixX<T> values(rows(), t.size());
        for (int i = 0; i < static_cast<int>(t.size()); ++i) {
            values.col(i) = value(t[i]);
        }
        return values;
    }
    Eigen::MatrixX<T> values(t.size(), cols());
    for (int i = 0; i < static_cast<int>(t.size()); ++i) {
        values.row(i) = value(t[i]);
    }
    return values;
}

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::DoClone() const {
    std::ostringstream oss;
    oss << " implemented incorrectly: it failed to override " << __func__;
    throw std::logic_error(oss.str());
}

template <typename T> bool Trajectory<T>::has_derivative() const { return do_has_derivative(); }

template <typename T> bool Trajectory<T>::do_has_derivative() const { return false; }

template <typename T> Eigen::MatrixX<T> Trajectory<T>::EvalDerivative(const T &t, int derivative_order) const {
    assert(derivative_order >= 0);
    return DoEvalDerivative(t, derivative_order);
}

template <typename T> Eigen::MatrixX<T> Trajectory<T>::DoEvalDerivative(const T &t, int derivative_order) const {
    unused(t);
    unused(derivative_order);
    if (has_derivative()) {
        throw std::logic_error("Trajectory classes that promise derivatives via do_has_derivative() "
                               "must implement DoEvalDerivative().");
    } else {
        throw std::logic_error("You asked for derivatives from a class that does not support "
                               "derivatives.");
    }
}

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::MakeDerivative(int derivative_order) const {
    assert(derivative_order >= 0);
    return DoMakeDerivative(derivative_order);
}

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::DoMakeDerivative(int derivative_order) const {
    unused(derivative_order);
    if (has_derivative()) {
        throw std::logic_error("Trajectory classes that promise derivatives via do_has_derivative() "
                               "must implement DoMakeDerivative().");
    } else {
        throw std::logic_error("You asked for derivatives from a class that does not support "
                               "derivatives.");
    }
}

template <typename T> Eigen::Index Trajectory<T>::do_rows() const {
    std::ostringstream oss;
    oss << " implemented incorrectly: it failed to override " << __func__;
    throw std::logic_error(oss.str());
}

template <typename T> Eigen::Index Trajectory<T>::do_cols() const {
    std::ostringstream oss;
    oss << " implemented incorrectly: it failed to override " << __func__;
    throw std::logic_error(oss.str());
}

template <typename T> T Trajectory<T>::do_start_time() const {
    std::ostringstream oss;
    oss << " implemented incorrectly: it failed to override " << __func__;
    throw std::logic_error(oss.str());
}

template <typename T> T Trajectory<T>::do_end_time() const {
    std::ostringstream oss;
    oss << " implemented incorrectly: it failed to override " << __func__;
    throw std::logic_error(oss.str());
}

template <typename... Args> void unused(const Args &...) {}

template class Trajectory<double>;
