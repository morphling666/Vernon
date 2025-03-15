//
// Created by teh on 1/12/2025.
//

#include "trajectory.h"
#include "utils/common.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vernon {

// template <typename T>
// Trajectory<T>::~Trajectory() = default;

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::clone() const { return cloneImpl(); }

template <typename T> Eigen::MatrixX<T> Trajectory<T>::vector_values(const std::vector<T> &t) const {
    return vector_values(Eigen::Map<const Eigen::VectorX<T>>(t.data(), t.size()));
}

template <typename T>
Eigen::MatrixX<T> Trajectory<T>::vector_values(const Eigen::Ref<const Eigen::VectorX<T>> &t) const {
    VERNON_EXPECT((cols() == 1 || rows() == 1), "This method only supports vector-valued trajectories.");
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

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::cloneImpl() const {
    VERNON_PANIC("Implemented incorrectly: it failed to override ");
    return std::unique_ptr<Trajectory<T>>();
}

template <typename T> bool Trajectory<T>::has_derivative() const { return do_has_derivative(); }

template <typename T> bool Trajectory<T>::do_has_derivative() const { return false; }

template <typename T> Eigen::MatrixX<T> Trajectory<T>::evalDerivative(const T &t, int derivative_order) const {
    assert(derivative_order >= 0);
    return evalDerivativeImpl(t, derivative_order);
}

template <typename T> Eigen::MatrixX<T> Trajectory<T>::evalDerivativeImpl(const T &t, int derivative_order) const {
    if (has_derivative()) {
        VERNON_PANIC("Trajectory classes that promise derivatives via do_has_derivative() "
                     "must implement evalDerivativeImpl().");
    } else {
        VERNON_PANIC("You asked for derivatives from a class that does not support "
                     "derivatives.");
    }
    return Eigen::MatrixX<T>();
}

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::makeDerivative(int derivative_order) const {
    assert(derivative_order >= 0);
    return makeDerivativeImpl(derivative_order);
}

template <typename T> std::unique_ptr<Trajectory<T>> Trajectory<T>::makeDerivativeImpl(int derivative_order) const {
    if (has_derivative()) {
        VERNON_PANIC("Trajectory classes that promise derivatives via do_has_derivative() "
                     "must implement makeDerivativeImpl().");
    } else {
        VERNON_PANIC("You asked for derivatives from a class that does not support "
                     "derivatives.");
    }
    return std::unique_ptr<Trajectory<T>>();
}

template <typename T> Eigen::Index Trajectory<T>::do_rows() const {
    VERNON_PANIC("Implemented incorrectly: it failed to override ");
    return 0;
}

template <typename T> Eigen::Index Trajectory<T>::do_cols() const {
    VERNON_PANIC("Implemented incorrectly: it failed to override ");
    return 0;
}

template <typename T> T Trajectory<T>::do_start_time() const {
    VERNON_PANIC("Implemented incorrectly: it failed to override ");
    return 0;
}

template <typename T> T Trajectory<T>::do_end_time() const {
    VERNON_PANIC("Implemented incorrectly: it failed to override ");
    return 0;
}

} // namespace vernon

template class vernon::Trajectory<double>;
