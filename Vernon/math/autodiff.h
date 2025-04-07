//
// Created by teh on 11/18/2024.
//

#ifndef VERNON_AUTODIFF_H
#define VERNON_AUTODIFF_H

#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <tuple>
#include <utility>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <unsupported/Eigen/AutoDiff>

#include "eigen_type.h"

namespace vernon {

/// A column vector templated on the number of rows.
template <typename Scalar, int Rows> using Vector = Eigen::Matrix<Scalar, Rows, 1>;

using AutoDiffXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;

/// An autodiff variable with `num_vars` partials.
template <int num_vars> using AutoDiffd = Eigen::AutoDiffScalar<Eigen::Matrix<double, num_vars, 1>>;

/// A vector of `rows` autodiff variables, each with `num_vars` partials.
template <int num_vars, int rows> using AutoDiffVecd = Eigen::Matrix<AutoDiffd<num_vars>, rows, 1>;

/// A dynamic-sized vector of autodiff variables, each with a dynamic-sized
/// vector of partials.
using AutoDiffVecXd = AutoDiffVecd<Eigen::Dynamic, Eigen::Dynamic>;

/// A matrix with the same compile-time sizes and storage order as Derived, but
/// with a different scalar type and its default alignment (Eigen::AutoAlign).
template <typename Scalar, typename Derived>
using MatrixLikewise = Eigen::Matrix<Scalar, Derived::RowsAtCompileTime, Derived::ColsAtCompileTime,
                                     Derived::IsRowMajor ? Eigen::RowMajor : Eigen::ColMajor,
                                     Derived::MaxRowsAtCompileTime, Derived::MaxColsAtCompileTime>;

/** The appropriate AutoDiffScalar matrix type given the value type and the
number of derivatives at compile time. */
template <typename Derived, int nq>
using AutoDiffMatrixType = MatrixLikewise<Eigen::AutoDiffScalar<Vector<typename Derived::Scalar, nq>>, Derived>;

/** Initializes a single AutoDiff matrix given the corresponding value matrix.

Sets the values of `auto_diff_matrix` (after resizing if necessary) to be equal
to `value`, and for each element i of `auto_diff_matrix`, resizes the
derivatives vector to `num_derivatives` and sets derivative number
`deriv_num_start` + i to one (all other elements of the derivative vector set
to zero).

When `value` and `auto_diff_matrix` are matrices (rather than just vectors)
note in particular that the derivative numbers count up using the _storage
order_ of `value(i)` and `autodiff_matrix(i)` and so the ColMajor vs RowMajor
storage order of the two must match.

@param[in] value a 'regular' matrix of values
@param[in] num_derivatives (Optional) size of the derivatives vector
    @default total size of the value matrix
@param[in] deriv_num_start (Optional) starting index into derivative vector
    (i.e. element deriv_num_start in derivative vector corresponds to
    value(0, 0)).
    @default 0
@param[out] auto_diff_matrix AutoDiff matrix set as described above

@exclude_from_pydrake_mkdoc{Not bound in pydrake.} */
template <typename Derived, typename DerivedAutoDiff>
void initializeAutoDiff(const Eigen::MatrixBase<Derived> &value, std::optional<int> num_derivatives,
                        std::optional<int> deriv_num_start, Eigen::MatrixBase<DerivedAutoDiff> *auto_diff_matrix) {
    // Any fixed-size dimension of auto_diff_matrix must match the
    // corresponding fixed-size dimension of value. Any dynamic-size
    // dimension must be dynamic in both matrices.
    static_assert(static_cast<int>(Derived::RowsAtCompileTime) == static_cast<int>(DerivedAutoDiff::RowsAtCompileTime),
                  "auto diff matrix has wrong number of rows at compile time");
    static_assert(static_cast<int>(Derived::ColsAtCompileTime) == static_cast<int>(DerivedAutoDiff::ColsAtCompileTime),
                  "auto diff matrix has wrong number of columns at compile time");
    static_assert(static_cast<int>(Derived::IsRowMajor) == static_cast<int>(DerivedAutoDiff::IsRowMajor),
                  "auto diff matrix has wrong storage order at compile time");

    // DRAKE_DEMAND(auto_diff_matrix != nullptr);
    if (!num_derivatives.has_value())
        num_derivatives = value.size();

    using ADScalar = typename DerivedAutoDiff::Scalar;
    auto_diff_matrix->resize(value.rows(), value.cols());
    int deriv_num = deriv_num_start.value_or(0);
    for (int i = 0; i < value.size(); ++i) {
        (*auto_diff_matrix)(i) = ADScalar(value(i), *num_derivatives, deriv_num++);
    }
}

/** Alternate signature provides default values for the number of derivatives
(dynamic, determined at run time) and the starting index (0). */
template <typename Derived, typename DerivedAutoDiff>
void initializeAutoDiff(const Eigen::MatrixBase<Derived> &value, Eigen::MatrixBase<DerivedAutoDiff> *auto_diff_matrix) {
    initializeAutoDiff(value, {}, {}, auto_diff_matrix);
}

/** Initializes a single AutoDiff matrix given the corresponding value matrix.

Creates an AutoDiff matrix that matches `value` in size with derivative
of compile time size `nq` and runtime size `num_derivatives`. Sets its values to
be equal to `value`, and for each element i of `auto_diff_matrix`, sets
derivative number `deriv_num_start` + i to one (all other derivatives set to
zero).

When `value` is a matrix (rather than just a vector) note in particular that
the return value will use the same storage order (ColMajor vs RowMajor) and
that the derivative numbers count up using the _storage order_ of `value(i)`.

@param[in] value 'regular' matrix of values
@param[in] num_derivatives (Optional) size of the derivatives vector
    @default total size of the value matrix
@param[in] deriv_num_start (Optional) starting index into derivative vector
    (i.e. element deriv_num_start in derivative vector corresponds to
    matrix(0, 0)).
    @default 0
@retval auto_diff_matrix The result as described above. */
template <int nq = Eigen::Dynamic, typename Derived>
AutoDiffMatrixType<Derived, nq> initializeAutoDiff(const Eigen::MatrixBase<Derived> &value,
                                                   std::optional<int> num_derivatives = {},
                                                   std::optional<int> deriv_num_start = {}) {
    AutoDiffMatrixType<Derived, nq> auto_diff_matrix(value.rows(), value.cols());
    initializeAutoDiff(value, num_derivatives.value_or(value.size()), deriv_num_start.value_or(0), &auto_diff_matrix);
    return auto_diff_matrix;
}

// helper function: convert std::array to std::tuple
template <typename T, size_t... I>
auto array_to_tuple_impl(const std::array<T, sizeof...(I)> &arr, std::index_sequence<I...>) {
    return std::make_tuple(arr[I]...);
}

template <size_t N, typename T> auto array_to_tuple(const std::array<T, N> &arr) {
    return array_to_tuple_impl(arr, std::make_index_sequence<N>{});
}

/// \brief helper class to calculate jacobian
class ForwardDiff {
public:
    /// \brief at least has one input
    template <typename Func, typename... Args>
    static std::array<Eigen::MatrixXd, sizeof...(Args)> jacobian(Func &&f, const Args &...inputs) {
        constexpr int inputs_num = sizeof...(Args);
        std::array<Eigen::MatrixXd, inputs_num> jacobians;
        if constexpr (!inputs_num) {
            return jacobians;
        }
        int total_var_num = 0;
        int index = 0;
        std::array<int, inputs_num> offsets;
        std::array<int, inputs_num> input_size;
        auto fetch_info = [&total_var_num, &offsets, &input_size, &index](const Eigen::VectorXd &input) {
            offsets[index] = total_var_num;
            input_size[index] = input.size();
            total_var_num += input.size();
            ++index;
        };
        (fetch_info(inputs), ...);
        index = 0;
        std::array<AutoDiffVecXd, inputs_num> autodiff_inputs;
        auto autodiff_init = [&total_var_num, &autodiff_inputs, &offsets, &index](const Eigen::VectorXd &input) {
            autodiff_inputs[index].resize(input.size());
            for (int i = 0; i < input.size(); ++i) {
                autodiff_inputs[index](i).value() = input(i);
                autodiff_inputs[index](i).derivatives() = Eigen::VectorXd::Zero(total_var_num);
                autodiff_inputs[index](i).derivatives()(i + offsets[index]) = 1;
            }
            ++index;
        };
        (autodiff_init(inputs), ...);
        AutoDiffVecXd result = std::apply(f, array_to_tuple(autodiff_inputs));
        for (int i = 0; i < inputs_num; ++i) {
            int size = input_size[i];
            jacobians[i].resize(result.size(), size);
            for (int j = 0; j < result.size(); ++j) {
                jacobians[i].row(j) = result(j).derivatives().segment(offsets[i], size).transpose();
            }
        }
        return jacobians;
    }
};

} // namespace vernon

namespace std {

// 重载 sin 函数
inline vernon::AutoDiffXd sin(const vernon::AutoDiffXd &x) {
    vernon::AutoDiffXd result;
    result.value() = std::sin(x.value());
    result.derivatives() = std::cos(x.value()) * x.derivatives();
    return result;
}

// 重载 cos 函数
inline vernon::AutoDiffXd cos(const vernon::AutoDiffXd &x) {
    vernon::AutoDiffXd result;
    result.value() = std::cos(x.value());
    result.derivatives() = -std::sin(x.value()) * x.derivatives();
    return result;
}

// 重载 pow 函数（指数为普通数值）
template <typename Exponent> inline vernon::AutoDiffXd pow(const vernon::AutoDiffXd &x, Exponent exponent) {
    vernon::AutoDiffXd result;
    result.value() = std::pow(x.value(), exponent);
    result.derivatives() = exponent * std::pow(x.value(), exponent - 1) * x.derivatives();
    return result;
}

// 重载 pow 函数（指数为 AutoDiffScalar）
inline vernon::AutoDiffXd pow(const vernon::AutoDiffXd &x, const vernon::AutoDiffXd &exponent) {
    vernon::AutoDiffXd result;
    result.value() = std::pow(x.value(), exponent.value());
    result.derivatives() = result.value() * (exponent.derivatives() * std::log(x.value()) +
                                             exponent.value() * x.derivatives() / x.value());
    return result;
}

// 重载 pow 函数（指数为 AutoDiffScalar）
inline vernon::AutoDiffXd exp(const vernon::AutoDiffXd &x) {
    vernon::AutoDiffXd result;
    result.value() = std::exp(x.value());
    result.derivatives() = x.derivatives() * result.value();
    return result;
}

// 重载 min 函数（指数为 AutoDiffScalar）
inline vernon::AutoDiffXd min(const vernon::AutoDiffXd &a, const vernon::AutoDiffXd &b) {
    if (a.value() < b.value()) {
        return a;
    } else if (b.value() < a.value()) {
        return b;
    }
    return b;
}

// 重载 max 函数（指数为 AutoDiffScalar）
inline vernon::AutoDiffXd max(const vernon::AutoDiffXd &a, const vernon::AutoDiffXd &b) {
    if (a.value() > b.value()) {
        return a;
    } else if (b.value() > a.value()) {
        return b;
    }
    return b;
}

} // namespace std

#endif // VERNON_AUTODIFF_H
