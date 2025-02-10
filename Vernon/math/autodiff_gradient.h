//
// Created by teh on 11/17/2024.
//

#ifndef VERNON_AUTODIFF_GRADIENT_H
#define VERNON_AUTODIFF_GRADIENT_H

#pragma once

#include <algorithm>
#include <optional>

#include <Eigen/Core>

#include "autodiff.h"

// using AutoDiffScalarXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;

/** Extracts the `derivatives()` portion from a matrix of AutoDiffScalar
entries. (Each entry contains a value and derivatives.)

@param auto_diff_matrix An object whose Eigen type represents a matrix of
    AutoDiffScalar entries.
@param num_derivatives (Optional) The number of derivatives to return in case
    the input matrix has none, which we interpret as `num_derivatives` zeroes.
    If `num_derivatives` is supplied and the input matrix has derivatives, the
    sizes must match.
@retval gradient_matrix An Eigen::Matrix with number of rows equal to the
    total size (rows x cols) of the input matrix and number of columns equal
    to the number of derivatives. Each output row corresponds to one entry of
    the input matrix, using the input matrix storage order. For example, in
    the typical case of a ColMajor `auto_diff_matrix`, we have
    `auto_diff_matrix(r, c).derivatives() ==
    gradient_matrix.row(r + c * auto_diff_matrix.rows())`.

@tparam Derived An Eigen type representing a matrix with AutoDiffScalar
    entries. The type will be inferred from the type of the `auto_diff_matrix`
    parameter at the call site.

@throws std::exception if the input matrix has elements with inconsistent,
    non-zero numbers of derivatives.
@throws std::exception if `num_derivatives` is specified but the input matrix
    has a different, non-zero number of derivatives.*/
template <typename Derived>
Eigen::Matrix<typename Derived::Scalar::Scalar, Derived::SizeAtCompileTime, Eigen::Dynamic>
ExtractGradient(const Eigen::MatrixBase<Derived> &auto_diff_matrix, std::optional<int> num_derivatives = {}) {
    // Entries in an AutoDiff matrix must all have the same number of derivatives,
    // or 0-length derivatives in which case they are interpreted as all-zero.
    int num_derivatives_from_matrix = 0;
    for (int i = 0; i < auto_diff_matrix.size(); ++i) {
        const int entry_num_derivs = static_cast<int>(auto_diff_matrix(i).derivatives().size());
        if (entry_num_derivs == 0)
            continue; // Always OK.
        if (num_derivatives_from_matrix != 0 && entry_num_derivs != num_derivatives_from_matrix) {
            throw std::logic_error("ExtractGradient(): Input matrix has elements with inconsistent, "
                                   "non-zero numbers of derivatives (" +
                                   std::to_string(num_derivatives_from_matrix) + " and " +
                                   std::to_string(entry_num_derivs) + ").");
        }
        num_derivatives_from_matrix = entry_num_derivs;
    }

    if (!num_derivatives.has_value()) {
        num_derivatives = num_derivatives_from_matrix;
    } else if (num_derivatives_from_matrix != 0 && num_derivatives_from_matrix != *num_derivatives) {
        throw std::logic_error(
            "ExtractGradient(): Input matrix has " + std::to_string(num_derivatives_from_matrix) +
            " derivatives, but num_derivatives was specified as " + std::to_string(*num_derivatives) +
            ". Either the input matrix should have zero derivatives, or the number should match num_derivatives.");
    }

    Eigen::Matrix<typename Derived::Scalar::Scalar, Derived::SizeAtCompileTime, Eigen::Dynamic> gradient(
        auto_diff_matrix.size(), *num_derivatives);
    if (gradient.size() == 0) {
        return gradient;
    }
    for (int i = 0; i < auto_diff_matrix.size(); ++i) {
        auto gradient_row = gradient.row(i).transpose();
        if (auto_diff_matrix(i).derivatives().size() == 0) {
            gradient_row.setZero();
        } else {
            gradient_row = auto_diff_matrix(i).derivatives();
        }
    }
    return gradient;
}

/** Initializes an AutoDiff matrix given a matrix of values and a gradient
matrix.

@param[in] value The value matrix. Will be accessed with a single index.
@param[in] gradient The gradient matrix. The number of rows must match the
    total size (nrow x ncol) of the value matrix. Derivatives of value(j) should
    be stored in row j of the gradient matrix.
@param[out] auto_diff_matrix The matrix of AutoDiffScalars. Will be resized as
    needed to have the same dimensions as the value matrix. Must have the same
    storage order as `value`. */
template <typename DerivedValue, typename DerivedGradient, typename DerivedAutoDiff>
void InitializeAutoDiff(const Eigen::MatrixBase<DerivedValue> &value,
                        const Eigen::MatrixBase<DerivedGradient> &gradient,
                        Eigen::MatrixBase<DerivedAutoDiff> *auto_diff_matrix) {
    // Any fixed-size dimensions of the parameters must be consistent in
    // corresponding dimensions. Any dynamic-size dimensions must be dynamic
    // in any corresponding dimensions.
    static_assert(static_cast<int>(DerivedValue::SizeAtCompileTime) ==
                      static_cast<int>(DerivedGradient::RowsAtCompileTime),
                  "gradient has wrong number of rows at compile time");
    using ExpectedAutoDiffType = AutoDiffMatrixType<DerivedValue, DerivedGradient::ColsAtCompileTime>;
    static_assert(static_cast<int>(ExpectedAutoDiffType::RowsAtCompileTime) ==
                      static_cast<int>(DerivedAutoDiff::RowsAtCompileTime),
                  "auto diff matrix has wrong number of rows at compile time");
    static_assert(static_cast<int>(ExpectedAutoDiffType::ColsAtCompileTime) ==
                      static_cast<int>(DerivedAutoDiff::ColsAtCompileTime),
                  "auto diff matrix has wrong number of columns at compile time");
    static_assert(static_cast<int>(DerivedAutoDiff::IsRowMajor) == static_cast<int>(DerivedValue::IsRowMajor),
                  "auto diff matrix has wrong storage order at compile time");

    // Verify that the Scalar types of the Value matrix and AutoDiff result
    // are the same.
    static_assert(std::is_same_v<typename DerivedAutoDiff::Scalar, typename ExpectedAutoDiffType::Scalar>,
                  "wrong auto diff scalar type");

    // DRAKE_DEMAND(auto_diff_matrix != nullptr);
    // DRAKE_DEMAND(value.size() == gradient.rows() &&
    //             "gradient has wrong number of rows at runtime");

    // Can't resize() a MatrixBase -- downcast to the actual type.
    DerivedAutoDiff &auto_diff = auto_diff_matrix->derived();
    auto_diff.resize(value.rows(), value.cols());
    for (Eigen::Index row = 0; row < auto_diff.size(); ++row) {
        auto_diff(row) = {value(row), gradient.row(row).transpose()};
    }
}

/** Returns an AutoDiff matrix given a matrix of values and a gradient
matrix.

@param[in] value The value matrix. Will be accessed with a single index.
@param[in] gradient The gradient matrix. The number of rows must match the
    total size (nrow x ncol) of the value matrix. Derivatives of value(j) should
    be stored in row j of the gradient matrix.
@retval auto_diff_matrix The matrix of AutoDiffScalars. Will have the same
    dimensions and storage order as the value matrix. */
template <typename DerivedValue, typename DerivedGradient>
AutoDiffMatrixType<DerivedValue, DerivedGradient::ColsAtCompileTime>
InitializeAutoDiff(const Eigen::MatrixBase<DerivedValue> &value, const Eigen::MatrixBase<DerivedGradient> &gradient) {
    AutoDiffMatrixType<DerivedValue, DerivedGradient::ColsAtCompileTime> auto_diff_matrix(value.rows(), value.cols());
    InitializeAutoDiff(value, gradient, &auto_diff_matrix);
    return auto_diff_matrix;
}

/** Extracts the `value()` portion from a matrix of AutoDiffScalar entries.
(Each entry contains a value and some derivatives.)

@param auto_diff_matrix An object whose Eigen type represents a matrix of
    AutoDiffScalar entries.
@retval value An Eigen::Matrix of the same dimensions as the input
    matrix, but containing only the value portion of each entry, without the
    derivatives.
@tparam Derived An Eigen type representing a matrix with AutoDiffScalar
    entries. The type will be inferred from the type of the `auto_diff_matrix`
    parameter at the call site.

<!-- Don't remove this note without fixing cross references to it in
     Discard[Zero]Gradient(). -->
@note Drake provides several similar functions: DiscardGradient() is specialized
so that it can be applied to a `Matrix<T>` where T could be an AutoDiffScalar
or an ordinary double, in which case it returns the original matrix at no cost.
DiscardZeroGradient() is similar but requires that the discarded gradient was
zero. drake::ExtractDoubleOrThrow() has many specializations, including one for
`Matrix<AutoDiffScalar>` that behaves identically to ExtractValue().

@see DiscardGradient(), drake::ExtractDoubleOrThrow() */
template <typename Derived>
MatrixLikewise<typename Derived::Scalar::Scalar, Derived>
ExtractValue(const Eigen::MatrixBase<Derived> &auto_diff_matrix) {
    MatrixLikewise<typename Derived::Scalar::Scalar, Derived> value(auto_diff_matrix.rows(), auto_diff_matrix.cols());
    for (int i = 0; i < auto_diff_matrix.rows(); ++i) {
        for (int j = 0; j < auto_diff_matrix.cols(); ++j) {
            value(i, j) = auto_diff_matrix(i, j).value();
        }
    }
    return value;
}

#endif // VERNON_AUTODIFF_GRADIENT_H
