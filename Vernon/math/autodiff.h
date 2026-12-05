#ifndef VERNON_AUTODIFF_H
#define VERNON_AUTODIFF_H

#pragma once

#include <array>
#include <tuple>

#include <Eigen/Core>
#include <unsupported/Eigen/AutoDiff>

#include "utils/format.hpp"

namespace vernon {

/// Forward-mode scalar with a dynamic number of partials. Math functions (sin, cos, exp, pow, sqrt, min, max, ...)
/// are found by argument-dependent lookup in Eigen, so templated code must call them unqualified after
/// `using std::sin;` etc. rather than as `std::sin`.
using AutoDiffXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;
using AutoDiffVecXd = Eigen::VectorX<AutoDiffXd>;

/// A matrix with the compile-time shape and storage order of Derived but a different scalar type.
template <typename Scalar, typename Derived>
using MatrixLikewise = Eigen::Matrix<Scalar, Derived::RowsAtCompileTime, Derived::ColsAtCompileTime,
                                     Derived::IsRowMajor ? Eigen::RowMajor : Eigen::ColMajor,
                                     Derived::MaxRowsAtCompileTime, Derived::MaxColsAtCompileTime>;

/// Values of a matrix of autodiff scalars.
template <typename Derived>
MatrixLikewise<typename Derived::Scalar::Scalar, Derived> extractValue(const Eigen::MatrixBase<Derived> &matrix) {
    MatrixLikewise<typename Derived::Scalar::Scalar, Derived> value(matrix.rows(), matrix.cols());
    for (Eigen::Index j = 0; j < matrix.cols(); ++j) {
        for (Eigen::Index i = 0; i < matrix.rows(); ++i) {
            value(i, j) = matrix(i, j).value();
        }
    }
    return value;
}

/// Derivatives of a matrix of autodiff scalars, one row per entry in storage order. Entries with empty derivatives
/// are constants and give zero rows; all other entries must agree on the number of partials.
template <typename Derived>
Eigen::Matrix<typename Derived::Scalar::Scalar, Derived::SizeAtCompileTime, Eigen::Dynamic>
extractGradient(const Eigen::MatrixBase<Derived> &matrix) {
    Eigen::Index num_derivatives = 0;
    for (Eigen::Index i = 0; i < matrix.size(); ++i) {
        const Eigen::Index n = matrix(i).derivatives().size();
        VERNON_EXPECT(n == 0 || num_derivatives == 0 || n == num_derivatives,
                      "extractGradient: entries have {} and {} partials.", num_derivatives, n);
        num_derivatives = n == 0 ? num_derivatives : n;
    }
    Eigen::Matrix<typename Derived::Scalar::Scalar, Derived::SizeAtCompileTime, Eigen::Dynamic> gradient =
        Eigen::Matrix<typename Derived::Scalar::Scalar, Derived::SizeAtCompileTime, Eigen::Dynamic>::Zero(
            matrix.size(), num_derivatives);
    for (Eigen::Index i = 0; i < matrix.size(); ++i) {
        if (matrix(i).derivatives().size() != 0) {
            gradient.row(i) = matrix(i).derivatives().transpose();
        }
    }
    return gradient;
}

/// Autodiff matrix shaped like `value` whose entry i carries partials `gradient.row(i)` (storage order).
template <typename DerivedValue, typename DerivedGradient>
MatrixLikewise<
    Eigen::AutoDiffScalar<Eigen::Matrix<typename DerivedValue::Scalar, DerivedGradient::ColsAtCompileTime, 1>>,
    DerivedValue>
initializeAutoDiff(const Eigen::MatrixBase<DerivedValue> &value, const Eigen::MatrixBase<DerivedGradient> &gradient) {
    static_assert(static_cast<int>(DerivedValue::SizeAtCompileTime) ==
                      static_cast<int>(DerivedGradient::RowsAtCompileTime),
                  "gradient needs one row per value entry");
    VERNON_EXPECT(value.size() == gradient.rows(), "initializeAutoDiff: {} values but {} gradient rows.", value.size(),
                  gradient.rows());
    MatrixLikewise<
        Eigen::AutoDiffScalar<Eigen::Matrix<typename DerivedValue::Scalar, DerivedGradient::ColsAtCompileTime, 1>>,
        DerivedValue>
        result(value.rows(), value.cols());
    for (Eigen::Index i = 0; i < result.size(); ++i) {
        result(i) = {value(i), gradient.row(i).transpose()};
    }
    return result;
}

class ForwardDiff {
public:
    /// Jacobians of `f(inputs...)` with respect to each input, by one forward-mode pass seeded on all inputs at
    /// once. `f` takes one AutoDiffVecXd per input and returns an AutoDiffVecXd.
    template <typename Func, typename... Args>
    static std::array<Eigen::MatrixXd, sizeof...(Args)> jacobian(Func &&f, const Args &...inputs) {
        constexpr size_t kInputs = sizeof...(Args);
        static_assert(kInputs > 0, "ForwardDiff::jacobian needs at least one input");
        const std::array<Eigen::VectorXd, kInputs> values{Eigen::VectorXd(inputs)...};
        std::array<Eigen::Index, kInputs> offsets{};
        Eigen::Index total = 0;
        for (size_t k = 0; k < kInputs; ++k) {
            offsets[k] = total;
            total += values[k].size();
        }
        std::array<AutoDiffVecXd, kInputs> seeded;
        for (size_t k = 0; k < kInputs; ++k) {
            seeded[k].resize(values[k].size());
            for (Eigen::Index i = 0; i < values[k].size(); ++i) {
                seeded[k](i) = AutoDiffXd(values[k](i), total, offsets[k] + i);
            }
        }
        const AutoDiffVecXd result = std::apply(f, seeded);
        const Eigen::MatrixXd gradient = extractGradient(result);
        std::array<Eigen::MatrixXd, kInputs> jacobians;
        for (size_t k = 0; k < kInputs; ++k) {
            jacobians[k] = gradient.cols() == 0 ? Eigen::MatrixXd::Zero(result.size(), values[k].size())
                                                : Eigen::MatrixXd(gradient.middleCols(offsets[k], values[k].size()));
        }
        return jacobians;
    }
};

} // namespace vernon

#endif // VERNON_AUTODIFF_H
