//
// Created by teh on 11/23/2024.
//

#ifndef VERNON_AUTODIFF_OVERLOAD_H
#define VERNON_AUTODIFF_OVERLOAD_H

#pragma once

#include <cmath>
#include <limits>

namespace Eigen {

/// Overloads nexttoward to mimic std::nexttoward from <cmath>.
template <typename DerType> double nexttoward(const Eigen::AutoDiffScalar<DerType> &from, long double to) {
    using std::nexttoward;
    return nexttoward(from.value(), to);
}

/// Overloads round to mimic std::round from <cmath>.
template <typename DerType> double round(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::round;
    return round(x.value());
}

/// Overloads isinf to mimic std::isinf from <cmath>.
template <typename DerType> bool isinf(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::isinf;
    return isinf(x.value());
}

/// Overloads isfinite to mimic std::isfinite from <cmath>.
template <typename DerType> bool isfinite(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::isfinite;
    return isfinite(x.value());
}

/// Overloads isnan to mimic std::isnan from <cmath>.
template <typename DerType> bool isnan(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::isnan;
    return isnan(x.value());
}

/// Overloads floor to mimic std::floor from <cmath>.
template <typename DerType> double floor(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::floor;
    return floor(x.value());
}

/// Overloads ceil to mimic std::ceil from <cmath>.
template <typename DerType> double ceil(const Eigen::AutoDiffScalar<DerType> &x) {
    using std::ceil;
    return ceil(x.value());
}

/// Overloads copysign from <cmath>.
template <typename DerType, typename T>
Eigen::AutoDiffScalar<DerType> copysign(const Eigen::AutoDiffScalar<DerType> &x, const T &y) {
    using std::isnan;
    if (isnan(x))
        return (y >= 0) ? NAN : -NAN;
    if ((x < 0 && y >= 0) || (x >= 0 && y < 0))
        return -x;
    else
        return x;
}

/// Overloads copysign from <cmath>.
template <typename DerType> double copysign(double x, const Eigen::AutoDiffScalar<DerType> &y) {
    using std::isnan;
    if (isnan(x))
        return (y >= 0) ? NAN : -NAN;
    if ((x < 0 && y >= 0) || (x >= 0 && y < 0))
        return -x;
    else
        return x;
}

/// Overloads pow for an AutoDiffScalar base and exponent, implementing the
/// chain rule.
template <typename DerTypeA, typename DerTypeB>
Eigen::AutoDiffScalar<typename internal::remove_all<DerTypeA>::type::PlainObject>
pow(const Eigen::AutoDiffScalar<DerTypeA> &base, const Eigen::AutoDiffScalar<DerTypeB> &exponent) {
    // The two AutoDiffScalars being exponentiated must have the same matrix
    // type. This includes, but is not limited to, the same scalar type and
    // the same dimension.
    static_assert(std::is_same_v<typename internal::remove_all<DerTypeA>::type::PlainObject,
                                 typename internal::remove_all<DerTypeB>::type::PlainObject>,
                  "The derivative types must match.");

    internal::make_coherent(base.derivatives(), exponent.derivatives());

    const auto &x = base.value();
    const auto &xgrad = base.derivatives();
    const auto &y = exponent.value();
    const auto &ygrad = exponent.derivatives();

    using std::log;
    using std::pow;
    const auto x_to_the_y = pow(x, y);
    if (ygrad.isZero(std::numeric_limits<double>::epsilon()) || ygrad.size() == 0) {
        // The derivative only depends on ∂(x^y)/∂x -- this prevents undefined
        // behavior in the corner case where ∂(x^y)/∂y is infinite when x = 0,
        // despite ∂y/∂v being 0.
        return Eigen::MakeAutoDiffScalar(x_to_the_y, y * pow(x, y - 1) * xgrad);
    }
    return Eigen::MakeAutoDiffScalar(
        // The value is x ^ y.
        x_to_the_y,
        // The multivariable chain rule states:
        // df/dv_i = (∂f/∂x * dx/dv_i) + (∂f/∂y * dy/dv_i)
        // ∂f/∂x is y*x^(y-1)
        y * pow(x, y - 1) * xgrad +
            // ∂f/∂y is (x^y)*ln(x)
            x_to_the_y * log(x) * ygrad);
}

} // namespace Eigen

#endif // VERNON_AUTODIFF_OVERLOAD_H
