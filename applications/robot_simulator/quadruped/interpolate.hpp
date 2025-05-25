#ifndef INTERPOLATE_HPP
#define INTERPOLATE_HPP

#include <Eigen/Eigen>
#include <type_traits>

namespace interpolate {

/// \brief  Linear interpolation between y0 and yf.  x is between 0 and 1
/// \tparam VT: value type which should support basic algebra operator '+', '-', '*', '/'.
template <typename VT, typename T> VT lerp(const VT &y0, const VT &yf, T x) { return y0 + (yf - y0) * x; }

/// \brief Cubic bezier interpolation between y0 and yf.  x is between 0 and 1
template <typename VT, typename T> VT cubicBezier(const VT &y0, const VT &yf, T x) {
    VT yDiff = yf - y0;
    T bezier = x * x * x + T(3) * (x * x * T(1) - x);
    return y0 + bezier * yDiff;
}

/// \brief Cubic bezier interpolation derivative between y0 and yf.  x is between 0 and 1
template <typename VT, typename T> VT cubicBezierFirstDerivative(const VT &y0, const VT &yf, T x) {
    VT yDiff = yf - y0;
    T bezier = T(6) * x * (T(1) - x);
    return bezier * yDiff;
}

/// \brief Cubic bezier interpolation derivative between y0 and yf.  x is between 0 and 1
template <typename VT, typename T> VT cubicBezierSecondDerivative(const VT &y0, const VT &yf, T x) {
    VT yDiff = yf - y0;
    T bezier = T(6) - T(12) * x;
    return bezier * yDiff;
}

} // namespace interpolate

#endif