#ifndef SPATIAL_ALGEBRA_H
#define SPATIAL_ALGEBRA_H

#include "utils/numeric.h"

namespace vernon {
namespace physics {

// reference: rigidbody dynamics algorithm.

template <typename T> using SpatialVector = Eigen::Vector<T, 6>;
template <typename T> using MotionVector = SpatialVector<T>;
template <typename T> using ForceVector = SpatialVector<T>;

template <typename T> using SpatialMatrix = Eigen::Matrix<T, 6, 6>;

using SpatialVectord = SpatialVector<double>;
using MotionVectord = MotionVector<double>;
using ForceVectord = ForceVector<double>;
using SpatialMatrixd = SpatialMatrix<double>;

/// \brief similar with euclidean cross, calculate the value of v \cross, if m is motion vector, dm/dt = v \cross m
template <typename T> SpatialMatrix<T> spatialCross(const SpatialVector<T> &v) {
    SpatialMatrix<T> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(3, 0, 3, 3) = utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return tmp;
}

/// \brief conjuent to v \cross, calculate the value of v \cross^*, if f is force vector, df/dt = v \cross^* f
template <typename T> SpatialMatrix<T> spatialCrossStar(const SpatialVector<T> &v) {
    SpatialMatrix<T> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(0, 3, 3, 3) = utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return tmp;
}

/// \brief spatial inertia of O which has a offset c with center of mass
template <typename T> SpatialMatrix<T> spatialInertia(const Eigen::Matrix3<T> &Ic, const Eigen::Vector3<T> &c, T mass) {
    SpatialMatrix<T> tmp;
    Eigen::Matrix3<T> cx = utils::euclideanCross(c);
    tmp.block(0, 0, 3, 3) = Ic - mass * cx * cx;
    tmp.block(0, 3, 3, 3) = mass * cx;
    tmp.block(3, 0, 3, 3) = -mass * cx;
    tmp.block(3, 3, 3, 3) = mass * Eigen::Matrix3<T>::Identity();
    return tmp;
}

/// \brief calculate X^* which equals to (X^{-1})^T
template <typename T> SpatialMatrix<T> spatialTransformStar(const SpatialMatrix<T> &X) {
    SpatialMatrix<T> X_star;
    X_star.block(0, 0, 3, 3) = X.block(0, 0, 3, 3);
    X_star.block(0, 3, 3, 3) = X.block(3, 0, 3, 3);
    X_star.block(3, 0, 3, 3) = X.block(0, 3, 3, 3);
    X_star.block(3, 3, 3, 3) = X.block(3, 3, 3, 3);
    return X_star;
}

/// \brief if X is the transform from frame A to B, the result if the transform from frame B to A
template <typename T> SpatialMatrix<T> spatialTransformReverse(const SpatialMatrix<T> &X) {
    SpatialMatrix<T> X_reverse;
    X_reverse.block(0, 0, 3, 3) = X.block(0, 0, 3, 3).transpose();
    X_reverse.block(0, 3, 3, 3) = X.block(0, 3, 3, 3).transpose();
    X_reverse.block(3, 0, 3, 3) = X.block(3, 0, 3, 3).transpose();
    X_reverse.block(3, 3, 3, 3) = X.block(3, 3, 3, 3).transpose();
    return X_reverse;
}

} // namespace physics
} // namespace vernon

#endif