#ifndef SPATIAL_ALGEBRA_H
#define SPATIAL_ALGEBRA_H

#include "utils/transform.hpp"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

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
    Eigen::Matrix3<T> wx = Utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(3, 0, 3, 3) = Utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return tmp;
}

/// \brief conjuent to v \cross, calculate the value of v \cross^*, if f is force vector, df/dt = v \cross^* f
template <typename T> SpatialMatrix<T> spatialCrossStar(const SpatialVector<T> &v) {
    SpatialMatrix<T> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = Utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(0, 3, 3, 3) = Utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return tmp;
}

/// \brief spatial inertia of O which has a offset c with center of mass
template <typename T> SpatialMatrix<T> spatialInertia(const Eigen::Matrix3<T> &Ic, const Eigen::Vector3<T> &c, T mass) {
    SpatialMatrix<T> tmp;
    Eigen::Matrix3<T> cx = Utils::euclideanCross(c);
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

template <typename T> struct SpatialTransform {
    SpatialTransform(const Utils::Frame3<T> &A, const Utils::Frame3<T> &B) {
        // r: origin of B in coordinate A
        r = A.mapFromWorldToLocalPosition(B.worldOrigin());
        E = B.getWorldRotation().transpose() * A.getWorldRotation();
    }
    // motion vector Pl¨ucker transform from A to B, X_A_to_B
    SpatialMatrix<T> motionSpatialTransformAtoB() {
        SpatialMatrix<T> X_A_to_B;
        X_A_to_B.setZero();
        X_A_to_B.block(0, 0, 3, 3) = E;
        X_A_to_B.block(3, 0, 3, 3) = -E * Utils::euclideanCross(r);
        X_A_to_B.block(3, 3, 3, 3) = E;
        return X_A_to_B;
    }
    // motion vector Pl¨ucker transform from B to A, X_B_to_A
    SpatialMatrix<T> motionSpatialTransformBtoA() {
        SpatialMatrix<T> X_B_to_A;
        X_B_to_A.setZero();
        X_B_to_A.block(0, 0, 3, 3) = E.transpose();
        X_B_to_A.block(3, 0, 3, 3) = Utils::euclideanCross(r) * E.transpose();
        X_B_to_A.block(3, 3, 3, 3) = E.transpose();
        return X_B_to_A;
    }
    // force vector Pl¨ucker transform from A to B, X_A_to_B_star
    SpatialMatrix<T> forceSpatialTransformAtoB() {
        SpatialMatrix<T> X_A_to_B_star;
        X_A_to_B_star.setZero();
        X_A_to_B_star.block(0, 0, 3, 3) = E;
        X_A_to_B_star.block(0, 3, 3, 3) = -E * Utils::euclideanCross(r);
        X_A_to_B_star.block(3, 3, 3, 3) = E;
        return X_A_to_B_star;
    }
    // force vector Pl¨ucker transform from B to A, X_B_to_A_star
    SpatialMatrix<T> forceSpatialTransformBtoA() {
        SpatialMatrix<T> X_B_to_A_star;
        X_B_to_A_star.setZero();
        X_B_to_A_star.block(0, 0, 3, 3) = E.transpose();
        X_B_to_A_star.block(0, 3, 3, 3) = Utils::euclideanCross(r) * E.transpose();
        X_B_to_A_star.block(3, 3, 3, 3) = E.transpose();
        return X_B_to_A_star;
    }

private:
    // r define in coordinate A
    Eigen::Vector3<T> r;
    // rotation matrix from A to B
    Eigen::Matrix3<T> E;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif