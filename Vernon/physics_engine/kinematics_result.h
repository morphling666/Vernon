#pragma once
#ifndef VERNON_PHYSICS_KINEMATICS_RESULT_H
#define VERNON_PHYSICS_KINEMATICS_RESULT_H

#include "spatial_algebra.hpp"
#include <vector>

namespace vernon {
namespace physics {

// physics::JointKinematics<T> is the joint **computation result**: spatial transforms,
// motion subspace, and velocity terms produced by calcJointKinematics().
// NOT the same as physics::kinematics::JointParam, which is the joint **descriptor**
// (type, DOF, axis, limits) defined in joint_param.h.
template <typename T> struct JointKinematics {
    JointKinematics(int DoF = 0) {
        XJ.setZero();
        vJ.setZero();
        cJ.setZero();
        S.resize(6, DoF);
        S_comp.resize(6, 6 - DoF);
        S.setZero();
        S_comp.setZero();
        sigma.setZero();
    }

    SpatialMatrix<T> XJ;
    MotionVector<T> vJ;
    MotionVector<T> cJ;
    MotionVector<T> sigma;
    Eigen::MatrixX<T> S;
    Eigen::MatrixX<T> S_comp;
};

// IK / RNEA result. Also used as FK-only result (tau unused/zero).
template <typename T> struct IKResult {
    IKResult(int link_num, int dof) {
        tau.resize(dof);
        v.resize(link_num);
        X.resize(link_num);
        Jacobi.resize(link_num);
        joint_param.resize(link_num);
        for (int i = 0; i < link_num; ++i) {
            X[i].resize(link_num);
            X[i][i].setIdentity();
            Jacobi[i].resize(6, dof);
            Jacobi[i].setZero();
        }
    }
    Eigen::VectorX<T> tau;
    std::vector<MotionVector<T>> v;
    std::vector<std::vector<SpatialMatrix<T>>> X;
    std::vector<Eigen::MatrixX<T>> Jacobi;
    std::vector<JointKinematics<T>> joint_param;
};

// Forward dynamics result (M*qdd + C = tau).
template <typename T> struct FKResult {
    Eigen::VectorX<T> gv_dot;
    Eigen::MatrixX<T> inertia_term;
    Eigen::MatrixX<T> C_term;
};

} // namespace physics
} // namespace vernon

#endif
