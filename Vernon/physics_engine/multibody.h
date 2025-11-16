#pragma once
#ifndef MULTIBODY_IMPL_H
#define MULTIBODY_IMPL_H

#include "constraint.h"
#include "kinematics/skeleton.h"
#include "math/symbolic/expression.h"
#include "robotics/controller/pid_controller.h"
#include "spatial_algebra.hpp"

#include <chrono>
#include <typeindex>
#include <unsupported/Eigen/AutoDiff>

namespace vernon {
namespace physics {

/// \brief joint parameterize, vJ = S \dot{q} + sigma
template <typename T> struct JointParam {
    JointParam(int DoF = 0) {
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
    // bias velocity
    MotionVector<T> sigma;
    // motion subspace, S in M6
    Eigen::MatrixX<T> S;
    // complement of motion subspace S, S_comp \in F6
    Eigen::MatrixX<T> S_comp;
};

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
    // generalized force
    Eigen::VectorX<T> tau;
    // spatial v
    std::vector<MotionVector<T>> v;
    // spatial transform
    std::vector<std::vector<SpatialMatrix<T>>> X;
    // Jacobi
    std::vector<Eigen::MatrixX<T>> Jacobi;
    // joint param
    std::vector<JointParam<T>> joint_param;
};

template <typename T> struct FKResult {
    // generalized acceleration
    Eigen::VectorX<T> gv_dot;
    Eigen::MatrixX<T> inertia_term;
    // Coriolis and centrifugal forces and gravity term
    Eigen::MatrixX<T> C_term;
};

/// \brief system which solve M*q_dot_dot + C = \tau + constraint_force, \tau is applied force on joint,
/// C is Coriolis and centrifugal forces and gravity
/// also we can transform to G^T*M*G*v_dot + C = \tau + constraint_force
template <typename T> class MultibodyMinimalCoordinates {
public:
    MultibodyMinimalCoordinates(kinematics::Skeleton *skeleton = nullptr);
    void setSkeleton(kinematics::Skeleton *skeleton);
    kinematics::Skeleton *skeleton() { return _skeleton; }
    /// \brief inverse kinematics helper function
    /// \param gv_dot: generalized accelerate in local frame
    /// \param gv: generalized velocity in rest frame
    /// \param q: configuration in rest frame
    IKResult<T> inverseKinematics(const Eigen::VectorX<T> &gv_dot, const Eigen::VectorX<T> &gv,
                                  const Eigen::VectorX<T> &q) const;
    IKResult<T> inverseKinematics(const std::vector<SpatialMatrix<T>> &sp_inertia, const Eigen::VectorX<T> &gv_dot,
                                  const Eigen::VectorX<T> &gv, const Eigen::VectorX<T> &q) const;
    /// \brief get state offset
    /// \param joint_name: joint name
    /// \return config offset and generalized velocity offset
    [[nodiscard]] std::pair<int, int> stateOffset(const std::string &joint_name) const;
    /// \brief forward kinematics helper function
    /// \param tau: generalized force in local frame
    /// \param gv: generalized velocity in rest frame
    /// \param q: configuration in rest frame
    FKResult<T> forwardKinematics(const Eigen::VectorX<T> &tau, const Eigen::VectorX<T> &gv,
                                  const Eigen::VectorX<T> &q) const;
    Eigen::MatrixX<T> calcInertiaTerm(const std::vector<std::vector<SpatialMatrix<T>>> &transform,
                                      const std::vector<JointParam<T>> &joint_param, const Eigen::VectorX<T> &q) const;

    void setJointGeneralizedForce(int jid, const Eigen::VectorX<T> &j_tau);
    Eigen::VectorX<T> &generalizedForce() { return generalized_force; }

    const Eigen::VectorX<T> &configurationState() const { return configuration; }
    const Eigen::VectorX<T> &generalizedVelocity() const { return generalized_velocity; }
    const Eigen::VectorX<T> &generalizedAcceleration() const { return generalized_accelerate; }

    const MotionVector<T> &spatialVelocity(int link_id) const;
    const Eigen::MatrixX<T> &jacobian(int link_id) const;
    const SpatialMatrix<T> &spatialTransform(int from_id, int to_id) const;
    const Eigen::MatrixX<T> &inertiaTerm() const { return inertia_term; }
    const Eigen::VectorX<T> &CTerm() const { return C_term; }

protected:
    /// \brief update Jacobi, spatial_velocity, M and C matrix from generailized position and velocity
    void updateCurrentStateImpl();
    /// \brief calculate joint traits according to joint type and given states
    JointParam<T> calcJointParam(int joint_id, const Eigen::VectorX<T> &q, const Eigen::VectorX<T> &gv) const;

    kinematics::Skeleton *_skeleton;
    // std::vector<kinematics::Joint *> joints;
    // std::vector<kinematics::Link *> links;
    // generalized_velocity/generalized_accelerate start index
    std::vector<int> joint_start_index;
    // configuration start index
    std::vector<int> joint_config_start_index;

    // inertia term
    Eigen::MatrixX<T> inertia_term;
    // Coriolis and centrifugal forces and gravity term
    Eigen::VectorX<T> C_term;
    // spatial transform, X[i][j] indicate motion vector transform from frame i to frame j
    std::vector<std::vector<SpatialMatrix<T>>> X;
    std::vector<SpatialMatrix<T>> XT;
    std::vector<Eigen::Vector3<T>> rest_origin;
    std::vector<Eigen::Matrix3<T>> rest_orient;
    // fx[i]
    // std::vector<ForceVectord> external_force;
    // I[i]
    std::vector<SpatialMatrix<T>> spatial_inertia;
    // v[i] in M^6
    std::vector<MotionVector<T>> spatial_velocity;
    // a[i] in M^6
    std::vector<MotionVector<T>> spatial_accelerate;
    // f[i] in F^6
    std::vector<ForceVector<T>> spatial_force;
    // q, in most case q is a DOF length vector, but in floating base, we use quatanion
    // in floating joint which may not be DOF length
    Eigen::VectorX<T> configuration;
    // v, always a DOF length vector, in floating base, it composed with angular/linear velocity
    Eigen::VectorX<T> generalized_velocity;
    // v_dot, always a DOF length vector
    Eigen::VectorX<T> generalized_accelerate;
    // G(q) map from generalized_velocity to q_dot
    // q_dot = G(q)*v
    // q_dot_dot = G_dot*v+G*v_dot
    // floating base q = [quat translate], quat is a quaternion which represent
    // quat = [theta1  theta2  theta3  theta4]
    // quat_dot = angular_velocity*quat/2
    // kinematic map G = [I_{3}   0 ]
    //                   [  0    Q/2]
    // Q = [-theta2 -theta3 -theta4]
    //     [theta1  theta4  -theta3]
    //     [-theta4 theta1   theta2]
    //     [theta3 -theta2   theta1]
    // rigid body v = [v^T w^T]
    // particle q = [x^T] because particle doesn't need
    // Eigen::MatrixX<T> kinematic_map;
    // tau
    Eigen::VectorX<T> generalized_force;
    // Jacobi, v[i] = J[i] * gv
    std::vector<Eigen::MatrixX<T>> Jacobi;
};

using MultiBodyAutoDiff = MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

class MultiBody : public MultibodyMinimalCoordinates<double>, public PhysicsMaterial {
public:
    MultiBody(kinematics::Skeleton *skeleton = nullptr);
    int degreeOfFreedom() const { return _skeleton->degreeOfFreedom(); }
    void step(double delta_t) override;
    void reset() override;
    void updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q);
    /// \brief get next configuration and generalized velocity
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &delta_gv, double delta_t);
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &q, const Eigen::VectorXd &gv,
                                                            const Eigen::VectorXd &delta_gv, double delta_t) const;
    void updateCurrentState() override;
    double mass() const;
    Eigen::Matrix3d inertia() const;
    Eigen::Vector3d centerOfMass() const;

protected:
    void recursiveResetFrame(utils::Transform3f *obj);
};

using AutoDiffScalarXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;
using AutoDiffVectord = Eigen::VectorX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffMatrixd = Eigen::MatrixX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

using AutoDiffMotionVectord = MotionVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffForceVectord = ForceVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffSpatialMatrixd = SpatialMatrix<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

} // namespace physics
} // namespace vernon

extern template class vernon::physics::MultibodyMinimalCoordinates<double>;
extern template class vernon::physics::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
extern template class vernon::physics::MultibodyMinimalCoordinates<vernon::symbolic::Expression>;
#endif