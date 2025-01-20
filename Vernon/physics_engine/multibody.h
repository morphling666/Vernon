#pragma once
#ifndef MULTIBODY_IMPL_H
#define MULTIBODY_IMPL_H

#include "constraint.h"
#include "kinematics/skeleton.h"
//#include "math/symbolic/expression.h"
#include "robotics/controller/pid_controller.h"
#include "spatial_algebra.hpp"

#include <chrono>
#include <typeindex>
#include <unsupported/Eigen/AutoDiff>

namespace Vernon {
namespace PhysicsEngine {

// struct JointForce {
//     // joint force = jacobi^T lambda
//     Eigen::VectorXd lambda;
//     Eigen::MatrixXd jacobi;
// };

// /// \dot{q} = Gu
// /// rigid body q = [x^T theta^T], theta is the orient quaternion
// /// \dot{theta} = \frac{1}{2} w theta
// /// kinematic map G = \begin{bmatrix}
// ///                     I_{3} & 0 \\
// ///                     0 &  Q / 2 \\
// ///                   \end{bmatrix}
// /// rigid body u = [v^T w^T]
// /// particle q = [x^T] because particle doesn't need
// class MultiBodyMaximalCoordinates {
// public:
//     MultiBodyMaximalCoordinates() {}
//     void step(double delta_t);

// protected:
//     Eigen::MatrixXd constraintJacobi(Kinematics::Joint *joint, Geometry::Object *parent, Geometry::Object *child)
//     const;
//     // used for asign joint constraint
//     std::vector<Kinematics::Joint *> joints;
//     // lambda
//     std::unordered_map<Kinematics::Joint *, JointForce> joint_force;
//     // std::vector<Kinematics::Link *> links;
//     std::vector<Geometry::Object *> objects;
//     std::unordered_map<int, int> pos_offset;
//     // compact of v and w, particle has only v
//     Eigen::VectorXd u;
//     Eigen::MatrixXd M;
//     Eigen::MatrixXd H;
//     Eigen::VectorXd F;
//     Eigen::VectorXd C;
//     Scene *scene;
// };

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
    Eigen::VectorX<T> q_dot_dot;
    Eigen::MatrixX<T> inertia_term;
    // Coriolis and centrifugal forces and gravity term
    Eigen::MatrixX<T> C_term;
};

/// \brief system which solve M \dot{\dot{q}} + C = \tau + constraint_force, \tau is applied force on joint,
/// C is Coriolis and centrifugal forces and gravity
template <typename T> class MultibodyMinimalCoordinates {
public:
    MultibodyMinimalCoordinates(Kinematics::Skeleton *skeleton = nullptr);
    void setSkeleton(Kinematics::Skeleton *skeleton);
    Kinematics::Skeleton *skeleton() { return _skeleton; }

    IKResult<T> inverseKinematics(const Eigen::VectorX<T> &q_dot_dot, const Eigen::VectorX<T> &q_dot,
                                  const Eigen::VectorX<T> &q);
    FKResult<T> forwardKinematics(const Eigen::VectorX<T> &tau, const Eigen::VectorX<T> &q_dot,
                                  const Eigen::VectorX<T> &q);
    Eigen::MatrixX<T> calcInertiaTerm(const std::vector<std::vector<SpatialMatrix<T>>> &transform,
                                      const std::vector<JointParam<T>> &joint_param);

    Eigen::VectorX<T> &generalizedPosition() { return generalized_position; }
    Eigen::VectorX<T> &generalizedVelocity() { return generalized_velocity; }
    Eigen::VectorX<T> &generalizedForce() { return generalized_force; }
    Eigen::VectorX<T> &targetPosition() { return target_position; }
    Eigen::VectorX<T> get_delta_x(const Eigen::VectorX<T> &targetPosition);
    void setForce_direct(const Eigen::VectorX<T> &force);
    int get_dof() { return _skeleton->degreeOfFreedom(); }

protected:
    /// \brief update Jacobi, spatial_velocity, M and C matrix from generailized position and velocity
    void updateCurrentStateImpl();
    /// \brief calculate joint traits according to joint type and given states
    JointParam<T> calcJointParam(int joint_id, const Eigen::VectorX<T> &q, const Eigen::VectorX<T> &q_dot);

    Kinematics::Skeleton *_skeleton;
    std::vector<Kinematics::Joint *> joints;
    std::vector<Kinematics::Link *> links;
    std::vector<int> joint_start_index;

    // inertia term
    Eigen::MatrixX<T> inertia_term;
    // Coriolis and centrifugal forces and gravity term
    Eigen::VectorX<T> C_term;
    // spatial transform, X[i][j] indicate motion vector transform from frame i to frame j
    std::vector<std::vector<SpatialMatrix<T>>> X;
    std::vector<SpatialMatrix<T>> XT;
    // fx[i]
    // std::vector<ForceVectord> external_force;
    // I[i]
    std::vector<SpatialMatrix<T>> spatial_inertia;
    // v[i]
    std::vector<MotionVector<T>> spatial_velocity;
    // a[i]
    std::vector<MotionVector<T>> spatial_accelerate;
    // f[i]
    std::vector<ForceVector<T>> spatial_force;
    // q
    Eigen::VectorX<T> generalized_position;
    // q_dot
    Eigen::VectorX<T> generalized_velocity;
    // q_dot_dot
    Eigen::VectorX<T> generalized_accelerate;
    // q_target
    Eigen::VectorX<T> target_position;
    // tau
    Eigen::VectorX<T> generalized_force;
    // Jacobi, v[i] = J[i] \dot{q}
    std::vector<Eigen::MatrixX<T>> Jacobi;

    // Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
};

using MultiBodyAutoDiff = MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

class MultiBody : public MultibodyMinimalCoordinates<double>, public PhysicsMaterial {
public:
    MultiBody(Kinematics::Skeleton *skeleton = nullptr);
    void initializeState();
    void step(double delta_t) override;
    void updateConfiguration(const Eigen::VectorXd &q);
    void updateCurrentState() override;
    void getAB();
    Eigen::MatrixXd &getA() { return A; }
    Eigen::MatrixXd &getB() { return B; }

protected:
    void constraintDetect();
    // A for linearize, x_dot = Ax + Bu
    Eigen::MatrixXd A;
    // B for linearize
    Eigen::MatrixXd B;
    // nonsmoothNewton method functions
    // siggraph 19: Non-smooth Newton Methods for Deformable Multi-body Dynamics
    Eigen::VectorXd nonsmoothNewton(double delta_t);
    // constrains
    Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
    std::unique_ptr<PhysicsEngine::MultiBodyAutoDiff> multibody_autodiff;
};

using AutoDiffScalarXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;
using AutoDiffVectord = Eigen::VectorX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffMatrixd = Eigen::MatrixX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

using AutoDiffMotionVectord = MotionVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffForceVectord = ForceVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffSpatialMatrixd = SpatialMatrix<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

} // namespace PhysicsEngine
} // namespace Vernon

extern template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<double>;
extern template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
// extern template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Vernon::Symbolic::Expression>;
#endif