#pragma once
#ifndef MULTIBODY_IMPL_H
#define MULTIBODY_IMPL_H

#include "constraint.h"
#include "kinematics/skeleton.h"
#include "kinematics_result.h"
#include "math/symbolic/expression.h"
#include "robotics/controller/pid_controller.h"

#include <chrono>
#include <typeindex>
#include <unsupported/Eigen/AutoDiff>

namespace vernon {
namespace physics {

template <typename T> class MultibodyMinimalCoordinates {
public:
    MultibodyMinimalCoordinates(kinematics::Skeleton *skeleton = nullptr);
    void setSkeleton(kinematics::Skeleton *skeleton);

    IKResult<T> inverseKinematics(const Eigen::VectorX<T> &gv_dot, const Eigen::VectorX<T> &gv,
                                  const Eigen::VectorX<T> &q) const;
    IKResult<T> inverseKinematics(const std::vector<SpatialMatrix<T>> &sp_inertia, const Eigen::VectorX<T> &gv_dot,
                                  const Eigen::VectorX<T> &gv, const Eigen::VectorX<T> &q) const;
    [[nodiscard]] std::pair<int, int> stateOffset(const std::string &joint_name) const;
    FKResult<T> forwardKinematics(const Eigen::VectorX<T> &tau, const Eigen::VectorX<T> &gv,
                                  const Eigen::VectorX<T> &q) const;
    Eigen::MatrixX<T> calcInertiaTerm(const std::vector<std::vector<SpatialMatrix<T>>> &transform,
                                      const std::vector<JointKinematics<T>> &joint_param,
                                      const Eigen::VectorX<T> &q) const;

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
    void updateCurrentStateImpl();

    kinematics::Skeleton *_skeleton{nullptr};
    std::vector<int> joint_start_index;
    std::vector<int> joint_config_start_index;

    Eigen::MatrixX<T> inertia_term;
    Eigen::VectorX<T> C_term;
    std::vector<std::vector<SpatialMatrix<T>>> X;
    std::vector<SpatialMatrix<T>> spatial_inertia;
    std::vector<MotionVector<T>> spatial_velocity;
    std::vector<MotionVector<T>> spatial_accelerate;
    std::vector<ForceVector<T>> spatial_force;
    Eigen::VectorX<T> configuration;
    Eigen::VectorX<T> generalized_velocity;
    Eigen::VectorX<T> generalized_accelerate;
    Eigen::VectorX<T> generalized_force;
    std::vector<Eigen::MatrixX<T>> Jacobi;
};

using MultiBodyAutoDiff = MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

class MultiBody : public MultibodyMinimalCoordinates<double>, public PhysicsBody {
public:
    MultiBody(kinematics::Skeleton *skeleton = nullptr);
    kinematics::Skeleton *skeleton() { return _skeleton; }
    const kinematics::Skeleton *skeleton() const { return _skeleton; }
    int degreeOfFreedom() const { return _skeleton->degreeOfFreedom(); }
    void step(double delta_t) override;
    void reset() override;
    void updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q);
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &delta_gv, double delta_t);
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &q, const Eigen::VectorXd &gv,
                                                            const Eigen::VectorXd &delta_gv, double delta_t) const;
    void updateCurrentState() override;
    double mass() const;
    Eigen::Matrix3d inertia() const;
    Eigen::Vector3d centerOfMass() const;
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
