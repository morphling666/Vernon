#pragma once
#ifndef MULTIBODY_IMPL_H
#define MULTIBODY_IMPL_H

#include "kinematics_result.h"
#include "math/symbolic/expression.h"
#include "physics/kinematics/link_tree.h"

#include <unsupported/Eigen/AutoDiff>

namespace vernon {
namespace physics {

template <typename T> class MultibodyMinimalCoordinates {
public:
    /// `skeleton` must be finalized and outlive this model.
    explicit MultibodyMinimalCoordinates(const kinematics::LinkTree *skeleton = nullptr);
    void setSkeleton(const kinematics::LinkTree *skeleton);
    const kinematics::LinkTree *skeleton() const { return _skeleton; }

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

private:
    const kinematics::KinematicGraph &graph() const { return _skeleton->kinematicGraph(); }
    /// The first generalized velocity of joint `joint_id`.
    int velocityStart(int joint_id) const { return graph().stateOffset(joint_id).second; }
    int jointDof(int joint_id) const { return graph().getJointParamById(joint_id)->dof(); }

    const kinematics::LinkTree *_skeleton{nullptr};
    std::vector<SpatialMatrix<T>> spatial_inertia;
};

using MultiBodyAutoDiff = MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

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
