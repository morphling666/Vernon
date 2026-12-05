#pragma once

#ifndef VERNON_PHYSICS_JACOBIAN_IK_QP_H
#define VERNON_PHYSICS_JACOBIAN_IK_QP_H

#include <Eigen/Eigen>
#include <vector>

namespace vernon {
namespace physics {
namespace kinematics {
class KinematicGraph;
}

enum class EffectorTarget { Joint, Bone };

struct JacobianIkEffector {
    int id{0};
    EffectorTarget target{EffectorTarget::Joint};
    Eigen::Vector3d target_world{Eigen::Vector3d::Zero()};
};

struct JacobianIkQPOptions {
    int max_iterations{24};
    double position_tolerance{1e-3};
    double step_scale{0.4};
    double default_damping_squared{0.05 * 0.05};
    Eigen::VectorXd joint_damping_squared;
    Eigen::VectorXd q_rest;
    double rest_pose_weight{0.0};
    Eigen::VectorXd rest_pose_per_dof_weight;
    bool enforce_joint_limits{true};
};

bool solveJacobianPositionIkQP(const kinematics::KinematicGraph &kg, const std::vector<JacobianIkEffector> &effectors,
                               Eigen::VectorXd &configuration,
                               const JacobianIkQPOptions &options = JacobianIkQPOptions{});

} // namespace physics
} // namespace vernon

#endif
