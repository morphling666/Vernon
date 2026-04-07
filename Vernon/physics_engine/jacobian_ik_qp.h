#pragma once

#ifndef VERNON_PHYSICS_JACOBIAN_IK_QP_H
#define VERNON_PHYSICS_JACOBIAN_IK_QP_H

#include <Eigen/Eigen>
#include <vector>

namespace vernon {
namespace physics {

class MultiBody;

/// World-space position constraint on one link (end-effector).
struct JacobianIkEffector {
    int link_index{0};
    Eigen::Vector3d target_world{Eigen::Vector3d::Zero()};
};

struct JacobianIkQPOptions {
    int max_iterations{24};
    double position_tolerance{1e-3};
    double step_scale{0.4};
    double default_damping_squared{0.05 * 0.05};

    /// Per-DoF damping (lambda^2); if empty, default_damping_squared is used for all DoFs.
    Eigen::VectorXd joint_damping_squared;

    /// Rest pose in config-space; if empty, no rest-pose bias. Must have size == configLength().
    Eigen::VectorXd q_rest;
    /// Scalar weight on the rest-pose quadratic term.
    double rest_pose_weight{0.0};
    /// Per-DoF rest-pose weight override; if empty, auto-computed from joint types
    /// (1.0 for revolute/prismatic/continuous, 0.0 for spherical/floating).
    Eigen::VectorXd rest_pose_per_dof_weight;

    /// When true, revolute/prismatic joint limits (position + velocity) are enforced as box constraints.
    bool enforce_joint_limits{true};
};

/// QP-based Jacobian position IK with joint limits and rest-pose bias.
/// Uses OSQP to solve a box-constrained QP per iteration.
/// @return true if converged within tolerance.
bool solveJacobianPositionIkQP(MultiBody &multibody, const std::vector<JacobianIkEffector> &effectors,
                               Eigen::VectorXd &configuration,
                               const JacobianIkQPOptions &options = JacobianIkQPOptions{});

} // namespace physics
} // namespace vernon

#endif
