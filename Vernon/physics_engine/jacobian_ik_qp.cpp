#include "jacobian_ik_qp.h"
#include "kinematics/skeleton.h"
#include "math/solvers/osqp_solver.h"
#include "multibody.h"
#include "spatial_algebra.hpp"
#include "utils/option.hpp"
#include <limits>

namespace vernon {
namespace physics {

static Eigen::MatrixXd worldPositionJacobian(const IKResult<double> &ik_result, int joint_id,
                                             const Eigen::Vector3d &link_offset_in_joint_frame) {
    const Eigen::Matrix3d R = ik_result.X[0][joint_id].block<3, 3>(0, 0).transpose();
    const Eigen::MatrixXd &J_body = ik_result.Jacobi[joint_id];
    Eigen::MatrixXd J_linear_body =
        J_body.bottomRows(3) - utils::euclideanCross(link_offset_in_joint_frame) * J_body.topRows(3);
    return R * J_linear_body;
}

static Eigen::VectorXd extractDofFromConfig(const MultiBody &mb, const Eigen::VectorXd &config) {
    kinematics::Skeleton *skel = const_cast<MultiBody &>(mb).skeleton();
    const int dof = skel->degreeOfFreedom();
    Eigen::VectorXd q_dof = Eigen::VectorXd::Zero(dof);
    for (auto &kv : skel->joints()) {
        const auto &joint = kv.second;
        auto [cfg_off, dof_off] = mb.stateOffset(kv.first);
        auto jtype = joint->jointType();
        if (jtype == kinematics::JointType::RevoluteJoint || jtype == kinematics::JointType::PrismaticJoint ||
            jtype == kinematics::JointType::ContinousJoint) {
            q_dof(dof_off) = config(cfg_off);
        }
    }
    return q_dof;
}

static Eigen::VectorXd buildRestPoseWeightMask(const MultiBody &mb) {
    kinematics::Skeleton *skel = const_cast<MultiBody &>(mb).skeleton();
    const int dof = skel->degreeOfFreedom();
    Eigen::VectorXd mask = Eigen::VectorXd::Zero(dof);
    for (auto &kv : skel->joints()) {
        const auto &joint = kv.second;
        auto [cfg_off, dof_off] = mb.stateOffset(kv.first);
        auto jtype = joint->jointType();
        if (jtype == kinematics::JointType::RevoluteJoint || jtype == kinematics::JointType::PrismaticJoint ||
            jtype == kinematics::JointType::ContinousJoint) {
            mask(dof_off) = 1.0;
        }
    }
    return mask;
}

static std::pair<Eigen::VectorXd, Eigen::VectorXd> buildJointLimitBounds(const MultiBody &mb,
                                                                         const Eigen::VectorXd &config) {
    kinematics::Skeleton *skel = const_cast<MultiBody &>(mb).skeleton();
    const int dof = skel->degreeOfFreedom();
    constexpr double inf = std::numeric_limits<double>::infinity();
    Eigen::VectorXd lb = Eigen::VectorXd::Constant(dof, -inf);
    Eigen::VectorXd ub = Eigen::VectorXd::Constant(dof, inf);

    for (auto &kv : skel->joints()) {
        const auto &joint = kv.second;
        auto [cfg_off, dof_off] = mb.stateOffset(kv.first);

        if (auto rev = std::dynamic_pointer_cast<kinematics::RevoluteJoint>(joint)) {
            const auto &lim = rev->limit();
            double pos_lb = lim.lower - config(cfg_off);
            double pos_ub = lim.upper - config(cfg_off);
            double vel = lim.velocity;
            lb(dof_off) = std::max(pos_lb, -vel);
            ub(dof_off) = std::min(pos_ub, vel);
        } else if (auto pris = std::dynamic_pointer_cast<kinematics::PrismaticJoint>(joint)) {
            const auto &lim = pris->limit();
            double pos_lb = lim.lower - config(cfg_off);
            double pos_ub = lim.upper - config(cfg_off);
            double vel = lim.velocity;
            lb(dof_off) = std::max(pos_lb, -vel);
            ub(dof_off) = std::min(pos_ub, vel);
        }
    }
    return {lb, ub};
}

bool solveJacobianPositionIkQP(MultiBody &multibody, const std::vector<JacobianIkEffector> &effectors,
                               Eigen::VectorXd &configuration, const JacobianIkQPOptions &options) {
    if (effectors.empty()) {
        return true;
    }

    kinematics::Skeleton *skel = multibody.skeleton();
    const int dof = skel->degreeOfFreedom();
    const int cfg_len = skel->configLength();

    if (configuration.size() != cfg_len) {
        return false;
    }

    Eigen::VectorXd gv_zero = Eigen::VectorXd::Zero(dof);

    // Per-DoF damping
    Eigen::VectorXd damp_sq;
    if (options.joint_damping_squared.size() == dof) {
        damp_sq = options.joint_damping_squared;
    } else if (options.joint_damping_squared.size() == 0) {
        damp_sq = Eigen::VectorXd::Constant(dof, options.default_damping_squared);
    } else {
        return false;
    }

    // Rest-pose setup
    Eigen::VectorXd w_rest_diag;
    Eigen::VectorXd q_rest_dof;
    const bool use_rest = options.rest_pose_weight > 0.0 && options.q_rest.size() == cfg_len;
    if (use_rest) {
        if (options.rest_pose_per_dof_weight.size() == dof) {
            w_rest_diag = options.rest_pose_weight * options.rest_pose_per_dof_weight;
        } else {
            w_rest_diag = options.rest_pose_weight * buildRestPoseWeightMask(multibody);
        }
        q_rest_dof = extractDofFromConfig(multibody, options.q_rest);
    }

    for (int iter = 0; iter < options.max_iterations; ++iter) {
        multibody.updateConfiguration(gv_zero, configuration);

        Eigen::VectorXd gv_dot_zero = Eigen::VectorXd::Zero(dof);
        auto ik_result = multibody.inverseKinematics(gv_dot_zero, gv_zero, configuration);

        const int nrows = 3 * static_cast<int>(effectors.size());
        Eigen::MatrixXd J(nrows, dof);
        Eigen::VectorXd err(nrows);

        int row = 0;
        bool bad_link = false;
        for (const auto &eff : effectors) {
            auto *link = skel->getLinkById(eff.link_index);
            if (!link) {
                bad_link = true;
                break;
            }
            const Eigen::Vector3d cur = link->frame().worldOrigin().cast<double>();
            err.segment<3>(row) = eff.target_world - cur;
            int joint_id = eff.link_index;
            Eigen::Vector3d link_offset = link->relativeOrigin().cast<double>();
            J.middleRows(row, 3) = worldPositionJacobian(ik_result, joint_id, link_offset);
            row += 3;
        }
        if (bad_link) {
            return false;
        }

        if (err.norm() <= options.position_tolerance) {
            return true;
        }

        // P = J^T J + diag(lambda^2) + w_rest * W_rest
        Eigen::MatrixXd P = J.transpose() * J;
        P += damp_sq.asDiagonal();
        if (use_rest) {
            P += w_rest_diag.asDiagonal();
        }

        // c = -J^T e + w_rest * W_rest * (q_dof - q_rest_dof)
        Eigen::VectorXd c = -J.transpose() * err;
        if (use_rest) {
            Eigen::VectorXd q_dof = extractDofFromConfig(multibody, configuration);
            c += w_rest_diag.asDiagonal() * (q_dof - q_rest_dof);
        }

        // Build box constraints
        Option<OSQPSolverInternal::Constraint> constraint;
        if (options.enforce_joint_limits) {
            auto [lb, ub] = buildJointLimitBounds(multibody, configuration);
            OSQPSolverInternal::Constraint con;
            con.C = Eigen::MatrixXd::Identity(dof, dof);
            con.lb = lb;
            con.ub = ub;
            constraint = std::move(con);
        }

        OSQPSolverInternal solver(P, c, constraint);
        auto result = solver.solve();
        if (result.x.size() == 0) {
            continue;
        }

        Eigen::VectorXd dq = result.x * options.step_scale;
        configuration = multibody.integration(configuration, gv_zero, dq, 1.0).second;
    }

    multibody.updateConfiguration(gv_zero, configuration);

    Eigen::VectorXd final_err(3 * static_cast<int>(effectors.size()));
    int row = 0;
    for (const auto &eff : effectors) {
        auto *link = skel->getLinkById(eff.link_index);
        if (!link) {
            return false;
        }
        const Eigen::Vector3d cur = link->frame().worldOrigin().cast<double>();
        final_err.segment<3>(row) = eff.target_world - cur;
        row += 3;
    }
    return final_err.norm() <= options.position_tolerance;
}

} // namespace physics
} // namespace vernon
