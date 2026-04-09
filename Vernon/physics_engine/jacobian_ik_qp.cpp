#include "jacobian_ik_qp.h"
#include "kinematics/kinematic_graph.h"
#include "kinematics_result.h"
#include "math/solvers/osqp_solver.h"
#include "scene/object.h"
#include "utils/option.hpp"
#include <limits>

namespace vernon {
namespace physics {

static Eigen::MatrixXd worldPositionJacobian(const IKResult<double> &fk_result, int bone_id,
                                             const Eigen::Vector3d &local_offset) {
    const Eigen::Matrix3d R = fk_result.X[0][bone_id].block<3, 3>(0, 0).transpose();
    const Eigen::MatrixXd &J_body = fk_result.Jacobi[bone_id];
    Eigen::MatrixXd J_linear_body = J_body.bottomRows(3) - utils::euclideanCross(local_offset) * J_body.topRows(3);
    return R * J_linear_body;
}

static Eigen::Vector3d trackedWorldPosition(const IKResult<double> &fk_result, int bone_id,
                                            const Eigen::Vector3d &local_offset) {
    const Eigen::Matrix3d E = fk_result.X[0][bone_id].block<3, 3>(0, 0);
    const Eigen::Matrix3d skew_r = -E.transpose() * fk_result.X[0][bone_id].block<3, 3>(3, 0);
    Eigen::Vector3d body_world(skew_r(2, 1), skew_r(0, 2), skew_r(1, 0));
    return body_world + E.transpose() * local_offset;
}

static Eigen::Vector3d resolveLocalOffset(const kinematics::KinematicGraph &kg, const JacobianIkEffector &eff) {
    if (eff.target == EffectorTarget::Bone) {
        Object *bone = kg.getBoneById(eff.id);
        if (bone)
            return bone->relativeOrigin().cast<double>();
    }
    return Eigen::Vector3d::Zero();
}

static Eigen::VectorXd extractDofFromConfig(const kinematics::KinematicGraph &kg, const Eigen::VectorXd &config) {
    const int dof = kg.degreeOfFreedom();
    Eigen::VectorXd q_dof = Eigen::VectorXd::Zero(dof);
    for (int jid = 1; jid <= kg.jointCount(); ++jid) {
        const kinematics::JointParam *jp = kg.getJointParamById(jid);
        if (!jp)
            continue;
        auto [cfg_off, dof_off] = kg.stateOffset(jid);
        auto jtype = jp->type();
        if (jtype == kinematics::JointParamType::Revolute || jtype == kinematics::JointParamType::Prismatic ||
            jtype == kinematics::JointParamType::Continuous) {
            q_dof(dof_off) = config(cfg_off);
        }
    }
    return q_dof;
}

static Eigen::VectorXd buildRestPoseWeightMask(const kinematics::KinematicGraph &kg) {
    const int dof = kg.degreeOfFreedom();
    Eigen::VectorXd mask = Eigen::VectorXd::Zero(dof);
    for (int jid = 1; jid <= kg.jointCount(); ++jid) {
        const kinematics::JointParam *jp = kg.getJointParamById(jid);
        if (!jp)
            continue;
        auto [cfg_off, dof_off] = kg.stateOffset(jid);
        auto jtype = jp->type();
        if (jtype == kinematics::JointParamType::Revolute || jtype == kinematics::JointParamType::Prismatic ||
            jtype == kinematics::JointParamType::Continuous) {
            mask(dof_off) = 1.0;
        }
    }
    return mask;
}

static std::pair<Eigen::VectorXd, Eigen::VectorXd> buildJointLimitBounds(const kinematics::KinematicGraph &kg,
                                                                         const Eigen::VectorXd &config) {
    const int dof = kg.degreeOfFreedom();
    constexpr double inf = std::numeric_limits<double>::infinity();
    Eigen::VectorXd lb = Eigen::VectorXd::Constant(dof, -inf);
    Eigen::VectorXd ub = Eigen::VectorXd::Constant(dof, inf);

    for (int jid = 1; jid <= kg.jointCount(); ++jid) {
        const kinematics::JointParam *jp = kg.getJointParamById(jid);
        if (!jp)
            continue;
        auto [cfg_off, dof_off] = kg.stateOffset(jid);

        if (auto rev = dynamic_cast<const kinematics::RevoluteJointParam *>(jp)) {
            const auto &lim = rev->limit();
            double pos_lb = lim.lower - config(cfg_off);
            double pos_ub = lim.upper - config(cfg_off);
            double vel = lim.velocity;
            lb(dof_off) = std::max(pos_lb, -vel);
            ub(dof_off) = std::min(pos_ub, vel);
        } else if (auto pris = dynamic_cast<const kinematics::PrismaticJointParam *>(jp)) {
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

bool solveJacobianPositionIkQP(kinematics::KinematicGraph &kg, const std::vector<JacobianIkEffector> &effectors,
                               Eigen::VectorXd &configuration, const JacobianIkQPOptions &options) {
    if (effectors.empty()) {
        return true;
    }

    const int dof = kg.degreeOfFreedom();
    const int cfg_len = kg.configLength();

    if (configuration.size() != cfg_len) {
        return false;
    }

    Eigen::VectorXd gv_zero = Eigen::VectorXd::Zero(dof);

    Eigen::VectorXd damp_sq;
    if (options.joint_damping_squared.size() == dof) {
        damp_sq = options.joint_damping_squared;
    } else if (options.joint_damping_squared.size() == 0) {
        damp_sq = Eigen::VectorXd::Constant(dof, options.default_damping_squared);
    } else {
        return false;
    }

    Eigen::VectorXd w_rest_diag;
    Eigen::VectorXd q_rest_dof;
    const bool use_rest = options.rest_pose_weight > 0.0 && options.q_rest.size() == cfg_len;
    if (use_rest) {
        if (options.rest_pose_per_dof_weight.size() == dof) {
            w_rest_diag = options.rest_pose_weight * options.rest_pose_per_dof_weight;
        } else {
            w_rest_diag = options.rest_pose_weight * buildRestPoseWeightMask(kg);
        }
        q_rest_dof = extractDofFromConfig(kg, options.q_rest);
    }

    for (int iter = 0; iter < options.max_iterations; ++iter) {
        kg.updateConfiguration(gv_zero, configuration);

        auto fk_result = kg.forwardKinematics(configuration, gv_zero);

        const int nrows = 3 * static_cast<int>(effectors.size());
        Eigen::MatrixXd J(nrows, dof);
        Eigen::VectorXd err(nrows);

        int row = 0;
        for (const auto &eff : effectors) {
            Eigen::Vector3d offset = resolveLocalOffset(kg, eff);
            const Eigen::Vector3d cur = trackedWorldPosition(fk_result, eff.id, offset);
            err.segment<3>(row) = eff.target_world - cur;
            J.middleRows(row, 3) = worldPositionJacobian(fk_result, eff.id, offset);
            row += 3;
        }

        if (err.norm() <= options.position_tolerance) {
            return true;
        }

        Eigen::MatrixXd P = J.transpose() * J;
        P += damp_sq.asDiagonal();
        if (use_rest) {
            P += w_rest_diag.asDiagonal();
        }

        Eigen::VectorXd c = -J.transpose() * err;
        if (use_rest) {
            Eigen::VectorXd q_dof = extractDofFromConfig(kg, configuration);
            c += w_rest_diag.asDiagonal() * (q_dof - q_rest_dof);
        }

        Option<OSQPSolverInternal::Constraint> constraint;
        if (options.enforce_joint_limits) {
            auto [lb, ub] = buildJointLimitBounds(kg, configuration);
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
        configuration = kg.integration(configuration, gv_zero, dq, 1.0).second;
    }
    kg.updateConfiguration(gv_zero, configuration);
    auto fk_final = kg.forwardKinematics(configuration, gv_zero);

    Eigen::VectorXd final_err(3 * static_cast<int>(effectors.size()));
    int row = 0;
    for (const auto &eff : effectors) {
        Eigen::Vector3d offset = resolveLocalOffset(kg, eff);
        final_err.segment<3>(row) = eff.target_world - trackedWorldPosition(fk_final, eff.id, offset);
        row += 3;
    }
    return final_err.norm() <= options.position_tolerance;
}

} // namespace physics
} // namespace vernon
