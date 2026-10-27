#ifndef KINEMATIC_GRAPH_H
#define KINEMATIC_GRAPH_H

#include "joint_param.h"
#include "physics_engine/kinematics_result.h"
#include "utils/graph.h"
#include "utils/typed_transform.hpp"
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace physics {
namespace kinematics {

using JointPose = utils::RigidTransform<f64, 3>;

/// Bones connected by joints. A bone moves with the joint into it: bone i's joint is joint i, whose frame is placed
/// in the frame of its parent bone's joint, or of the base bone 0 for a joint out of it.
class KinematicGraph {
public:
    KinematicGraph();

    /// `origin` is the bone's origin in its joint's frame, which effectors on the bone track.
    void addBone(const std::string &name, const Eigen::Vector3d &origin = Eigen::Vector3d::Zero());
    /// `rest` is the joint's frame in its parent frame at the rest configuration.
    void addJoint(const std::string &name, const std::string &parent_bone, const std::string &child_bone,
                  JointParam param, const JointPose &rest = {});
    /// Numbers bones and joints from the base bone "world"; call after the last bone and joint are added.
    void finalize();

    int degreeOfFreedom() const { return dof_; }
    int configLength() const { return config_length_; }
    int boneCount() const { return static_cast<int>(bones_.size()); }
    int jointCount() const { return joints_.size(); }

    const std::string &boneName(int id) const;
    const Eigen::Vector3d &boneOrigin(int id) const;
    const std::string &jointName(int id) const;
    int getJointId(const std::string &name) const;
    const JointParam *getJointParamById(int id) const;

    int parentBone(int bone_id) const;
    const std::vector<int> &childBones(int bone_id) const;
    int predBoneOfJoint(int joint_id) const;
    int succBoneOfJoint(int joint_id) const;

    utils::DirectedGraph<std::string, std::string> &connectGraph() { return connect_graph_; }
    const utils::DirectedGraph<std::string, std::string> &connectGraph() const { return connect_graph_; }
    std::pair<int, int> stateOffset(int joint_id) const;

    /// Tree transform XT(i): fixed spatial transform from parent body frame to
    /// joint predecessor frame (Featherstone RBDA §4.1), from the joint's rest pose.
    template <typename T> physics::SpatialMatrix<T> treeTransform(int joint_id) const {
        physics::SpatialMatrix<T> XT;
        XT.setZero();
        Eigen::Matrix3<T> ET = rest_[joint_id].linear().transpose().template cast<T>();
        Eigen::Vector3<T> pT = rest_[joint_id].translation().template cast<T>();
        XT.template block<3, 3>(0, 0) = ET;
        XT.template block<3, 3>(3, 3) = ET;
        XT.template block<3, 3>(3, 0) = -ET * utils::euclideanCross<T>(pT);
        return XT;
    }

    /// Pure joint transform XJ(q): depends only on the joint variable q
    /// (Featherstone RBDA Table 4.1).  Axis / quaternion are in the
    /// predecessor frame.  The full parent→child transform is XJ * XT.
    template <typename T>
    physics::JointKinematics<T> calcJointKinematics(int joint_id, const Eigen::VectorX<T> &q,
                                                    const Eigen::VectorX<T> &gv) const {
        const JointParam *jp = getJointParamById(joint_id);
        int start_idx = joint_start_index_[joint_id];
        int config_idx = joint_config_start_index_[joint_id];
        int dof = jp->dof();
        JointKinematics<T> param(dof);

        switch (jp->type()) {
        case kinematics::JointParamType::Continuous:
        case kinematics::JointParamType::Revolute: {
            Eigen::Vector3<T> axis;
            if (jp->type() == kinematics::JointParamType::Revolute)
                axis = jp->as<kinematics::RevoluteJointParam>()->axis().template cast<T>();
            else
                axis = jp->as<kinematics::ContinuousJointParam>()->axis().template cast<T>();
            param.S.block(0, 0, 3, 1) = axis;
            Eigen::Matrix3<T> RqT = Eigen::AngleAxis<T>(q(config_idx), axis).toRotationMatrix().transpose();
            param.XJ.template block<3, 3>(0, 0) = RqT;
            param.XJ.template block<3, 3>(3, 3) = RqT;
            // Pure rotation through the joint origin → no cross-product term.
            param.vJ = param.S * gv(start_idx);
            break;
        }
        case kinematics::JointParamType::Prismatic: {
            const auto *pp = jp->as<kinematics::PrismaticJointParam>();
            Eigen::Vector3<T> axis = pp->axis().template cast<T>();
            param.S.block(3, 0, 3, 1) = axis;
            Eigen::Vector3<T> d = q(config_idx) * axis;
            param.XJ.setIdentity();
            param.XJ.template block<3, 3>(3, 0) = -utils::euclideanCross<T>(d);
            param.vJ = param.S * gv.segment(start_idx, dof);
            break;
        }
        case kinematics::JointParamType::Fixed: {
            param.XJ.setIdentity();
            param.S_comp.setIdentity();
            break;
        }
        case kinematics::JointParamType::Spherical: {
            Eigen::Quaternion<T> orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix3<T> RqT = orient.toRotationMatrix().transpose();
            param.XJ.template block<3, 3>(0, 0) = RqT;
            param.XJ.template block<3, 3>(3, 3) = RqT;
            param.S.block(0, 0, 3, 3).setIdentity();
            param.vJ = param.S * gv.template segment<3>(start_idx);
            break;
        }
        case kinematics::JointParamType::Floating: {
            Eigen::Quaternion<T> orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Vector3<T> t_cfg = q.template segment<3>(config_idx + 4);
            Eigen::Matrix3<T> RqT = orient.toRotationMatrix().transpose();
            param.XJ.template block<3, 3>(0, 0) = RqT;
            param.XJ.template block<3, 3>(3, 3) = RqT;
            param.XJ.template block<3, 3>(3, 0) = -RqT * utils::euclideanCross<T>(t_cfg);
            param.S.setIdentity();
            param.vJ = gv.template segment<6>(start_idx);
            break;
        }
        case kinematics::JointParamType::Planar:
            break;
        }
        return param;
    }
    physics::IKResult<double> forwardKinematics(const Eigen::VectorXd &q, const Eigen::VectorXd &gv) const;
    /// The configuration placing every joint at its rest pose: zero, with identity orientations.
    Eigen::VectorXd restConfiguration() const;
    /// Each joint's frame in its parent frame under configuration `q`, by joint id; entry 0, which names no joint, is
    /// the identity.
    std::vector<JointPose> localPoses(const Eigen::VectorXd &q) const;
    /// Each joint's frame in the base bone's frame under configuration `q`, by joint id; entry 0 is the identity.
    std::vector<JointPose> basePoses(const Eigen::VectorXd &q) const;
    /// The joint's frame under `q` in its rest frame.
    JointPose motion(int joint_id, const Eigen::VectorXd &q) const;
    /// The velocity `gv + dq` and the configuration it reaches from `q` over `dt`, semi-implicitly. A floating joint's
    /// velocity, its body's twist in the body's frame, is re-expressed in the moved frame, which holds its world
    /// velocity: the rate its coordinates gain from the frame's turn is applied here, exactly, and not by the dynamics.
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &q, const Eigen::VectorXd &gv,
                                                            const Eigen::VectorXd &dq, double dt) const;

private:
    struct JointNode {
        int id{0};
        JointParam param;
        std::string parent_bone_name;
        std::string child_bone_name;
        JointPose rest;
    };

    void numbering();
    void buildMetaData();

    // node is bone, edge is joint
    utils::DirectedGraph<std::string, std::string> connect_graph_;
    // {name, origin}
    std::unordered_map<std::string, Eigen::Vector3d> bones_;
    // {name, joint}
    std::unordered_map<std::string, JointNode> joints_;

    // 0 to NB
    std::unordered_map<int, std::string> bone_index_;
    // {name, id}
    std::unordered_map<std::string, int> bone_name_index_;
    // 1 to NJ
    std::unordered_map<int, std::string> joint_index_;
    // lambda(i) parent link of i
    std::unordered_map<int, int> parent_bone_;
    // mu(i) children links of link i
    std::unordered_map<int, std::vector<int>> children_bones_;
    // p(i) precedent links of joint i
    std::unordered_map<int, int> pred_bone_of_joint_;
    // s(i) successive links of joint i
    std::unordered_map<int, int> succ_bone_of_joint_;
    // k(i) joints between link i and base link
    std::unordered_map<int, std::vector<int>> path_joints_;

    std::vector<int> joint_start_index_;
    std::vector<int> joint_config_start_index_;
    // By joint id.
    std::vector<JointPose> rest_;
    // constraint joints(closed-loop joints)
    std::unordered_set<std::string> chord_joints_;

    int dof_{0};
    int config_length_{0};
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
