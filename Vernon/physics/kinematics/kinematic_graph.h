#ifndef KINEMATIC_GRAPH_H
#define KINEMATIC_GRAPH_H

#include "joint_param.h"
#include "physics/kinematics_result.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/typed_transform.hpp"
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace physics {
namespace kinematics {

using JointPose = utils::RigidTransform<f64, 3>;

/// Bones connected by joints. A bone moves with the joint into it: bone i's joint is joint i, whose frame is placed
/// in the frame of its parent bone's joint, or of the base bone 0 for a joint out of it.
///
/// Ids follow the order bones and joints are added. The base, bone 0, is the first bone added; the others are numbered
/// depth-first through the joints out of each bone in the order they were added, so a parent precedes its children.
/// The first joint into a bone is its tree joint, and any later one a chord (closed-loop) joint; the chords take the
/// ids after the tree joints', in the order they were added.
class KinematicGraph {
public:
    /// `origin` is the bone's origin in its joint's frame, which effectors on the bone track.
    void addBone(const std::string &name, const Eigen::Vector3d &origin = Eigen::Vector3d::Zero());
    /// `rest` is the joint's frame in its parent frame at the rest configuration.
    void addJoint(const std::string &name, const std::string &parent_bone, const std::string &child_bone,
                  JointParam param, const JointPose &rest = {});
    /// The bones but the base that no joint moves, in the order they were added.
    std::vector<std::string> unjointedBones() const;
    /// Numbers the bones and joints; call after the last bone and joint are added. Fails when two bones or two joints
    /// share a name, a joint names a bone the graph lacks or moves the base, or a bone is not joined to the base.
    Result<Unit, std::string> finalize();
    /// Checks a finalized graph's numbering: the id maps invert each other, parents precede their children, every
    /// joint's ends match its bones, chords follow the tree joints, and the state offsets add up. Fails naming the
    /// first broken invariant.
    Result<Unit, std::string> validate() const;

    int degreeOfFreedom() const { return dof_; }
    int configLength() const { return config_length_; }
    int boneCount() const { return static_cast<int>(bones_.size()); }
    int jointCount() const { return static_cast<int>(joints_.size()); }

    const std::string &boneName(int id) const;
    const Eigen::Vector3d &boneOrigin(int id) const;
    const std::string &jointName(int id) const;
    int getJointId(const std::string &name) const;
    const JointParam *getJointParamById(int id) const;

    int parentBone(int bone_id) const;
    const std::vector<int> &childBones(int bone_id) const;
    int predBoneOfJoint(int joint_id) const;
    int succBoneOfJoint(int joint_id) const;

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
    struct Bone {
        std::string name;
        Eigen::Vector3d origin;
    };
    /// Names its bones, which `finalize` resolves, so bones and joints may be added in any order.
    struct Joint {
        std::string name;
        std::string parent_bone;
        std::string child_bone;
        JointParam param;
        JointPose rest;
    };

    Result<Unit, std::string> numbering();
    void buildMetaData();

    // As added, in the order they were added. Every traversal iterates these, never the name maps, which only find
    // entries; that keeps the ids independent of hashing.
    std::vector<Bone> bones_;
    std::vector<Joint> joints_;

    // Filled by `finalize`.
    std::unordered_map<std::string, usize> bone_by_name_;
    std::unordered_map<std::string, usize> joint_by_name_;
    // By added joint.
    std::vector<int> joint_id_;
    // By bone id: the added bone, lambda(i) (-1 for the base) and mu(i).
    std::vector<usize> bone_of_id_;
    std::vector<int> parent_bone_;
    std::vector<std::vector<int>> children_bones_;
    // By joint id, 1 to jointCount(); entry 0 names no joint. The added joint, p(i) and s(i).
    std::vector<Option<usize>> joint_of_id_;
    std::vector<int> pred_bone_of_joint_;
    std::vector<int> succ_bone_of_joint_;
    // By tree joint id.
    std::vector<int> joint_start_index_;
    std::vector<int> joint_config_start_index_;
    std::vector<JointPose> rest_;

    int dof_{0};
    int config_length_{0};
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
