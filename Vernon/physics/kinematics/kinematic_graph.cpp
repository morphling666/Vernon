#include "kinematic_graph.h"
#include "utils/format.hpp"

#include <algorithm>
#include <unordered_set>

namespace vernon {
namespace physics {
namespace kinematics {
namespace {

utils::Rotation<f64, 3> rotationOf(const Eigen::Quaterniond &orientation) {
    return utils::Rotation<f64, 3>::from(orientation.normalized().toRotationMatrix())
        .expect("a unit quaternion is a rotation");
}

JointPose poseOf(const utils::Rotation<f64, 3> &rotation, const Eigen::Vector3d &translation) {
    return JointPose::from(rotation, translation).expect("a joint motion is finite");
}

} // namespace

void KinematicGraph::addBone(const std::string &name, const Eigen::Vector3d &origin) {
    bones_.push_back({name, origin});
}

void KinematicGraph::addJoint(const std::string &name, const std::string &parent_bone, const std::string &child_bone,
                              JointParam param, const JointPose &rest) {
    joints_.push_back({name, parent_bone, child_bone, std::move(param), rest});
}

std::vector<std::string> KinematicGraph::unjointedBones() const {
    std::unordered_set<std::string> moved;
    for (const Joint &joint : joints_) {
        moved.insert(joint.child_bone);
    }
    std::vector<std::string> unjointed;
    for (usize bone = 1; bone < bones_.size(); ++bone) {
        if (moved.count(bones_[bone].name) == 0) {
            unjointed.push_back(bones_[bone].name);
        }
    }
    return unjointed;
}

Result<Unit, std::string> KinematicGraph::numbering() {
    if (bones_.empty()) {
        return Err(std::string("a kinematic graph needs a base bone"));
    }
    bone_by_name_.clear();
    for (usize bone = 0; bone < bones_.size(); ++bone) {
        if (!bone_by_name_.emplace(bones_[bone].name, bone).second) {
            return Err("two bones are named '" + bones_[bone].name + "'");
        }
    }
    joint_by_name_.clear();
    for (usize joint = 0; joint < joints_.size(); ++joint) {
        if (!joint_by_name_.emplace(joints_[joint].name, joint).second) {
            return Err("two joints are named '" + joints_[joint].name + "'");
        }
    }

    // By added joint, its parent and child bones; by added bone, its tree joint and the tree joints out of it.
    std::vector<std::pair<usize, usize>> ends(joints_.size());
    std::vector<Option<usize>> tree_joint(bones_.size());
    std::vector<std::vector<usize>> tree_joints_out(bones_.size());
    std::vector<usize> chords;
    for (usize joint = 0; joint < joints_.size(); ++joint) {
        const auto parent = bone_by_name_.find(joints_[joint].parent_bone);
        const auto child = bone_by_name_.find(joints_[joint].child_bone);
        if (parent == bone_by_name_.end() || child == bone_by_name_.end()) {
            return Err("joint '" + joints_[joint].name + "' names a bone the graph lacks");
        }
        if (child->second == 0) {
            return Err("joint '" + joints_[joint].name + "' moves the base bone '" + bones_[0].name + "'");
        }
        ends[joint] = {parent->second, child->second};
        if (tree_joint[child->second]) {
            chords.push_back(joint);
        } else {
            tree_joint[child->second] = joint;
            tree_joints_out[parent->second].push_back(joint);
        }
    }

    // Every bone has at most one tree joint and the base none, so what the base reaches through them is a tree.
    std::vector<int> bone_id(bones_.size(), -1);
    bone_of_id_.clear();
    std::vector<usize> pending{0};
    while (!pending.empty()) {
        const usize bone = pending.back();
        pending.pop_back();
        bone_id[bone] = static_cast<int>(bone_of_id_.size());
        bone_of_id_.push_back(bone);
        const std::vector<usize> &out = tree_joints_out[bone];
        for (auto joint = out.rbegin(); joint != out.rend(); ++joint) {
            pending.push_back(ends[*joint].second);
        }
    }
    for (usize bone = 0; bone < bones_.size(); ++bone) {
        if (bone_id[bone] < 0) {
            return Err("bone '" + bones_[bone].name + "' is not joined to the base bone '" + bones_[0].name + "'");
        }
    }

    joint_id_.assign(joints_.size(), 0);
    joint_of_id_.assign(joints_.size() + 1, Option<usize>{});
    for (usize id = 1; id < bone_of_id_.size(); ++id) {
        const usize joint = *tree_joint[bone_of_id_[id]];
        joint_id_[joint] = static_cast<int>(id);
        joint_of_id_[id] = joint;
    }
    for (usize chord = 0; chord < chords.size(); ++chord) {
        const usize id = bone_of_id_.size() + chord;
        joint_id_[chords[chord]] = static_cast<int>(id);
        joint_of_id_[id] = chords[chord];
    }

    parent_bone_.assign(bones_.size(), -1);
    children_bones_.assign(bones_.size(), {});
    for (usize id = 0; id < bone_of_id_.size(); ++id) {
        const usize bone = bone_of_id_[id];
        if (tree_joint[bone]) {
            parent_bone_[id] = bone_id[ends[*tree_joint[bone]].first];
        }
        for (const usize joint : tree_joints_out[bone]) {
            children_bones_[id].push_back(bone_id[ends[joint].second]);
        }
    }
    pred_bone_of_joint_.assign(joints_.size() + 1, -1);
    succ_bone_of_joint_.assign(joints_.size() + 1, -1);
    for (usize joint = 0; joint < joints_.size(); ++joint) {
        pred_bone_of_joint_[joint_id_[joint]] = bone_id[ends[joint].first];
        succ_bone_of_joint_[joint_id_[joint]] = bone_id[ends[joint].second];
    }
    return Ok(unit);
}

void KinematicGraph::buildMetaData() {
    const int num_bones = boneCount();
    joint_start_index_.assign(num_bones, 0);
    joint_config_start_index_.assign(num_bones, 0);
    rest_.assign(num_bones, JointPose{});

    int dof_idx = 0;
    int config_idx = 0;
    for (int i = 1; i < num_bones; ++i) {
        joint_start_index_[i] = dof_idx;
        joint_config_start_index_[i] = config_idx;
        const Joint &joint = joints_[*joint_of_id_[i]];
        dof_idx += joint.param.dof();
        config_idx += joint.param.configLength();
        rest_[i] = joint.rest;
    }
    dof_ = dof_idx;
    config_length_ = config_idx;
}

Result<Unit, std::string> KinematicGraph::finalize() {
    if (auto numbered = numbering(); numbered.is_err()) {
        return numbered;
    }
    buildMetaData();
#ifndef NDEBUG
    if (auto valid = validate(); !valid) {
        VERNON_PANIC("KinematicGraph::finalize broke its numbering: {}", valid.unwrap_err());
    }
#endif
    return Ok(unit);
}

Result<Unit, std::string> KinematicGraph::validate() const {
    const usize bones = bones_.size();
    const usize joints = joints_.size();
    if (bone_of_id_.size() != bones || parent_bone_.size() != bones || children_bones_.size() != bones ||
        joint_id_.size() != joints || joint_of_id_.size() != joints + 1 || pred_bone_of_joint_.size() != joints + 1 ||
        succ_bone_of_joint_.size() != joints + 1 || joint_start_index_.size() != bones ||
        joint_config_start_index_.size() != bones || rest_.size() != bones) {
        return Err(std::string("the tables are not sized to the bones and joints"));
    }
    if (bones == 0 || bone_of_id_[0] != 0 || parent_bone_[0] != -1) {
        return Err(std::string("bone 0 is not the base, the first bone added"));
    }
    std::vector<bool> numbered(bones, false);
    for (const usize bone : bone_of_id_) {
        if (bone >= bones || numbered[bone]) {
            return Err(std::string("the bone ids do not number every added bone once"));
        }
        numbered[bone] = true;
    }
    if (joint_of_id_[0]) {
        return Err(std::string("id 0 names a joint"));
    }
    for (usize joint = 0; joint < joints; ++joint) {
        const int id = joint_id_[joint];
        if (id < 1 || id > static_cast<int>(joints) || !joint_of_id_[id] || *joint_of_id_[id] != joint) {
            return Err("joint '" + joints_[joint].name + "' and its id do not map to each other");
        }
        const auto parent = bone_by_name_.find(joints_[joint].parent_bone);
        const auto child = bone_by_name_.find(joints_[joint].child_bone);
        const auto isBone = [&](int bone) { return bone >= 0 && bone < static_cast<int>(bones); };
        if (parent == bone_by_name_.end() || child == bone_by_name_.end() || !isBone(pred_bone_of_joint_[id]) ||
            !isBone(succ_bone_of_joint_[id]) || bone_of_id_[pred_bone_of_joint_[id]] != parent->second ||
            bone_of_id_[succ_bone_of_joint_[id]] != child->second) {
            return Err("joint '" + joints_[joint].name + "' does not join the bones it names");
        }
    }
    usize children = 0;
    for (usize id = 1; id < bones; ++id) {
        const int parent = parent_bone_[id];
        if (parent < 0 || parent >= static_cast<int>(id)) {
            return Err("bone '" + boneName(static_cast<int>(id)) + "' is numbered before its parent");
        }
        if (pred_bone_of_joint_[id] != parent || succ_bone_of_joint_[id] != static_cast<int>(id)) {
            return Err("bone '" + boneName(static_cast<int>(id)) + "' is not moved by the tree joint of its id");
        }
        const std::vector<int> &siblings = children_bones_[parent];
        if (std::find(siblings.begin(), siblings.end(), static_cast<int>(id)) == siblings.end()) {
            return Err("bone '" + boneName(static_cast<int>(id)) + "' is missing from its parent's children");
        }
        children += children_bones_[id].size();
    }
    if (children + children_bones_[0].size() != bones - 1) {
        return Err(std::string("the children lists hold bones other than the non-base ones"));
    }
    int dof = 0;
    int config = 0;
    for (usize id = 1; id < bones; ++id) {
        if (joint_start_index_[id] != dof || joint_config_start_index_[id] != config) {
            return Err("the state of joint '" + jointName(static_cast<int>(id)) +
                       "' does not follow its predecessor's");
        }
        const JointParam &param = joints_[*joint_of_id_[id]].param;
        dof += param.dof();
        config += param.configLength();
    }
    if (dof != dof_ || config != config_length_) {
        return Err(std::string("the degrees of freedom or the configuration length are not the tree joints' sum"));
    }
    return Ok(unit);
}

const std::string &KinematicGraph::boneName(int id) const { return bones_.at(bone_of_id_.at(id)).name; }

const Eigen::Vector3d &KinematicGraph::boneOrigin(int id) const { return bones_.at(bone_of_id_.at(id)).origin; }

const std::string &KinematicGraph::jointName(int id) const { return joints_.at(*joint_of_id_.at(id)).name; }

int KinematicGraph::getJointId(const std::string &name) const {
    const auto found = joint_by_name_.find(name);
    return found == joint_by_name_.end() ? -1 : joint_id_[found->second];
}

const JointParam *KinematicGraph::getJointParamById(int id) const {
    if (id < 0 || id >= static_cast<int>(joint_of_id_.size()) || !joint_of_id_[id]) {
        return nullptr;
    }
    return &joints_[*joint_of_id_[id]].param;
}

int KinematicGraph::parentBone(int bone_id) const {
    return bone_id < 0 || bone_id >= static_cast<int>(parent_bone_.size()) ? -1 : parent_bone_[bone_id];
}

const std::vector<int> &KinematicGraph::childBones(int bone_id) const { return children_bones_.at(bone_id); }

int KinematicGraph::predBoneOfJoint(int joint_id) const {
    return joint_id < 0 || joint_id >= static_cast<int>(pred_bone_of_joint_.size()) ? -1
                                                                                    : pred_bone_of_joint_[joint_id];
}

int KinematicGraph::succBoneOfJoint(int joint_id) const {
    return joint_id < 0 || joint_id >= static_cast<int>(succ_bone_of_joint_.size()) ? -1
                                                                                    : succ_bone_of_joint_[joint_id];
}

std::pair<int, int> KinematicGraph::stateOffset(int joint_id) const {
    return {joint_config_start_index_[joint_id], joint_start_index_[joint_id]};
}

physics::IKResult<double> KinematicGraph::forwardKinematics(const Eigen::VectorXd &q, const Eigen::VectorXd &gv) const {
    int num_bones = boneCount();
    physics::IKResult<double> result(num_bones, dof_);
    result.tau.setZero();
    result.v[0].setZero();

    for (int i = 1; i < num_bones; ++i) {
        int start_idx = joint_start_index_[i];
        result.joint_param[i] = calcJointKinematics<double>(i, q, gv);
        physics::JointKinematics<double> &jp = result.joint_param[i];

        int parent_idx = parentBone(i);
        int dof = getJointParamById(i)->dof();

        // Featherstone: X[λ(i)][i] = XJ(q_i) * XT(i)
        result.X[parent_idx][i] = jp.XJ * treeTransform<double>(i);
        result.X[i][parent_idx] = spatialTransformReverse<double>(result.X[parent_idx][i]);
        if (parent_idx) {
            result.X[0][i] = result.X[parent_idx][i] * result.X[0][parent_idx];
            result.X[i][0] = spatialTransformReverse<double>(result.X[0][i]);
        }

        result.v[i] = result.X[parent_idx][i] * result.v[parent_idx] + jp.vJ;

        // Jacobian computation
        result.Jacobi[i].block(0, start_idx, 6, dof) = jp.S;
        int p = parent_idx;
        while (p) {
            int p_start = joint_start_index_[p];
            int p_dof = getJointParamById(p)->dof();
            result.X[p][i] = result.X[0][i] * result.X[p][0];
            result.Jacobi[i].block(0, p_start, 6, p_dof) = result.X[p][i] * result.joint_param[p].S;
            p = parentBone(p);
        }
    }
    return result;
}

JointPose KinematicGraph::motion(int joint_id, const Eigen::VectorXd &q) const {
    const int config_idx = joint_config_start_index_[joint_id];
    const JointParam *jp = getJointParamById(joint_id);
    switch (jp->type()) {
    case JointParamType::Revolute:
    case JointParamType::Continuous: {
        const Eigen::Vector3d axis = jp->type() == JointParamType::Revolute
                                         ? jp->as<RevoluteJointParam>()->axis().cast<double>()
                                         : jp->as<ContinuousJointParam>()->axis().cast<double>();
        return poseOf(rotationOf(Eigen::Quaterniond(Eigen::AngleAxisd(q(config_idx), axis))), Eigen::Vector3d::Zero());
    }
    case JointParamType::Prismatic: {
        const Eigen::Vector3d axis = jp->as<PrismaticJointParam>()->axis().cast<double>();
        return poseOf({}, q(config_idx) * axis);
    }
    case JointParamType::Spherical:
    case JointParamType::Floating: {
        const Eigen::Quaterniond orientation(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
        const Eigen::Vector3d translation = jp->type() == JointParamType::Floating
                                                ? Eigen::Vector3d(q.segment<3>(config_idx + 4))
                                                : Eigen::Vector3d::Zero();
        return poseOf(rotationOf(orientation), translation);
    }
    case JointParamType::Fixed:
    case JointParamType::Planar:
        break;
    }
    return {};
}

Eigen::VectorXd KinematicGraph::restConfiguration() const {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(config_length_);
    for (int j_id = 1; j_id < boneCount(); ++j_id) {
        const JointParamType type = getJointParamById(j_id)->type();
        if (type == JointParamType::Spherical || type == JointParamType::Floating) {
            q(joint_config_start_index_[j_id]) = 1.0;
        }
    }
    return q;
}

std::vector<JointPose> KinematicGraph::localPoses(const Eigen::VectorXd &q) const {
    std::vector<JointPose> poses(boneCount());
    for (int j_id = 1; j_id < boneCount(); ++j_id) {
        poses[j_id] = rest_[j_id] * motion(j_id, q);
    }
    return poses;
}

std::vector<JointPose> KinematicGraph::basePoses(const Eigen::VectorXd &q) const {
    std::vector<JointPose> poses = localPoses(q);
    // Bones are numbered parents first, so a bone's parent is already composed.
    for (int j_id = 1; j_id < boneCount(); ++j_id) {
        poses[j_id] = poses[parentBone(j_id)] * poses[j_id];
    }
    return poses;
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> KinematicGraph::integration(const Eigen::VectorXd &q,
                                                                        const Eigen::VectorXd &gv,
                                                                        const Eigen::VectorXd &dq, double dt) const {
    Eigen::VectorXd next_q = q;
    Eigen::VectorXd next_gv = gv;
    // effective joints are [1, NB), [NB, Nj) joints are constraints
    int bone_num = bones_.size();
    for (int j_id = 1; j_id < bone_num; ++j_id) {
        int config_idx = joint_config_start_index_[j_id];
        const JointParam *jp = getJointParamById(j_id);
        int start_idx = joint_start_index_[j_id];

        switch (jp->type()) {
        case JointParamType::Spherical: {
            Eigen::Vector3d delta_w = dq.segment<3>(start_idx);
            Eigen::Quaterniond orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix3d cur_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) += delta_w;
            Eigen::Vector3d angular_velocity = cur_rot * next_gv.segment<3>(start_idx);
            Eigen::Quaterniond omega(0, angular_velocity.x(), angular_velocity.y(), angular_velocity.z());
            Eigen::Quaterniond orient_dot(0.5 * (omega * orient).coeffs());
            orient.coeffs() += dt * orient_dot.coeffs();
            orient.normalize();
            next_q(config_idx) = orient.w();
            next_q(config_idx + 1) = orient.x();
            next_q(config_idx + 2) = orient.y();
            next_q(config_idx + 3) = orient.z();
            Eigen::Matrix3d new_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) = new_rot.transpose() * angular_velocity;
            break;
        }
        case JointParamType::Floating: {
            Eigen::Vector3d delta_w = dq.segment<3>(start_idx);
            Eigen::Vector3d delta_v = dq.segment<3>(start_idx + 3);
            Eigen::Quaterniond orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix3d cur_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) += delta_w;
            next_gv.segment<3>(start_idx + 3) += delta_v;
            Eigen::Vector3d angular_velocity = cur_rot * next_gv.segment<3>(start_idx);
            Eigen::Vector3d linear_velocity = cur_rot * next_gv.segment<3>(start_idx + 3);
            Eigen::Quaterniond omega(0, angular_velocity.x(), angular_velocity.y(), angular_velocity.z());
            Eigen::Quaterniond orient_dot(0.5 * (omega * orient).coeffs());
            orient.coeffs() += dt * orient_dot.coeffs();
            orient.normalize();
            next_q(config_idx) = orient.w();
            next_q(config_idx + 1) = orient.x();
            next_q(config_idx + 2) = orient.y();
            next_q(config_idx + 3) = orient.z();
            Eigen::Matrix3d new_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) = new_rot.transpose() * angular_velocity;
            next_gv.segment<3>(start_idx + 3) = new_rot.transpose() * linear_velocity;
            next_q.segment<3>(config_idx + 4) += (linear_velocity * dt);
            break;
        }
        default: {
            int dof = jp->dof();
            if (dof > 0) {
                next_gv.segment(start_idx, dof) += dq.segment(start_idx, dof);
                next_q.segment(config_idx, dof) += next_gv.segment(start_idx, dof) * dt;
            }
            break;
        }
        }
    }
    return {next_gv, next_q};
}

} // namespace kinematics
} // namespace physics
} // namespace vernon
