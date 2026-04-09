#include "kinematic_graph.h"
#include "logger/logger.h"
#include "scene/object.h"

namespace vernon {
namespace physics {
namespace kinematics {

KinematicGraph::KinematicGraph() {}

void KinematicGraph::addBone(Object *obj) {
    const std::string &name = obj->name();
    connect_graph_.addNode(name);
    bones_[name] = obj;
}

void KinematicGraph::addBone(const std::string &name) {
    connect_graph_.addNode(name);
    bones_[name] = nullptr;
}

void KinematicGraph::addJoint(const std::string &parent_bone, const std::string &child_bone,
                              std::unique_ptr<JointParam> param, Object *joint_obj) {
    const std::string &joint_name = joint_obj->name();
    if (connect_graph_.node(child_bone) && connect_graph_.node(child_bone)->in_degree >= 1) {
        chord_joints_.insert(joint_name);
    } else {
        connect_graph_.addEdge(parent_bone, child_bone, joint_name);
    }
    JointNode node;
    node.param = std::move(param);
    node.joint_obj = joint_obj;
    node.parent_bone_name = parent_bone;
    node.child_bone_name = child_bone;
    joints_[joint_name] = std::move(node);
}

void KinematicGraph::numbering() {
    int bone_idx = 0;
    bone_index_.clear();
    bone_name_index_.clear();

    connect_graph_.DFS("world", [&](utils::GraphNode<std::string> *node) {
        int id = bone_idx++;
        bone_index_[id] = node->identifier;
        bone_name_index_[node->identifier] = id;

        if (connect_graph_.node(node->identifier)->in_degree) {
            const std::string &j_name =
                connect_graph_.edge(connect_graph_.pred(node->identifier).begin()->first, node->identifier)->attr;
            joints_[j_name].id = id;
            joint_index_[id] = j_name;
        }
    });

    // Chord joints
    int j_id = static_cast<int>(bones_.size());
    for (auto &chord : chord_joints_) {
        joints_[chord].id = j_id;
        joint_index_[j_id] = chord;
        ++j_id;
    }

    // update parent-children relation
    for (auto &node : connect_graph_.nodes()) {
        int link_id = bone_name_index_[node.second->identifier];
        for (auto &succ_node : connect_graph_.succ(node.first)) {
            children_bones_[link_id].emplace_back(bone_name_index_[succ_node.first]);
        }
        for (auto &pred_node : connect_graph_.pred(node.first)) {
            parent_bone_[link_id] = bone_name_index_[pred_node.first];
        }
    }
    // update joint succ/pred link info
    for (auto &kv : joints_) {
        int jid = kv.second.id;
        pred_bone_of_joint_[jid] = bone_name_index_[kv.second.parent_bone_name];
        succ_bone_of_joint_[jid] = bone_name_index_[kv.second.child_bone_name];
    }
    // update link path to root
    for (auto it = bones_.begin(); it != bones_.end(); ++it) {
        std::string cur_name = it->first;
        int link_id = bone_name_index_[it->first];
        while (connect_graph_.node(cur_name)->in_degree) {
            path_joints_[link_id].emplace_back(bone_name_index_[cur_name]);
            cur_name = connect_graph_.pred(cur_name).begin()->second->identifier;
        }
    }
}

void KinematicGraph::buildMetaData() {
    int num_bones = boneCount();
    int num_joints = static_cast<int>(joints_.size());

    // Compute DOF, config_length, and joint start indices
    dof_ = 0;
    config_length_ = 0;
    joint_start_index_.resize(num_bones, 0);
    joint_config_start_index_.resize(num_bones, 0);
    rest_origin_.resize(num_bones);
    rest_orient_.resize(num_bones);

    int dof_idx = 0;
    int config_idx = 0;
    for (int i = 1; i < num_bones; ++i) {
        joint_start_index_[i] = dof_idx;
        joint_config_start_index_[i] = config_idx;
        const std::string &j_name = joint_index_[i];
        const JointParam *jp = joints_[j_name].param.get();
        dof_idx += jp->dof();
        config_idx += jp->configLength();
    }
    dof_ = dof_idx;
    config_length_ = config_idx;

    // Compute rest transforms from current Object frames
    for (int i = 1; i < num_bones; ++i) {
        int parent_idx = parent_bone_[i];
        const std::string &j_name = joint_index_[i];
        Object *joint_obj = joints_[j_name].joint_obj;

        utils::Frame3f parent_frame;
        if (parent_idx > 0) {
            const std::string &parent_j_name = joint_index_[parent_idx];
            Object *parent_joint_obj = joints_[parent_j_name].joint_obj;
            parent_frame = parent_joint_obj->restFrame();
        }

        const utils::Frame3f &joint_frame = joint_obj->restFrame();

        rest_origin_[i] = parent_frame.mapFromWorldToLocalPosition(joint_frame.worldOrigin()).cast<double>();
        for (int dim = 0; dim < 3; ++dim) {
            rest_orient_[i].col(dim) =
                parent_frame.mapFromWorldToLocalVector(joint_frame.worldAxis(dim)).cast<double>();
        }
    }
}

void KinematicGraph::finalize() {
    // assign ids to bones and joints
    numbering();

    buildMetaData();
}

Object *KinematicGraph::getBoneById(int id) const {
    auto iter = bone_index_.find(id);
    if (iter != bone_index_.end()) {
        return bones_.at(bone_index_.at(id));
    }
    return nullptr;
}

Object *KinematicGraph::getBoneByName(const std::string &name) const {
    auto iter = bone_name_index_.find(name);
    if (iter == bone_name_index_.end()) {
        return nullptr;
    }
    return getBoneById(iter->second);
}

const std::string &KinematicGraph::boneName(int id) const { return bone_index_.at(id); }

const std::string &KinematicGraph::jointName(int id) const { return joint_index_.at(id); }

int KinematicGraph::getJointId(const std::string &name) const {
    auto iter = joints_.find(name);
    if (iter == joints_.end()) {
        return -1;
    }
    return iter->second.id;
}

Object *KinematicGraph::getJointById(int id) const {
    auto iter = joint_index_.find(id);
    if (iter == joint_index_.end()) {
        return nullptr;
    }
    return joints_.at(iter->second).joint_obj;
}

const JointParam *KinematicGraph::getJointParamById(int id) const {
    auto iter = joint_index_.find(id);
    if (iter == joint_index_.end()) {
        return nullptr;
    }
    return joints_.at(iter->second).param.get();
}

int KinematicGraph::parentBone(int bone_id) const {
    auto iter = parent_bone_.find(bone_id);
    if (iter == parent_bone_.end()) {
        return -1;
    }
    return iter->second;
}

const std::vector<int> &KinematicGraph::childBones(int bone_id) const { return children_bones_.at(bone_id); }

int KinematicGraph::predBoneOfJoint(int joint_id) const {
    auto it = pred_bone_of_joint_.find(joint_id);
    if (it == pred_bone_of_joint_.end()) {
        return -1;
    }
    return it->second;
}

int KinematicGraph::succBoneOfJoint(int joint_id) const {
    auto it = succ_bone_of_joint_.find(joint_id);
    if (it == succ_bone_of_joint_.end()) {
        return -1;
    }
    return it->second;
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

void KinematicGraph::resetToRestFrame(utils::Transform3f *obj) {
    if (obj != nullptr) {
        obj->frame() = obj->restFrame();
        for (auto &child : obj->children()) {
            resetToRestFrame(child);
        }
    }
}

void KinematicGraph::reset() {
    Object *base_link = getBoneById(0);
    if (base_link) {
        base_link->frame() = base_link->restFrame();
    }
    Object *base_joint = getJointById(1);
    resetToRestFrame(base_joint);
    base_joint->updateSelfAndSubTreeFrame(utils::FrameUpdateRule::KeepWorldFrame);
}

void KinematicGraph::updateConfiguration(const Eigen::VectorXd &gv, const Eigen::VectorXd &q) {
    // reset to rest frame
    reset();
    // Apply configuration to each joint
    int bone_num = bones_.size();
    for (int j_id = 1; j_id < bone_num; ++j_id) {
        int config_idx = joint_config_start_index_[j_id];
        Object *joint_obj = getJointById(j_id);
        const JointParam *jp = getJointParamById(j_id);
        switch (jp->type()) {
        case JointParamType::Revolute:
        case JointParamType::Continuous: {
            Eigen::Vector3f axis;
            if (jp->type() == JointParamType::Revolute)
                axis = static_cast<const RevoluteJointParam *>(jp)->axis();
            else
                axis = static_cast<const ContinuousJointParam *>(jp)->axis();
            joint_obj->rotate(q(config_idx), axis);
            break;
        }
        case JointParamType::Prismatic: {
            auto *pp = static_cast<const PrismaticJointParam *>(jp);
            joint_obj->translate(q(config_idx) * pp->axis());
            break;
        }
        case JointParamType::Spherical: {
            Eigen::Quaternionf orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            const Eigen::Matrix3f Rq = orient.toRotationMatrix();
            joint_obj->rotate(Rq);
            break;
        }
        case JointParamType::Floating: {
            Eigen::Quaternionf orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
            transform.block<3, 3>(0, 0) = orient.toRotationMatrix();
            transform.block<3, 1>(0, 3) = q.segment<3>(config_idx + 4).cast<float>();
            joint_obj->homogeneousTransform(transform);
            break;
        }
        case JointParamType::Fixed:
        case JointParamType::Planar:
            break;
        }
    }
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
        Object *joint_obj = getJointById(j_id);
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
