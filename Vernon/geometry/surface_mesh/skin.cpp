#include "skin.h"
#include "logger/logger.h"

namespace vernon {

Joint::Joint() {
    parent = NULL;
    node_index = -1;
    rotation = Eigen::Matrix4f::Identity();
    scale = Eigen::Matrix4f::Identity();
    translation = Eigen::Matrix4f::Identity();
    bindMatrix = Eigen::Matrix4f::Identity();
    invBindMatrix = Eigen::Matrix4f::Identity();
    jointMatrix = Eigen::Matrix4f::Identity();
    transform = Eigen::Matrix4f::Identity();
}

Joint::Joint(int index, const Eigen::Matrix4f &mat) {
    node_index = index;
    bindMatrix = mat;
    invBindMatrix = mat.inverse();
    transform = Eigen::Matrix4f::Identity();
    rotation = Eigen::Matrix4f::Identity();
    scale = Eigen::Matrix4f::Identity();
    translation = Eigen::Matrix4f::Identity();
    jointMatrix = Eigen::Matrix4f::Identity();
    parent = NULL;
}

Joint::Joint(int index, const Eigen::Matrix4f &mat, const Eigen::Matrix4f &invmat) {
    node_index = index;
    bindMatrix = mat;
    invBindMatrix = invmat;
    transform = Eigen::Matrix4f::Identity();
    rotation = Eigen::Matrix4f::Identity();
    scale = Eigen::Matrix4f::Identity();
    translation = Eigen::Matrix4f::Identity();
    jointMatrix = Eigen::Matrix4f::Identity();
    parent = NULL;
}

Joint::Joint(const Joint &joint) {
    node_index = joint.node_index;
    children = joint.children;
    parent = joint.parent;
    bindMatrix = joint.bindMatrix;
    invBindMatrix = joint.invBindMatrix;
    jointMatrix = joint.jointMatrix;
    rotation = joint.rotation;
    scale = joint.scale;
    translation = joint.translation;
    transform = joint.transform;
}

Joint &Joint::operator=(const Joint &joint) {
    node_index = joint.node_index;
    children = joint.children;
    parent = joint.parent;
    bindMatrix = joint.bindMatrix;
    invBindMatrix = joint.invBindMatrix;
    jointMatrix = joint.jointMatrix;
    rotation = joint.rotation;
    scale = joint.scale;
    translation = joint.translation;
    transform = joint.transform;
    return *this;
}

Eigen::Matrix4f Joint::TRS() {
    // transform = translation * rotation * scale * transform;
    // return transform;
    return translation * rotation * scale;
}

Eigen::Matrix4f Joint::calcJointMatrix() {
    if (parent == NULL) {
        return bindMatrix;
    }
    return parent->calcJointMatrix() * TRS();
    // return TRS();
}

void Joint::setScale(const Eigen::Matrix4f &s) { scale = s; }

void Joint::setTranslation(const Eigen::Matrix4f &t) { translation = t; }

void Joint::setRotation(const Eigen::Matrix4f &r) { rotation = r; }

void Joint::setTransform(const Eigen::Matrix4f &trans, TransformType type) {
    switch (type) {
    case TransformType::Translation:
        rotation = trans;
        break;
    case TransformType::Scale:
        scale = trans;
        break;
    case TransformType::Rotation:
        translation = trans;
        break;
    default:
        VLogging.getLogger("SkinMesh").VWarning("Unknown transform type");
        break;
    }
}

Skin::Skin() {}

Skin::Skin(const Skin &s) {
    joints = s.joints;
    weights = s.weights;
}

Skin &Skin::operator=(const Skin &s) {
    joints = s.joints;
    weights = s.weights;
    return *this;
}

Skeleton::Skeleton() { root = NULL; }

Skeleton::Skeleton(Joint *node) { root = node; }

void Skeleton::insertChildrenJoints(Joint *joint, std::vector<Joint *> &joints) {
    joint->children = joints;
    for (auto &j : joint->children) {
        j->parent = joint;
    }
}

void Skeleton::deleteJoint(Joint *joint) {
    if (!joint->children.size()) {
        delete joint;
        return;
    }
    for (auto &child : joint->children)
        deleteJoint(child);
}

void Skeleton::buildHeirachy() {}

void Skeleton::set_skeleton(Joint *node) { node->parent = NULL; }

void Skeleton::calcBindPosMatrix(Joint *joint) {}

void Skeleton::calcBindPosMatrix() {
    if (!root)
        return;
    calcBindPosMatrix(root);
}

Skeleton::~Skeleton() {
    if (!root)
        return;
    deleteJoint(root);
}

SkinJoint::SkinJoint(i32 id, const Eigen::Matrix4f &inv_bind_pos)
    : id_(id), bind_pos_mat_(inv_bind_pos.inverse()), inv_bind_pos_mat_(inv_bind_pos) {}

Eigen::Matrix4f SkinJoint::trs() const { return translation_ * rotation_ * scale_; }

const Eigen::Matrix4f &SkinJoint::getJointMatrix() const { return joint_mat_; }

SkinSkeleton::SkinSkeleton() {
    joints_.emplace_back(std::make_unique<SkinJoint>());
    idx_offset_map_[-1] = 0;
}

SkinJoint *SkinSkeleton::getJoint(i32 id) {
    auto iter = idx_offset_map_.find(id);
    if (iter != idx_offset_map_.end()) {
        return joints_[idx_offset_map_[id]].get();
    }
    return nullptr;
}

SkinJoint *SkinSkeleton::root() { return joints_[0].get(); }

} // namespace vernon
