#include "skin.h"
#include "logger/logger.h"

namespace Vernon {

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
    case ROTATION:
        rotation = trans;
        break;
    case SCALE:
        scale = trans;
        break;
    case TRANSLATION:
        translation = trans;
        break;
    default:
        VernonLogging.getLogger("SkinMesh").VWarning("Unknown transform type");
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

void Skeleton::printHierarchy() { printf("print\n"); }

void Skeleton::set_skeleton(Joint *node) {
    node->parent = NULL;
    printf("chilren number=%lu\n", node->children.size());
}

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

} // namespace Vernon
