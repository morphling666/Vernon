#include "skin.h"
#include <iostream>
using namespace std;
using namespace Eigen;
using namespace glm;

namespace Vernon {

Joint::Joint() {
    parent = NULL;
    node_index = -1;
    rotation = mat4(1.0);
    scale = mat4(1.0);
    translation = mat4(1.0);
    bindMatrix = mat4(1.0);
    invBindMatrix = mat4(1.0);
    jointMatrix = mat4(1.0);
    transform = mat4(1.0);
}

Joint::Joint(int index, glm::mat4 &mat) {
    node_index = index;
    bindMatrix = mat;
    invBindMatrix = glm::inverse(mat);
    transform = mat4(1.0);
    rotation = mat4(1.0);
    scale = mat4(1.0);
    translation = mat4(1.0);
    jointMatrix = mat4(1.0);
    parent = NULL;
}

Joint::Joint(int index, glm::mat4 &mat, glm::mat4 &invmat) {
    node_index = index;
    bindMatrix = mat;
    invBindMatrix = invmat;
    transform = mat4(1.0);
    rotation = mat4(1.0);
    scale = mat4(1.0);
    translation = mat4(1.0);
    jointMatrix = mat4(1.0);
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

glm::mat4 Joint::TRS() {
    // transform = translation * rotation * scale * transform;
    // return transform;
    return translation * rotation * scale;
}

glm::mat4 Joint::calcJointMatrix() {
    if (parent == NULL) {
        return bindMatrix;
    }
    return parent->calcJointMatrix() * TRS();
    // return TRS();
}

void Joint::setScale(glm::mat4 &s) { scale = s; }

void Joint::setTranslation(glm::mat4 &t) { translation = t; }

void Joint::setRotation(glm::mat4 &r) { rotation = r; }

void Joint::setTransform(glm::mat4 &trans, TransformType type) {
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
        cout << "unkonwn type" << endl;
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
