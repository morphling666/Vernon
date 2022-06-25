#include "skin.h"
#include <iostream>
using namespace std;
using namespace Eigen;
using namespace glm;

Joint::Joint() {
    parent = NULL;
    node_index = -1;
    rotation = mat4(1.0);
    scale = mat4(1.0);
    translation = mat4(1.0);
    invBindMatrix = mat4(1.0);
    jointMatrix = mat4(1.0);
}

Joint::Joint(int index, Eigen::Matrix4f &mat) {
    node_index = index;
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j)
            invBindMatrix[j][i] = mat(i, j);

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
    invBindMatrix = joint.invBindMatrix;
    jointMatrix = joint.jointMatrix;
    rotation = joint.rotation;
    scale = joint.scale;
    translation = joint.translation;
}

Joint &Joint::operator=(const Joint &joint) {
    node_index = joint.node_index;
    children = joint.children;
    parent = joint.parent;
    invBindMatrix = joint.invBindMatrix;
    jointMatrix = joint.jointMatrix;
    rotation = joint.rotation;
    scale = joint.scale;
    translation = joint.translation;
    return *this;
}

glm::mat4 Joint::TRS() {
    return translation * rotation * scale;
}

glm::mat4 Joint::calcJointMatrix() {
    if(parent == NULL) {
        return mat4(1.0);
    }
    return parent->calcJointMatrix() * TRS();
}

void Joint::setScale(glm::mat4 &s) {
    scale = s;
}

void Joint::setTranslation(glm::mat4 &t) {
    translation = t;
}

void Joint::setRotation(glm::mat4 &r) {
    rotation = r;
}

void Joint::setTransform(glm::mat4 &trans, TransformType type) {
    switch(type) {
    case ROTATION:
        translation *= trans;
        break;
    case SCALE:
        scale *= trans;
        break;
    case TRANSLATION:
        translation *= trans;
        break;
    }
}

void Joint::Scale(glm::mat4 &s) {
    scale *= s;
}

void Joint::Translation(glm::mat4 &t) {
    translation *= t;
}

void Joint::Rotation(glm::mat4 &r) {
    rotation *= r;
}

Skin::Skin()
{

}

Skin::Skin(const Skin &s) {
    joints = s.joints;
    weights = s.weights;
}

Skin &Skin::operator=(const Skin &s) {
    joints = s.joints;
    weights = s.weights;
    return *this;
}

Skeleton::Skeleton() {
    root = NULL;
}

Skeleton::Skeleton(Joint *node) {
    root = node;
}

void Skeleton::insertChildrenJoints(Joint *joint, std::vector<Joint *> &joints) {
    joint->children = joints;
    for(auto &j : joint->children) {
        j->parent = joint;
    }
}

void Skeleton::deleteJoint(Joint *joint) {
    if(!joint->children.size()) {
        delete joint;
        return;
    }
    for(auto &child : joint->children)
        deleteJoint(child);
}

void Skeleton::buildHeirachy() {

}

void Skeleton::printHierarchy() {
    printf("print\n");
}

void Skeleton::calcBindPosMatrix(Joint *joint) {

}

void Skeleton::calcBindPosMatrix() {
    if(!root)
        return;
    calcBindPosMatrix(root);
}

Skeleton::~Skeleton() {
    if(!root)
        return;
    deleteJoint(root);

}
