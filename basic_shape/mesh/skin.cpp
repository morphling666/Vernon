#include "skin.h"
using namespace std;
using namespace Eigen;
using namespace glm;

Joint::Joint() {
    parent = NULL;
    scale = Vector3f(1.0, 1.0, 1.0);
    translation.setZero();
    rotation.setIdentity();
}

glm::mat4 Joint::calcTransformMatrix() {
    if(parent == NULL) {
        return mat4(1.0);
    }
    Matrix3f rot = rotation.toRotationMatrix();
    mat4 rotate_mat(1.0);
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j)
            rotate_mat[i][j] = rot(j, i);
    }
    mat4 translate_mat(1.0);
    translate_mat = translate(translate_mat, vec3(translation.x(), translation.y(), translation.z()));
    mat4 scale_mat(1.0);
    scale_mat = glm::scale(scale_mat, vec3(scale.x(), scale.y(), scale.z()));

    return translate_mat * rotate_mat * scale_mat * parent->calcTransformMatrix();
}

Skin::Skin()
{

}

Skeleton::Skeleton() {
    root = NULL;
}

void Skeleton::deleteJoint(Joint *joint) {
    if(!joint->children.size())
        delete joint;
    for(auto &child : joint->children)
        deleteJoint(child);
}

void Skeleton::buildHeirachy() {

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
