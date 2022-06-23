#ifndef SKIN_H
#define SKIN_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

struct Joint {
    Joint();
    glm::mat4 calcTransformMatrix();
    std::vector<Joint *> children;
    Joint *parent;
    Eigen::Vector3f position;
    Eigen::Vector3f scale;
    Eigen::Vector3f translation;
    Eigen::Quaternionf rotation;
    Eigen::Matrix4f bindPosMatrix;
    Eigen::Matrix4f invBindPosMatrix;
};

class Skin
{
public:
    Skin();
    std::vector<Joint *> joints;
    std::vector<float> weights;
};

class Skeleton {
public:
    Skeleton();
    void deleteJoint(Joint *joint);
    void buildHeirachy();
    void calcBindPosMatrix();
    void calcBindPosMatrix(Joint *joint);
    ~Skeleton();
    Joint *root;
};

#endif // SKIN_H
