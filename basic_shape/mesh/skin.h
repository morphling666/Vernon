#ifndef SKIN_H
#define SKIN_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

enum TransformType { TRANSLATION, SCALE, ROTATION };

struct Joint {
    Joint();
    Joint(int index, Eigen::Matrix4f &mat);
    Joint(const Joint &joint);
    Joint &operator=(const Joint &joint);
    glm::mat4 TRS();
    void setScale(glm::mat4 &s);
    void setTranslation(glm::mat4 &t);
    void setRotation(glm::mat4 &r);
    void setTransform(glm::mat4 &trans, TransformType type);
    void Scale(glm::mat4 &s);
    void Translation(glm::mat4 &t);
    void Rotation(glm::mat4 &r);

    glm::mat4 calcJointMatrix();
    std::vector<Joint *> children;
    Joint *parent;
    int node_index;
    glm::mat4 translation;
    glm::mat4 rotation;
    glm::mat4 scale;
    glm::mat4 jointMatrix;
    glm::mat4 invBindMatrix;
};

class Skin
{
public:
    Skin();
    Skin(const Skin &s);
    Skin &operator=(const Skin &s);
    std::vector<Joint *> joints;
    std::vector<float> weights;
};

class Skeleton {
public:
    Skeleton();
    Skeleton(Joint *node);
    void insertChildrenJoints(Joint *joint, std::vector<Joint *> &joints);
    void deleteJoint(Joint *joint);
    void buildHeirachy();
    void printHierarchy();
    void calcBindPosMatrix();
    void calcBindPosMatrix(Joint *joint);
    ~Skeleton();
    Joint *root;
};

#endif // SKIN_H
