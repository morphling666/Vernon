#ifndef SKIN_H
#define SKIN_H

#include <eigen3/Eigen/Eigen>

namespace Vernon {

enum TransformType { TRANSLATION, SCALE, ROTATION };

struct Joint {
    Joint();
    // Joint(index, bindMatrix)
    Joint(int index, const Eigen::Matrix4f &mat);
    // bind invbind
    Joint(int index, const Eigen::Matrix4f &mat, const Eigen::Matrix4f &invmat);
    Joint(const Joint &joint);
    Joint &operator=(const Joint &joint);
    Eigen::Matrix4f TRS();
    void setScale(const Eigen::Matrix4f &s);
    void setTranslation(const Eigen::Matrix4f &t);
    void setRotation(const Eigen::Matrix4f &r);
    void setTransform(const Eigen::Matrix4f &trans, TransformType type);
    void Scale(const Eigen::Matrix4f &s);
    void Translation(const Eigen::Matrix4f &t);
    void Rotation(const Eigen::Matrix4f &r);

    Eigen::Matrix4f calcJointMatrix();
    std::vector<Joint *> children;
    Joint *parent;
    int node_index;
    Eigen::Matrix4f translation;
    Eigen::Matrix4f rotation;
    Eigen::Matrix4f scale;
    Eigen::Matrix4f transform;
    Eigen::Matrix4f jointMatrix;
    Eigen::Matrix4f bindMatrix;
    Eigen::Matrix4f invBindMatrix;
};

class Skin {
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
    void set_skeleton(Joint *node);
    void insertChildrenJoints(Joint *joint, std::vector<Joint *> &joints);
    void deleteJoint(Joint *joint);
    void buildHeirachy();
    void printHierarchy();
    void calcBindPosMatrix();
    void calcBindPosMatrix(Joint *joint);
    ~Skeleton();
    Joint *root;
};

} // namespace Vernon

#endif // SKIN_H
