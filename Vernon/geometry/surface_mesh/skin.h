#ifndef VERNON_SKIN_H
#define VERNON_SKIN_H

#include "utils/types.h"
#include <Eigen/Eigen>
#include <memory>
#include <unordered_map>
#include <vector>

namespace vernon {

enum TransformType { Translation, Scale, Rotation };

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
    void calcBindPosMatrix();
    void calcBindPosMatrix(Joint *joint);
    ~Skeleton();
    Joint *root;
};

/// \brief skin joint, TODO: inherit Transform3f will be better
class SkinJoint {
public:
    SkinJoint() = default;
    // Joint(index, invbindPosMatrix)
    SkinJoint(i32 id, const Eigen::Matrix4f &inv_bind_pos);
    /// \brief translate*roation*scale
    Eigen::Matrix4f trs() const;

    const Eigen::Matrix4f &getJointMatrix() const;

private:
    std::vector<SkinJoint *> children_;
    SkinJoint *parent_{nullptr};
    i32 id_{-1};
    Eigen::Matrix4f translation_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f rotation_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f scale_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f joint_mat_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f bind_pos_mat_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f inv_bind_pos_mat_{Eigen::Matrix4f::Identity()};
};

class SkinSkeleton {
public:
    SkinSkeleton();
    template <typename... Args> SkinJoint *addJoint(Args &&...args) {
        auto &joint = joints_.emplace_back(std::make_unique<SkinJoint>(std::forward<Args>(args)...));
        idx_offset_map_[joint->id] = joints_.size() - 1;
        return joint.get();
    }
    SkinJoint *getJoint(i32 id);
    SkinJoint *root();

private:
    std::vector<std::unique_ptr<SkinJoint>> joints_;
    std::unordered_map<i32, usize> idx_offset_map_;
};

} // namespace vernon

#endif // SKIN_H
