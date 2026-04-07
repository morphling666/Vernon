#ifndef VERNON_SKELETON_H
#define VERNON_SKELETON_H

#include "geometry/surface_mesh/skin.h"
#include <unordered_set>

namespace vernon {

class Scene;

/// Animation skeleton: wraps a JointHierarchy (shared joint tree) and adds
/// scene binding (joint -> Object*, joint -> SkinComponent*) for skinned
/// mesh evaluation.
class Skeleton {
public:
    Skeleton() = default;

    /// Add a joint to the underlying hierarchy.
    /// @param parent_name Name of the parent joint, or "" for a root.
    void addJoint(const std::string &name, const std::string &parent_name = "");

    int jointCount() const;
    int findJoint(const std::string &name) const;
    const std::string &jointName(int index) const;

    JointHierarchy &hierarchy() { return hierarchy_; }
    const JointHierarchy &hierarchy() const { return hierarchy_; }

    /// Connect joint indices to the live scene graph by matching joint names
    /// to scene Object names.
    void bindToScene(Scene *scene);

    utils::Transform3f *getJoint(int joint_index) const;
    const std::unordered_set<SkinComponent *> &skinsForJoint(int joint_index) const;

private:
    JointHierarchy hierarchy_;
    // populated by bindToScene()
    std::vector<utils::Transform3f *> bound_joints_;
    std::vector<std::unordered_set<SkinComponent *>> bound_skins_;
};

} // namespace vernon

#endif
