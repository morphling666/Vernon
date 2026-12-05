#ifndef SKELETON_H
#define SKELETON_H

#include "kinematic_graph.h"
#include "physics/body_inertia.h"

namespace vernon {
namespace physics {
namespace kinematics {

/// A multibody's links as the bones of a kinematic graph, each with its inertia. Bone 0 is the massless base named
/// `world`; `finalize` joins every link without a parent joint to it by a floating joint.
class LinkTree {
public:
    inline static const std::string base_link{"world"};

    LinkTree();

    int degreeOfFreedom() const { return kinematic_graph_.degreeOfFreedom(); }
    int configLength() const { return kinematic_graph_.configLength(); }

    /// The link's bone origin in the graph is its center of mass.
    void addLink(const std::string &name, const BodyInertia &inertia);
    /// `rest` is the joint's frame, which is also its child link's frame, in the parent link's frame at rest.
    void addJoint(const std::string &name, const std::string &parent_link, const std::string &child_link,
                  JointParam param, const JointPose &rest = {});
    /// Fails as KinematicGraph::finalize does.
    Result<Unit, std::string> finalize();

    [[nodiscard]] const BodyInertia &boneInertia(int bone_id) const { return bone_inertias_.at(bone_id); }

    const KinematicGraph &kinematicGraph() const { return kinematic_graph_; }

private:
    KinematicGraph kinematic_graph_;
    std::unordered_map<std::string, BodyInertia> link_inertias_;
    /// By bone id; filled by `finalize`, which numbers the bones.
    std::vector<BodyInertia> bone_inertias_;
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
