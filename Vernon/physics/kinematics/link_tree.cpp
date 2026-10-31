#include "physics/kinematics/link_tree.h"
#include "utils/log.h"

namespace vernon {
namespace physics {
namespace kinematics {

LinkTree::LinkTree() {
    kinematic_graph_.addBone(base_link);
    link_inertias_[base_link] = BodyInertia{};
}

void LinkTree::addLink(const std::string &name, const BodyInertia &inertia) {
    kinematic_graph_.addBone(name, inertia.center);
    link_inertias_[name] = inertia;
}

void LinkTree::addJoint(const std::string &name, const std::string &parent_link, const std::string &child_link,
                        JointParam param, const JointPose &rest) {
    kinematic_graph_.addJoint(name, parent_link, child_link, std::move(param), rest);
}

void LinkTree::finalize() {
    std::vector<std::string> roots;
    for (const auto &node : kinematic_graph_.connectGraph().nodes()) {
        if (!node.second->in_degree && node.second->identifier != base_link)
            roots.push_back(node.second->identifier);
    }
    for (size_t i = 0; i < roots.size(); ++i)
        kinematic_graph_.addJoint("world_base_joint_" + std::to_string(i), base_link, roots[i], FloatingJointParam{});
    kinematic_graph_.finalize();

    bone_inertias_.clear();
    for (int bone = 0; bone < kinematic_graph_.boneCount(); ++bone)
        bone_inertias_.push_back(link_inertias_.at(kinematic_graph_.boneName(bone)));
    VLogging.getLogger("LinkTree")
        .VDebug("LinkTree finalized: DOF={}, configLength={}", degreeOfFreedom(), configLength());
}

} // namespace kinematics
} // namespace physics
} // namespace vernon
