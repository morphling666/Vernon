#ifndef SKELETON_H
#define SKELETON_H

#include "joint.h"
#include "kinematic_graph.h"
#include "link.h"
#include "transmission.h"

namespace vernon {
namespace physics {
namespace kinematics {

class Skeleton {
public:
    Skeleton();

    int degreeOfFreedom() const { return kinematic_graph_.degreeOfFreedom(); }
    int configLength() const { return kinematic_graph_.configLength(); }

    void addLink(const std::shared_ptr<Link> &link);
    void addJoint(const std::shared_ptr<Joint> &joint);
    void addActuator(const std::shared_ptr<Actuator> &actuator);
    void finalize();
    /// Places every joint in its parent frame at configuration `q`.
    void pose(const Eigen::VectorXd &q);

    std::unordered_map<std::string, std::shared_ptr<Joint>> &joints() { return joints_; }
    std::unordered_map<std::string, std::shared_ptr<Link>> &links() { return links_; }

    Joint *getJointByName(const std::string &name);
    Joint *getJointById(int id);
    Link *getLinkByName(const std::string &name);
    Link *getLinkById(int id);

    [[nodiscard]] const Joint *getJointByName(const std::string &name) const;
    [[nodiscard]] const Joint *getJointById(int id) const;
    [[nodiscard]] const Link *getLinkByName(const std::string &name) const;
    [[nodiscard]] const Link *getLinkById(int id) const;

    // Topology accessors (replace former public members)
    const std::string &jointIndex(int id) const { return kinematic_graph_.jointName(id); }
    const std::string &linkIndex(int id) const { return kinematic_graph_.boneName(id); }
    int parentLink(int link_id) const { return kinematic_graph_.parentBone(link_id); }
    const std::vector<int> &childrenLinks(int link_id) const { return kinematic_graph_.childBones(link_id); }
    int predLinkOfJoint(int joint_id) const { return kinematic_graph_.predBoneOfJoint(joint_id); }
    int succLinkOfJoint(int joint_id) const { return kinematic_graph_.succBoneOfJoint(joint_id); }
    const utils::DirectedGraph<std::string, std::string> &connectGraph() const {
        return kinematic_graph_.connectGraph();
    }

    KinematicGraph &kinematicGraph() { return kinematic_graph_; }
    const KinematicGraph &kinematicGraph() const { return kinematic_graph_; }

private:
    std::unordered_map<std::string, std::shared_ptr<Joint>> joints_;
    std::unordered_map<std::string, std::shared_ptr<Link>> links_;
    std::unordered_map<std::string, std::shared_ptr<Actuator>> actuators_;
    KinematicGraph kinematic_graph_;
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
