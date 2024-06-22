#ifndef SKELETON_H
#define SKELETON_H

#include "joint.h"
#include "link.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

// class SkeletonTranformTree : public Utils::TransformTree<float> {
//     void applyConfiguration(const Eigen::VectorXf &q)
//     void reset() {}
// public:
//     std::unordered_map<int, std::shared_ptr<Geometry::Primitive>> primitives;
// };

class Skeleton {
public:
    Skeleton();
    Skeleton(const std::string &name);
    const std::string &name() const { return _name; }
    std::string &name() { return _name; }
    int degreeOfFreedom() const { return DOF; }
    void render(Scene *scene);
    void addLink(const std::shared_ptr<Link> &link);
    void addJoint(const std::shared_ptr<Joint> &joint);
    void finalize();
    std::unordered_map<std::string, std::shared_ptr<Joint>> &getJoints() { return joints; }
    std::unordered_map<std::string, std::shared_ptr<Link>> &getLinks() { return links; }
    std::shared_ptr<Joint> &getJoint(int joint_id) { return joints[joint_index[joint_id]]; }
    std::shared_ptr<Link> &getLink(int link_id) { return links[link_index[link_id]]; }
    // Utils::TransformTree<float> &transformTree() { return transform_tree; }
    // Utils::DirectedGraph<std::string> &jointLinkGraph() { return joint_link_graph; }
    Utils::DirectedGraph<std::string, std::string> &connectGraph() { return connect_graph; }
    // 1 to NJ
    std::unordered_map<int, std::string> joint_index;
    // 0 to NB
    std::unordered_map<int, std::string> link_index;
    // p(i) precedent links of joint i
    std::unordered_map<int, int> pred_link_of_joint;
    // s(i) successive links of joint i
    std::unordered_map<int, int> succ_link_of_joint;
    // lambda(i) parent link of i
    std::unordered_map<int, int> parent_link;
    // miu(i) children links of link i
    std::unordered_map<int, std::vector<int>> children_links;
    // k(i) joints between link i and base link
    std::unordered_map<int, std::vector<int>> path_joints;

protected:
    // update skeleton param
    void numbering();
    // Utils::DirectedGraph<std::string> joint_link_graph;
    // Utils::TransformTree<float> system;
    // Utils::TransformTree<float> transform_tree;
    std::unordered_map<std::string, std::shared_ptr<Joint>> joints;
    std::unordered_map<std::string, std::shared_ptr<Link>> links;
    std::unordered_map<std::string, std::shared_ptr<Actuator>> actuators;

    Utils::DirectedGraph<std::string, std::string> connect_graph;
    std::unordered_set<std::string> chord_joints;
    // v(i) links starting at link i
    // std::unordered_map<int, std::vector<int>> path_links;
    int DOF;
    std::string _name;
};

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

#endif