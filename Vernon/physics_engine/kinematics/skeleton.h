#ifndef SKELETON_H
#define SKELETON_H

#include "joint.h"
#include "link.h"
#include "transmission.h"

namespace vernon {
namespace physics {
namespace kinematics {

class Skeleton {
public:
    Skeleton();

    int degreeOfFreedom() const { return DOF_; }
    int configLength() const { return config_length_; }

    void addLink(const std::shared_ptr<Link> &link);
    void addJoint(const std::shared_ptr<Joint> &joint);
    void addActuator(const std::shared_ptr<Actuator> &actuator);
    void finalize();

    std::unordered_map<std::string, std::shared_ptr<Joint>> &joints() { return joints_; }
    std::unordered_map<std::string, std::shared_ptr<Link>> &links() { return links_; }
    /// \brief get joint, if not exist \return will be null
    Joint *getJointByName(const std::string &name);
    Joint *getJointById(int id);
    /// \brief get link, if not exist \return will be null
    Link *getLinkByName(const std::string &name);
    Link *getLinkById(int id);

    [[nodiscard]] const Joint *getJointByName(const std::string &name) const;
    [[nodiscard]] const Joint *getJointById(int id) const;
    /// \brief get link, if not exist \return will be null
    [[nodiscard]] const Link *getLinkByName(const std::string &name) const;
    [[nodiscard]] const Link *getLinkById(int id) const;

    utils::DirectedGraph<std::string, std::string> &connectGraph() { return connect_graph_; }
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

private:
    // update skeleton param
    void numbering();

    std::unordered_map<std::string, std::shared_ptr<Joint>> joints_;
    std::unordered_map<std::string, std::shared_ptr<Link>> links_;
    std::unordered_map<std::string, std::shared_ptr<Actuator>> actuators_;

    utils::DirectedGraph<std::string, std::string> connect_graph_;
    std::unordered_set<std::string> chord_joints_;
    // v(i) links starting at link i
    // std::unordered_map<int, std::vector<int>> path_links;
    int DOF_{0};
    int config_length_{0};
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif