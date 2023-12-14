#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

enum JointType { REVOLUTE_JOINT, CONTINUIOUS_JOINT, PRISMATRIC_JOINT, FIXED_JOINT, FLOATING_JOINT, PLANAR_JOINT };

class VernonLink;

class Joint : public Primitive {
public:
    Joint(const std::string &name) : Primitive(name), DOF(0) {}
    int degreeOfFreedom() { return DOF; }
    void render() {}
    void setChildParentLink(const std::string &child_name, const std::string &parent_name);
    std::string &childLinkName() { return child_link_name; }
    std::string &parentLinkName() { return parent_link_name; }
    int joint_id;

protected:
    std::string parent_link_name;
    std::string child_link_name;
    // degrees of freedom
    int DOF;
};

class FixedJoint : public Joint {
public:
    FixedJoint(const std::string &name) : Joint(name) {}
};

class FloatingJoint : public Joint {
public:
    FloatingJoint(const std::string &name) : Joint(name) { DOF = 6; }
};

class PrismaticJoint : public Joint {
public:
    PrismaticJoint(const std::string &name, const Eigen::Vector3f &dir,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name), direction(dir), origin(pos) {
        DOF = 1;
    }
    void setAxis(const Eigen::Vector3f &axis) { direction = axis; }
    Eigen::Vector3f axis() const { return direction; }

protected:
    Eigen::Vector3f direction;
    Eigen::Vector3f origin;
};

class RevolauteJoint : public Joint {
public:
    RevolauteJoint(const std::string &name, const Eigen::Vector3f &axis,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name), _axis(axis), origin(pos) {
        DOF = 1;
    }
    void setAxis(const Eigen::Vector3f &axis) { _axis = axis; }
    Eigen::Vector3f axis() const { return _axis; }

protected:
    Eigen::Vector3f _axis;
    Eigen::Vector3f origin;

private:
    double lower_limit;
    double upper_limit;
};

class ContinousJoint : public RevolauteJoint {
public:
    ContinousJoint(const std::string &name, const Eigen::Vector3f &axis_,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : RevolauteJoint(name, axis_, pos) {}
};

class PlanarJoint : public Joint {
public:
    PlanarJoint(const std::string &name, const Eigen::Vector3f &normal_,
                const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name), normal(normal_), origin(pos) {
        DOF = 2;
    }

protected:
    Eigen::Vector3f normal;
    Eigen::Vector3f origin;
};

class Link : public Primitive {
public:
    Link(const std::string &name);
    void render(Scene *scene);
    void addGeometry(const std::shared_ptr<Geometry::PolygonMesh> &mesh);
    void addCollider(const std::shared_ptr<Geometry::PolygonMesh> &cld);
    void setMass(double mass) { _mass = mass; }
    double mass() const { return _mass; }
    Eigen::Matrix3f inertia() const { return _inertia; }
    void setInertia(const Eigen::Matrix3f &inertia) { _inertia = inertia; }
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> &getGeometry() { return geometry; }
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> &getCollider() { return collider; }
    int link_id;

protected:
    double _mass;
    Eigen::Matrix3f _inertia;
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> geometry;
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> collider;
};

class Actuator {
public:
    Actuator(const std::string &name) {}

protected:
    std::string name;
};

class Skeleton {
public:
    Skeleton();
    Skeleton(const std::string &name);
    inline void setName(const std::string &name) { _name = name; }
    std::string name() const { return _name; }
    int degreeOfFreedom() { return DOF; }
    void render(Scene *scene);
    void addLink(const std::shared_ptr<Link> &link);
    void addJoint(const std::shared_ptr<Joint> &joint);
    void finalize();
    std::unordered_map<std::string, std::shared_ptr<Joint>> &getJoints() { return joints; }
    std::unordered_map<std::string, std::shared_ptr<Link>> &getLinks() { return links; }
    std::shared_ptr<Joint> &getJoint(int joint_id) { return joints[joint_index[joint_id]]; }
    std::shared_ptr<Link> &getLink(int link_id) { return links[link_index[link_id]]; }
    Utils::TransformTreeSystem<Primitive> &getTransformSystem() { return system; }
    Utils::DirectedGraph<std::string> &jointLinkGraph() { return joint_link_graph; }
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
    void updateTransform(const std::string &node_name, bool is_link);
    Utils::DirectedGraph<std::string> joint_link_graph;
    Utils::TransformTreeSystem<Primitive> system;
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
