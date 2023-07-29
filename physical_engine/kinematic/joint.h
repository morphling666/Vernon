#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"

namespace Vernon {
namespace Kinematic {

enum JointType { REVOLUTE_JOINT, CONTINUIOUS_JOINT, PRISMATRIC_JOINT, FIXED_JOINT, FLOATING_JOINT, PLANAR_JOINT };

class VernonLink;

class VernonJoint {
public:
    VernonJoint(const std::string &name) : _name(name), DOF(0) {}
    void render() {}
    std::string &name() { return _name; }
    void setChildParentLink(const std::string &child_name, const std::string &parent_name);
    std::string &childLinkName() { return child_link_name; }
    std::string &parentLinkName() { return parent_link_name; }
    Transform transform;

protected:
    std::string _name;
    std::string parent_link_name;
    std::string child_link_name;
    // degrees of freedom
    int DOF;
};

class FixedJoint : public VernonJoint {
public:
    FixedJoint(const std::string &name) : VernonJoint(name) {}
};

class FloatingJoint : public VernonJoint {
public:
    FloatingJoint(const std::string &name) : VernonJoint(name) { DOF = 6; }
};

class PrismaticJoint : public VernonJoint {
public:
    PrismaticJoint(const std::string &name, const VernonVector3 &dir, const VernonVector3 &pos = VernonVector3::Zero())
        : VernonJoint(name), direction(dir), origin(pos) {
        DOF = 1;
    }
    void setAxis(const VernonVector3 &axis) { direction = axis; }

protected:
    VernonVector3 direction;
    VernonVector3 origin;
};

class RevolauteJoint : public VernonJoint {
public:
    RevolauteJoint(const std::string &name, const VernonVector3 &axis_,
                   const VernonVector3 &pos = VernonVector3::Zero())
        : VernonJoint(name), axis(axis_), origin(pos) {
        DOF = 1;
    }
    void setAxis(const VernonVector3 &axis_) { axis = axis_; }

protected:
    VernonVector3 axis;
    VernonVector3 origin;

private:
    double lower_limit;
    double upper_limit;
};

class ContinousJoint : public RevolauteJoint {
public:
    ContinousJoint(const std::string &name, const VernonVector3 &axis_,
                   const VernonVector3 &pos = VernonVector3::Zero())
        : RevolauteJoint(name, axis_, pos) {}
};

class PlanarJoint : public VernonJoint {
public:
    PlanarJoint(const std::string &name, const VernonVector3 &normal_, const VernonVector3 &pos = VernonVector3::Zero())
        : VernonJoint(name), normal(normal_), origin(pos) {
        DOF = 2;
    }

protected:
    VernonVector3 normal;
    VernonVector3 origin;
};

class VernonLink {
public:
    VernonLink(const std::string &name);
    void render();
    std::string &name() { return _name; }
    void addGeometry(const std::shared_ptr<Vernon::PolygonMesh> &mesh) { geometry.emplace_back(mesh); }
    void setMass(double mass) { _mass = mass; }
    void setInertia(const Eigen::Matrix3f &inertia) { _inertia = inertia; }
    std::vector<std::shared_ptr<Vernon::PolygonMesh>> &getGeometry() { return geometry; }
    Transform transform;

protected:
    std::string _name;
    double _mass;
    Eigen::Matrix3f _inertia;
    std::vector<std::shared_ptr<Vernon::PolygonMesh>> geometry;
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
    Skeleton(const std::string &path);
    void render();
    void buildSkeleton();
    void addLink(const std::shared_ptr<VernonLink> &link);
    void addJoint(const std::shared_ptr<VernonJoint> &joint);
    void finalize();
    std::unordered_map<std::string, std::shared_ptr<VernonJoint>> &getJoints() { return joints; }
    std::unordered_map<std::string, std::shared_ptr<VernonLink>> &getLinks() { return links; }

protected:
    void updateTransform(const std::string &node_name, bool is_link);
    Vernon::Utils::DirectedGraph<std::string> joint_link_graph;
    std::unordered_map<std::string, std::shared_ptr<VernonJoint>> joints;
    std::unordered_map<std::string, std::shared_ptr<VernonLink>> links;
    std::unordered_map<std::string, std::shared_ptr<Actuator>> actuators;
    // DH parameter (alpha_{i-1}, a_{i-1}, d_i, theta_i)
    Eigen::VectorXd link_twist;
    Eigen::VectorXd link_length;
    Eigen::VectorXd link_offset;
    Eigen::VectorXd joint_angle;
};

} // namespace Kinematic

} // namespace Vernon

#endif
