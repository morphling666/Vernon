#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

enum JointType { REVOLUTE_JOINT, CONTINUIOUS_JOINT, PRISMATRIC_JOINT, FIXED_JOINT, FLOATING_JOINT, PLANAR_JOINT };

class VernonLink;

class Joint : public Geometry::Object {
public:
    Joint(const std::string &name) : Geometry::Object(name), DOF(0) {
        _shape = std::make_shared<Geometry::Primitive>();
    }
    int degreeOfFreedom() { return DOF; }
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

class Actuator {
public:
    Actuator(const std::string &name) {}

protected:
    std::string name;
};

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

#endif
