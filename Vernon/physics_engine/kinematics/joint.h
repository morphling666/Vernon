#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

enum class JointType {
    FixedJoint,
    RevolauteJoint,
    ContinousJoint,
    PrismaticJoint,
    PlanarJoint,
    CylindricalJoint,
    UniversalJoint,
    SphericalJoint,
    FloatingJoint
};

class VernonLink;

class Joint : public Object {
public:
    Joint(std::string name, JointType type, int dof, int config_len);
    int degreeOfFreedom() { return DOF; }
    int configLength() { return config_length; }
    void setChildParentLink(const std::string &child_name, const std::string &parent_name);
    std::string &childLinkName() { return child_link_name; }
    std::string &parentLinkName() { return parent_link_name; }
    JointType jointType() const { return jtype; }
    int joint_id;

protected:
    std::string parent_link_name;
    std::string child_link_name;
    // degrees of freedom
    int DOF;
    // length of q
    int config_length;
    JointType jtype;
};

class FixedJoint : public Joint {
public:
    FixedJoint(const std::string &name) : Joint(name, JointType::FixedJoint, 0, 0) {}
};

class FloatingJoint : public Joint {
public:
    FloatingJoint(const std::string &name) : Joint(name, JointType::FloatingJoint, 6, 7) {}
};

class PrismaticJoint : public Joint {
public:
    PrismaticJoint(const std::string &name, const Eigen::Vector3f &dir,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name, JointType::PrismaticJoint, 1, 1), direction(dir), origin(pos) {}
    void setAxis(const Eigen::Vector3f &axis) { direction = axis; }
    double &damping() { return _damping; }
    double damping() const { return _damping; }
    const Eigen::Vector3f &axis() const { return direction; }

protected:
    double _damping;
    Eigen::Vector3f direction;
    Eigen::Vector3f origin;
};

class RevolauteJoint : public Joint {
public:
    RevolauteJoint(const std::string &name, const Eigen::Vector3f &axis,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name, JointType::RevolauteJoint, 1, 1), _axis(axis), origin(pos) {}
    void setAxis(const Eigen::Vector3f &axis) { _axis = axis; }
    double &friction() { return _friction; }
    double friction() const { return _friction; }
    const Eigen::Vector3f &axis() const { return _axis; }

protected:
    Eigen::Vector3f _axis;
    Eigen::Vector3f origin;

private:
    double _friction = 0;
    double lower_limit = 0;
    double upper_limit = 0;
};

class ContinousJoint : public RevolauteJoint {
public:
    ContinousJoint(const std::string &name, const Eigen::Vector3f &axis_,
                   const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : RevolauteJoint(name, axis_, pos) {
        jtype = JointType::ContinousJoint;
    }
};

class PlanarJoint : public Joint {
public:
    PlanarJoint(const std::string &name, const Eigen::Vector3f &normal_,
                const Eigen::Vector3f &pos = Eigen::Vector3f::Zero())
        : Joint(name, JointType::PlanarJoint, 2, 2), normal(normal_), origin(pos) {}

protected:
    Eigen::Vector3f normal;
    Eigen::Vector3f origin;
};

class SphericalJoint : public Joint {
public:
    SphericalJoint(const std::string &name) : Joint(name, JointType::SphericalJoint, 3, 4) {}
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
