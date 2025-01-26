#ifndef JOINT_H
#define JOINT_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

enum class JointType {
    FixedJoint,
    ContinousJoint,
    RevolauteJoint,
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

/// brief this is not really a joint because it cannot move. All degrees of freedom are locked.
class FixedJoint : public Joint {
public:
    FixedJoint(std::string name) : Joint(std::move(name), JointType::FixedJoint, 0, 0) {}
};

/// \brief this joint allows motion for all 6 degrees of freedom.
class FloatingJoint : public Joint {
public:
    FloatingJoint(std::string name) : Joint(std::move(name), JointType::FloatingJoint, 6, 7) {}
};

/// \brief (required only for revolute and prismatic joint)
struct JointLimit {
    bool hasLowerUpperLimit() const {
        return (lower > std::numeric_limits<double>::lowest()) && (upper < std::numeric_limits<double>::max());
    }
    bool hasEffortLimit() const { return effort < std::numeric_limits<double>::max(); }
    bool hasVelocityLimit() const { return velocity < std::numeric_limits<double>::max(); }
    // An attribute specifying the lower joint limit (in radians for revolute joints, in metres for prismatic joints).
    // Omit if joint is continuous.
    double lower{std::numeric_limits<double>::lowest()};
    // An attribute specifying the upper joint limit (in radians for revolute joints, in metres for prismatic joints).
    // Omit if joint is continuous.
    double upper{std::numeric_limits<double>::max()};
    // An attribute for enforcing the maximum joint effort (|applied effort| < |effort|). See safety limits.
    double effort{std::numeric_limits<double>::max()};
    // An attribute for enforcing the maximum joint velocity (in radians per second [rad/s] for revolute joints, in
    // metres per second [m/s] for prismatic joints).
    double velocity{std::numeric_limits<double>::max()};
};

/// \brief a sliding joint that slides along the axis, and has a limited range specified by the upper and lower limits.
class PrismaticJoint : public Joint {
public:
    PrismaticJoint(std::string name, Eigen::Vector3f dir)
        : Joint(std::move(name), JointType::PrismaticJoint, 1, 1), direction(std::move(dir)) {}
    void setAxis(const Eigen::Vector3f &axis) { direction = axis; }
    double &damping() { return _damping; }
    double damping() const { return _damping; }
    const Eigen::Vector3f &axis() const { return direction; }
    JointLimit &limit() { return _limit; }
    const JointLimit &limit() const { return _limit; }

protected:
    Eigen::Vector3f direction;
    JointLimit _limit;
    double _damping;
};

/// \brief a continuous hinge joint that rotates around the axis and has no upper and lower limits.
class ContinousJoint : public Joint {
public:
    ContinousJoint(std::string name, Eigen::Vector3f axis)
        : Joint(std::move(name), JointType::ContinousJoint, 1, 1), _axis(std::move(axis)) {}
    void setAxis(const Eigen::Vector3f &axis) { _axis = axis; }
    const Eigen::Vector3f &axis() const { return _axis; }

protected:
    Eigen::Vector3f _axis;
};

/// \brief a hinge joint that rotates along the axis and has a limited range specified by the upper and lower limits.
class RevolauteJoint : public ContinousJoint {
public:
    struct Limit {
        double lower = 0;
        double upper = 0;
        double effort;
        double velocity;
    };
    RevolauteJoint(std::string name, Eigen::Vector3f axis) : ContinousJoint(std::move(name), std::move(axis)) {
        jtype = JointType::RevolauteJoint;
    }
    // immutable param get
    double friction() const { return _friction; }
    const JointLimit &limit() const { return _limit; }
    // mutable param set
    double &friction() { return _friction; }
    JointLimit &limit() { return _limit; }

private:
    JointLimit _limit;
    double _friction{0};
};

/// \brief this joint allows motion in a plane perpendicular to the axis.
class PlanarJoint : public Joint {
public:
    PlanarJoint(std::string name, Eigen::Vector3f normal)
        : Joint(std::move(name), JointType::PlanarJoint, 2, 2), _normal(std::move(normal)) {}

protected:
    Eigen::Vector3f _normal;
};

class SphericalJoint : public Joint {
public:
    SphericalJoint(const std::string &name) : Joint(name, JointType::SphericalJoint, 3, 4) {}
};

class Actuator {
public:
    Actuator(std::string name) {}

protected:
    std::string _name;
};

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

#endif
