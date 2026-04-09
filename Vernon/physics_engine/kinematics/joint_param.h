#ifndef JOINT_PARAM_H
#define JOINT_PARAM_H

#include <Eigen/Eigen>
#include <cstdint>
#include <limits>
#include <memory>

namespace vernon {
namespace physics {
namespace kinematics {

enum class JointParamType : std::uint8_t { Fixed, Revolute, Continuous, Prismatic, Planar, Spherical, Floating };

struct JointLimit {
    bool hasLowerUpperLimit() const {
        return (lower > std::numeric_limits<double>::lowest()) && (upper < std::numeric_limits<double>::max());
    }
    bool hasEffortLimit() const { return effort < std::numeric_limits<double>::max(); }
    bool hasVelocityLimit() const { return velocity < std::numeric_limits<double>::max(); }
    double lower{std::numeric_limits<double>::lowest()};
    double upper{std::numeric_limits<double>::max()};
    double effort{std::numeric_limits<double>::max()};
    double velocity{std::numeric_limits<double>::max()};
};

class JointParam {
public:
    virtual ~JointParam() = default;
    JointParamType type() const { return type_; }
    int dof() const { return dof_; }
    int configLength() const { return config_length_; }

protected:
    JointParam(JointParamType type, int dof, int config_length)
        : type_(type), dof_(dof), config_length_(config_length) {}

private:
    JointParamType type_;
    int dof_;
    int config_length_;
};

class FixedJointParam : public JointParam {
public:
    FixedJointParam() : JointParam(JointParamType::Fixed, 0, 0) {}
};

class RevoluteJointParam : public JointParam {
public:
    RevoluteJointParam(Eigen::Vector3f axis, JointLimit limit, double friction = 0.0)
        : JointParam(JointParamType::Revolute, 1, 1), axis_(axis.normalized()), limit_(limit), friction_(friction) {}
    const Eigen::Vector3f &axis() const { return axis_; }
    const JointLimit &limit() const { return limit_; }
    double friction() const { return friction_; }

private:
    Eigen::Vector3f axis_;
    JointLimit limit_;
    double friction_;
};

class ContinuousJointParam : public JointParam {
public:
    explicit ContinuousJointParam(Eigen::Vector3f axis)
        : JointParam(JointParamType::Continuous, 1, 1), axis_(axis.normalized()) {}
    const Eigen::Vector3f &axis() const { return axis_; }

private:
    Eigen::Vector3f axis_;
};

class PrismaticJointParam : public JointParam {
public:
    PrismaticJointParam(Eigen::Vector3f axis, JointLimit limit, double damping = 0.0)
        : JointParam(JointParamType::Prismatic, 1, 1), axis_(axis.normalized()), limit_(limit), damping_(damping) {}
    const Eigen::Vector3f &axis() const { return axis_; }
    const JointLimit &limit() const { return limit_; }
    double damping() const { return damping_; }

private:
    Eigen::Vector3f axis_;
    JointLimit limit_;
    double damping_;
};

class PlanarJointParam : public JointParam {
public:
    explicit PlanarJointParam(Eigen::Vector3f normal)
        : JointParam(JointParamType::Planar, 2, 2), normal_(normal.normalized()) {}
    const Eigen::Vector3f &normal() const { return normal_; }

private:
    Eigen::Vector3f normal_;
};

class SphericalJointParam : public JointParam {
public:
    SphericalJointParam() : JointParam(JointParamType::Spherical, 3, 4) {}
};

class FloatingJointParam : public JointParam {
public:
    FloatingJointParam() : JointParam(JointParamType::Floating, 6, 7) {}
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
