#ifndef JOINT_H
#define JOINT_H

#include "joint_param.h"
#include "scene/object.h"

namespace vernon {
namespace physics {
namespace kinematics {

enum class JointType : std::uint8_t {
    FixedJoint,
    ContinousJoint,
    RevoluteJoint,
    PrismaticJoint,
    PlanarJoint,
    CylindricalJoint,
    UniversalJoint,
    SphericalJoint,
    FloatingJoint
};

class Joint : public Object {
public:
    Joint(std::string name, JointType type, int dof, int config_len);
    int degreeOfFreedom() const { return DOF; }
    int configLength() const { return config_length; }
    void setChildParentLink(const std::string &child_name, const std::string &parent_name);
    std::string &childLinkName() { return child_link_name; }
    std::string &parentLinkName() { return parent_link_name; }
    JointType jointType() const { return jtype; }
    int joint_id;

    virtual std::unique_ptr<JointParam> createJointParam() const = 0;

protected:
    std::string parent_link_name;
    std::string child_link_name;
    int DOF;
    int config_length;
    JointType jtype;
};

class FixedJoint : public Joint {
public:
    FixedJoint(std::string name) : Joint(std::move(name), JointType::FixedJoint, 0, 0) {}
    std::unique_ptr<JointParam> createJointParam() const override { return std::make_unique<FixedJointParam>(); }
};

class FloatingJoint : public Joint {
public:
    FloatingJoint(std::string name) : Joint(std::move(name), JointType::FloatingJoint, 6, 7) {}
    std::unique_ptr<JointParam> createJointParam() const override { return std::make_unique<FloatingJointParam>(); }
};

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
    std::unique_ptr<JointParam> createJointParam() const override {
        return std::make_unique<PrismaticJointParam>(direction, _limit, _damping);
    }

protected:
    Eigen::Vector3f direction;
    JointLimit _limit;
    double _damping{0};
};

class ContinousJoint : public Joint {
public:
    ContinousJoint(std::string name, Eigen::Vector3f axis)
        : Joint(std::move(name), JointType::ContinousJoint, 1, 1), _axis(std::move(axis)) {}
    void setAxis(const Eigen::Vector3f &axis) { _axis = axis; }
    const Eigen::Vector3f &axis() const { return _axis; }
    std::unique_ptr<JointParam> createJointParam() const override {
        return std::make_unique<ContinuousJointParam>(_axis);
    }

protected:
    Eigen::Vector3f _axis;
};

class RevoluteJoint : public ContinousJoint {
public:
    struct Limit {
        double lower = 0;
        double upper = 0;
        double effort;
        double velocity;
    };
    RevoluteJoint(std::string name, Eigen::Vector3f axis) : ContinousJoint(std::move(name), std::move(axis)) {
        jtype = JointType::RevoluteJoint;
    }
    double friction() const { return _friction; }
    const JointLimit &limit() const { return _limit; }
    double &friction() { return _friction; }
    JointLimit &limit() { return _limit; }
    std::unique_ptr<JointParam> createJointParam() const override {
        return std::make_unique<RevoluteJointParam>(_axis, _limit, _friction);
    }

private:
    JointLimit _limit;
    double _friction{0};
};

class PlanarJoint : public Joint {
public:
    PlanarJoint(std::string name, Eigen::Vector3f normal)
        : Joint(std::move(name), JointType::PlanarJoint, 2, 2), _normal(std::move(normal)) {}
    std::unique_ptr<JointParam> createJointParam() const override {
        return std::make_unique<PlanarJointParam>(_normal);
    }

protected:
    Eigen::Vector3f _normal;
};

class SphericalJoint : public Joint {
public:
    SphericalJoint(const std::string &name) : Joint(name, JointType::SphericalJoint, 3, 4) {}
    std::unique_ptr<JointParam> createJointParam() const override { return std::make_unique<SphericalJointParam>(); }
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
