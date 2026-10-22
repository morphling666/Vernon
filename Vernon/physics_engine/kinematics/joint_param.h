#ifndef JOINT_PARAM_H
#define JOINT_PARAM_H

#include <Eigen/Eigen>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <variant>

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

class FixedJointParam {
public:
    static constexpr JointParamType type = JointParamType::Fixed;
    static constexpr int dof = 0;
    static constexpr int config_length = 0;
};

class RevoluteJointParam {
public:
    static constexpr JointParamType type = JointParamType::Revolute;
    static constexpr int dof = 1;
    static constexpr int config_length = 1;

    explicit RevoluteJointParam(Eigen::Vector3f axis, JointLimit limit = {}, double friction = 0.0)
        : axis_(axis.normalized()), limit_(limit), friction_(friction) {}
    const Eigen::Vector3f &axis() const { return axis_; }
    const JointLimit &limit() const { return limit_; }
    double friction() const { return friction_; }

private:
    Eigen::Vector3f axis_;
    JointLimit limit_;
    double friction_;
};

class ContinuousJointParam {
public:
    static constexpr JointParamType type = JointParamType::Continuous;
    static constexpr int dof = 1;
    static constexpr int config_length = 1;

    explicit ContinuousJointParam(Eigen::Vector3f axis) : axis_(axis.normalized()) {}
    const Eigen::Vector3f &axis() const { return axis_; }

private:
    Eigen::Vector3f axis_;
};

class PrismaticJointParam {
public:
    static constexpr JointParamType type = JointParamType::Prismatic;
    static constexpr int dof = 1;
    static constexpr int config_length = 1;

    explicit PrismaticJointParam(Eigen::Vector3f axis, JointLimit limit = {}, double damping = 0.0)
        : axis_(axis.normalized()), limit_(limit), damping_(damping) {}
    const Eigen::Vector3f &axis() const { return axis_; }
    const JointLimit &limit() const { return limit_; }
    double damping() const { return damping_; }

private:
    Eigen::Vector3f axis_;
    JointLimit limit_;
    double damping_;
};

class PlanarJointParam {
public:
    static constexpr JointParamType type = JointParamType::Planar;
    static constexpr int dof = 2;
    static constexpr int config_length = 2;

    explicit PlanarJointParam(Eigen::Vector3f normal) : normal_(normal.normalized()) {}
    const Eigen::Vector3f &normal() const { return normal_; }

private:
    Eigen::Vector3f normal_;
};

class SphericalJointParam {
public:
    static constexpr JointParamType type = JointParamType::Spherical;
    static constexpr int dof = 3;
    static constexpr int config_length = 4;
};

class FloatingJointParam {
public:
    static constexpr JointParamType type = JointParamType::Floating;
    static constexpr int dof = 6;
    static constexpr int config_length = 7;
};

/// How a joint moves, as plain data a world component can hold.
class JointParam {
public:
    using Kind = std::variant<FixedJointParam, RevoluteJointParam, ContinuousJointParam, PrismaticJointParam,
                              PlanarJointParam, SphericalJointParam, FloatingJointParam>;

    JointParam() = default;
    template <typename T, typename = std::enable_if_t<std::is_constructible_v<Kind, T>>>
    JointParam(T kind) : kind_(std::move(kind)) {}

    JointParamType type() const {
        return std::visit([](const auto &kind) { return std::decay_t<decltype(kind)>::type; }, kind_);
    }
    int dof() const {
        return std::visit([](const auto &kind) { return std::decay_t<decltype(kind)>::dof; }, kind_);
    }
    int configLength() const {
        return std::visit([](const auto &kind) { return std::decay_t<decltype(kind)>::config_length; }, kind_);
    }
    /// The parameters when the joint is a `T`; null otherwise.
    template <typename T> const T *as() const { return std::get_if<T>(&kind_); }

private:
    Kind kind_;
};

} // namespace kinematics
} // namespace physics
} // namespace vernon

#endif
