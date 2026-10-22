#pragma once
#ifndef VERNON_URDF_LOADER_H
#define VERNON_URDF_LOADER_H

#include "tinyxml2.h"
#include "world/world.h"

#include <Eigen/Eigen>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace robotics {

struct URDFMaterial {
    std::string name;
    std::optional<Eigen::Vector4f> rgba;
    std::optional<std::string> texture_path;
};

struct URDFOrigin {
    Eigen::Vector3f xyz{0.0, 0.0, 0.0};
    Eigen::Vector3f rpy{0.0, 0.0, 0.0};
};

struct URDFGeometry {
    std::string geo_type;
    std::optional<Eigen::Vector3f> box_size;
    std::optional<Eigen::Vector2f> cylinder_size;
    std::optional<Eigen::Vector2f> capsule_size;
    std::optional<double> sphere_radius;
    std::optional<std::pair<std::string, Eigen::Vector3f>> mesh_info;
};

struct URDFCollision {
    std::optional<std::string> name;
    URDFOrigin origin;
    URDFGeometry geometry;
};

struct URDFVisual {
    std::optional<std::string> name;
    URDFOrigin origin;
    URDFGeometry geometry;
    URDFMaterial material;
};

struct URDFInertial {
    URDFOrigin origin;
    double mass{0.0};
    Eigen::Matrix3d inertia{Eigen::Matrix3d::Zero()};
};

struct URDFLink {
    std::string name;
    URDFInertial inertial;
    std::vector<URDFVisual> visual;
    std::vector<URDFCollision> collision;
};

/// reference: https://wiki.ros.org/urdf/XML/joint
struct URDFJoint {
    struct Dynamics {
        double damping = 0;
        double friction = 0;
    };
    struct Limit {
        // An attribute specifying the lower joint limit (in radians for revolute joints, in metres for prismatic
        // joints). Omit if joint is continuous.
        double lower{std::numeric_limits<double>::lowest()};
        // An attribute specifying the upper joint limit (in radians for revolute joints, in metres for prismatic
        // joints). Omit if joint is continuous.
        double upper{std::numeric_limits<double>::max()};
        // An attribute for enforcing the maximum joint effort (|applied effort| < |effort|). See safety limits.
        double effort{std::numeric_limits<double>::max()};
        // An attribute for enforcing the maximum joint velocity (in radians per second [rad/s] for revolute joints, in
        // metres per second [m/s] for prismatic joints).
        double velocity{std::numeric_limits<double>::max()};
    };
    struct SafetyController {
        double soft_lower_limit = 0;
        double soft_upper_limit = 0;
        double k_position = 0;
        double k_velocity;
    };
    std::string name;
    std::string parent_name;
    std::string child_name;
    std::string type;
    URDFOrigin origin;
    std::optional<Eigen::Vector3f> axis;
    std::optional<Dynamics> dynamics;
    std::optional<Limit> limit;
    std::optional<SafetyController> safety_controller;
};

struct TransmissionJoint {
    std::string name;
    std::vector<double> hardwareInterface;
};

struct TransmissionActuator {
    std::string name;
    double mechanicalReduction;
    std::vector<double> hardwareInterface;
};

struct URDFTransmission {
    std::string name;
    std::string type;
    std::vector<TransmissionJoint> joints;
    std::vector<TransmissionActuator> actuators;
    double mechanical_reduction;
};

struct URDFFrame {
    std::string name;
    std::string link;
    Eigen::Vector3d xyz;
};

enum class RobotBaseType : std::uint8_t { FixedBase, FloatingBase };

class URDFLoader {
public:
    URDFLoader(std::filesystem::path file_path, RobotBaseType flag = RobotBaseType::FixedBase);
    /// Places the robot in `world` and returns its root, the root of an articulation at rest in world space. Each URDF
    /// link is an entity owned by the root, the link named `world` being the root itself; its visuals, colliders,
    /// reference frames and the joints out of it are entities in its space, owned by it. A joint's child link sits in
    /// the joint. On an error nothing of the robot is left in `world`.
    Result<world::Entity, std::string> spawn(world::World &world) const;

private:
    /// Everything but the root, which owns all of it.
    Result<Unit, std::string> spawnParts(world::World &world, world::Entity root) const;
    void urdfParser();
    URDFLink linkParser(tinyxml2::XMLElement *link_elem);
    URDFJoint jointParser(tinyxml2::XMLElement *joint_elem);
    URDFTransmission transmissionParser(tinyxml2::XMLElement *transmission_elem);
    URDFFrame frameParser(tinyxml2::XMLElement *frame_elem);

    URDFVisual visualParser(tinyxml2::XMLElement *visual_elem);
    URDFCollision collisionParser(tinyxml2::XMLElement *collision_elem);
    URDFInertial inertialParser(tinyxml2::XMLElement *inertial_elem);
    URDFGeometry geometryParser(tinyxml2::XMLElement *geometry_elem);
    URDFMaterial materialParser(tinyxml2::XMLElement *material_elem);
    URDFOrigin originParser(tinyxml2::XMLElement *origin_elem);
    std::optional<Eigen::Vector4f> colorParser(tinyxml2::XMLElement *color_elem);
    std::optional<std::string> textureParser(tinyxml2::XMLElement *texture_elem);
    // joint elem
    std::string parentParser(tinyxml2::XMLElement *parent_elem);
    std::string childParser(tinyxml2::XMLElement *child_elem);
    std::optional<Eigen::Vector3f> axisParser(tinyxml2::XMLElement *axis_elem);
    void calibrationParser(tinyxml2::XMLElement *calibration_elem);
    std::optional<URDFJoint::Dynamics> dynamicsParser(tinyxml2::XMLElement *dynamics_elem);
    std::optional<URDFJoint::Limit> limitParser(tinyxml2::XMLElement *limit_elem);
    void mimicParser(tinyxml2::XMLElement *mimic_elem);
    std::optional<URDFJoint::SafetyController> safetyControllerParser(tinyxml2::XMLElement *safety_elem);
    // transmition elem
    TransmissionJoint transmissionJointParser(tinyxml2::XMLElement *joint_elem);
    TransmissionActuator actuatorParser(tinyxml2::XMLElement *actuator_elem);
    // std::string urdf_path;
    std::filesystem::path path_;
    RobotBaseType base_type_;
    std::string name_;
    std::unordered_map<std::string, URDFMaterial> materials_;
    std::unordered_map<std::string, URDFLink> links_;
    std::unordered_map<std::string, URDFJoint> joints_;
    std::unordered_map<std::string, URDFTransmission> transmissions_;
    std::unordered_map<std::string, URDFFrame> frames_;
};

} // namespace robotics
} // namespace vernon

#endif
