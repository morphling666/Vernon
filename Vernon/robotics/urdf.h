#ifndef VERNON_ROBOTICS_URDF_H
#define VERNON_ROBOTICS_URDF_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <filesystem>
#include <string>
#include <variant>
#include <vector>

namespace vernon {
namespace robotics {

/// A URDF document as written (https://wiki.ros.org/urdf/XML), its elements in document order. Lengths are meters,
/// angles radians; file paths are resolved against the document's directory.
struct UrdfModel {
    /// The link a robot attaches to the world by, which joints may name as a parent without the document declaring it.
    inline static const std::string world_link{"world"};

    struct Origin {
        Eigen::Vector3d xyz{Eigen::Vector3d::Zero()};
        /// Fixed-axis roll, pitch and yaw.
        Eigen::Vector3d rpy{Eigen::Vector3d::Zero()};
    };
    struct Box {
        Eigen::Vector3d size;
    };
    /// Cylinders and capsules lie along z.
    struct Cylinder {
        f64 length{0.0};
        f64 radius{0.0};
    };
    struct Capsule {
        f64 length{0.0};
        f64 radius{0.0};
    };
    struct Sphere {
        f64 radius{0.0};
    };
    struct Mesh {
        std::filesystem::path file;
        Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
    };
    using Geometry = std::variant<Box, Cylinder, Capsule, Sphere, Mesh>;

    /// A visual's material is named, defined inline, or both; a name alone refers to the material of that name
    /// defined at the top level or inline on another visual.
    struct Material {
        std::string name;
        Option<Eigen::Vector4d> rgba;
        Option<std::filesystem::path> texture;
    };
    struct Visual {
        Option<std::string> name;
        Origin origin;
        Geometry geometry;
        /// The defined material, a name reference resolved; none for a visual without one.
        Option<Material> material;
    };
    struct Collision {
        Option<std::string> name;
        Origin origin;
        Geometry geometry;
    };
    struct Inertial {
        /// The center of mass and the axes `inertia` is along.
        Origin origin;
        f64 mass{0.0};
        Eigen::Matrix3d inertia{Eigen::Matrix3d::Zero()};
    };
    struct Link {
        std::string name;
        Option<Inertial> inertial;
        std::vector<Visual> visuals;
        std::vector<Collision> collisions;
    };

    enum class JointType : u8 { Revolute, Continuous, Prismatic, Fixed, Floating, Planar };
    struct Joint {
        std::string name;
        JointType type{JointType::Fixed};
        std::string parent;
        std::string child;
        /// The child link's frame in the parent's at rest.
        Origin origin;
        /// Unit length.
        Eigen::Vector3d axis{Eigen::Vector3d::UnitX()};
        Option<f64> lower;
        Option<f64> upper;
        Option<f64> effort;
        Option<f64> velocity;
        f64 damping{0.0};
        f64 friction{0.0};
        /// The joint's position is `offset + multiplier` times `joint`'s.
        struct Mimic {
            std::string joint;
            f64 multiplier{1.0};
            f64 offset{0.0};
        };
        Option<Mimic> mimic;
    };
    struct Transmission {
        std::string name;
        std::vector<std::string> joints;
        std::vector<std::string> actuators;
        Option<f64> mechanical_reduction;
    };
    /// A named reference frame on a link, a Drake extension.
    struct Frame {
        std::string name;
        std::string link;
        Origin origin;
    };

    std::string name;
    std::filesystem::path path;
    std::vector<Material> materials;
    std::vector<Link> links;
    std::vector<Joint> joints;
    std::vector<Transmission> transmissions;
    std::vector<Frame> frames;

    /// Reads the document at `path`. Every number is checked, links and joints are uniquely named, and every joint and
    /// frame names links that exist.
    static Result<UrdfModel, std::string> read(const std::filesystem::path &path);

    /// The link named `name`, none if there is none.
    const Link *link(const std::string &name) const;
    /// The joint whose child is `link`, none for a root.
    const Joint *jointInto(const std::string &link) const;
    /// The joint named `name`, none if there is none.
    const Joint *joint(const std::string &name) const;
    /// The files the document references: meshes and textures.
    std::vector<std::filesystem::path> files() const;
};

} // namespace robotics
} // namespace vernon

#endif
