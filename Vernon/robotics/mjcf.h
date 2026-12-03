#ifndef VERNON_ROBOTICS_MJCF_H
#define VERNON_ROBOTICS_MJCF_H

#include "physics/articulation.h"
#include "physics/physics_material.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <filesystem>
#include <string>
#include <variant>
#include <vector>

namespace vernon {
namespace robotics {

// The geom shapes live outside MjcfModel because std::variant must see their default member initializers: inside the
// enclosing class GCC (CWG 1397) treats them as not default constructible and deletes Shape's default constructor.
namespace mjcf_shape {
struct Sphere {
    f64 radius{0.0};
};
/// Capsules and cylinders lie along z, centered on the origin.
struct Capsule {
    f64 radius{0.0};
    f64 half_length{0.0};
};
struct Cylinder {
    f64 radius{0.0};
    f64 half_length{0.0};
};
struct Box {
    Eigen::Vector3d half_extents{Eigen::Vector3d::Zero()};
};
/// The half space below z = 0.
struct Plane {};
struct Mesh {
    /// An index into `MjcfModel::meshes`.
    usize asset{0};
};
} // namespace mjcf_shape

/// A MuJoCo MJCF model (https://mujoco.readthedocs.io/en/stable/XMLreference.html) as MuJoCo's compiler resolves it:
/// includes expanded, every element's defaults class applied, angles in radians, orientations as quaternions and
/// actuators in their general affine form. Lengths are meters; file paths are resolved against the compiler's
/// `meshdir` and `texturedir`. What MuJoCo simulates that the engine does not (spatial tendons, flex equalities,
/// inactive equalities, contact pairs and excludes, actuator dynamics, non-joint transmissions, ellipsoid, height field
/// and SDF geoms) is an error rather than left out.
struct MjcfModel {
    /// A frame in its parent body's frame.
    struct Pose {
        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    };

    using Sphere = mjcf_shape::Sphere;
    using Capsule = mjcf_shape::Capsule;
    using Cylinder = mjcf_shape::Cylinder;
    using Box = mjcf_shape::Box;
    using Plane = mjcf_shape::Plane;
    using Mesh = mjcf_shape::Mesh;
    using Shape = std::variant<Sphere, Capsule, Cylinder, Box, Plane, Mesh>;

    struct Geom {
        std::string name;
        Pose pose;
        Shape shape;
        u32 contype{1};
        u32 conaffinity{1};
        i32 condim{3};
        i32 group{0};
        i32 priority{0};
        /// Sliding, torsional and rolling friction.
        Eigen::Vector3d friction{1.0, 0.005, 0.0001};
        /// The geom's `solref` and `solimp` when it or its class gives either; none keeps the engine's near-rigid
        /// contact rather than MuJoCo's default softness.
        Option<physics::SoftConstraint> softness;
        /// The geom's mass for the body's inertia, which overrides `density`.
        Option<f64> mass;
        f64 density{1000.0};
        /// The geom's own rgba, else its material's, else MuJoCo's gray.
        Eigen::Vector4d rgba{0.5, 0.5, 0.5, 1.0};
        /// An index into `materials`.
        Option<usize> material;
    };

    enum class JointType : u8 { Hinge, Slide, Ball, Free };
    struct Joint {
        std::string name;
        JointType type{JointType::Hinge};
        /// The point a hinge turns about and a ball pivots on, in the body's frame; a free joint's is the origin.
        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        /// Unit length, in the body's frame.
        Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
        Option<physics::Interval> range;
        f64 damping{0.0};
        f64 frictionloss{0.0};
        f64 armature{0.0};
        f64 stiffness{0.0};
        f64 springref{0.0};
    };

    /// The mass, the center of mass and the rotational inertia about it along the body's axes.
    struct Inertial {
        f64 mass{0.0};
        Eigen::Vector3d center{Eigen::Vector3d::Zero()};
        Eigen::Matrix3d rotational{Eigen::Matrix3d::Zero()};
    };

    struct Site {
        std::string name;
        Pose pose;
    };

    struct Body {
        /// Unique; an unnamed body is named `body<index>`.
        std::string name;
        /// An index into `bodies` that precedes the body; none for the world.
        Option<usize> parent;
        Pose pose;
        /// The body's `<inertial>`; none for one whose inertia comes from its geoms (`inertia_from_geoms`).
        Option<Inertial> inertial;
        /// Whether the inertia sums the geoms' (MuJoCo's `inertiafromgeom`), with `inertial` none.
        bool inertia_from_geoms{false};
        /// In the order MuJoCo composes them: each moves the body further about its own position and axis.
        std::vector<Joint> joints;
        std::vector<Geom> geoms;
        std::vector<Site> sites;
    };

    struct MeshAsset {
        std::string name;
        std::filesystem::path file;
        Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
    };
    struct Material {
        std::string name;
        Eigen::Vector4d rgba{Eigen::Vector4d::Ones()};
        /// A 2D texture's image file.
        Option<std::filesystem::path> texture;
    };

    /// A joint's actuator: its force is `gain * control + bias[0] + bias[1] * length + bias[2] * velocity`, the
    /// length and velocity `gear` times the joint's, clamped to `force_range`, and the joint feels `gear` times it.
    struct Actuator {
        std::string name;
        std::string joint;
        f64 gear{1.0};
        f64 gain{1.0};
        Eigen::Vector3d bias{Eigen::Vector3d::Zero()};
        Option<physics::Interval> control_range;
        Option<physics::Interval> force_range;
    };

    /// A connect or weld `<equality>`: `frame1` on `body1` and `frame2` on `body2` (indices into `bodies`) coincide, in
    /// position for a connect and wholly for a weld. MuJoCo's anchors, relpose and sites are resolved at qpos0, the
    /// bodies' `pose`s: a connect's frame2 is its anchor seen from body2 there, a weld's frame1 body2's anchor frame
    /// seen from body1 unless relpose gives it.
    struct Loop {
        enum class Kind : u8 { Connect, Weld };
        std::string name;
        Kind kind{Kind::Connect};
        usize body1{0};
        usize body2{0};
        Pose frame1;
        Pose frame2;
        /// The equality's solref and solimp when it or its class gives either; none is near-rigid.
        Option<physics::SoftConstraint> softness;
    };
    /// A joint or tendon `<equality>`: `first`'s coordinate (a tendon's length) is the polynomial a0 .. a4 of
    /// `second`'s, or a0 without a second, each from its value at qpos0, which is 0.
    struct Coupling {
        enum class Kind : u8 { Joint, Tendon };
        std::string name;
        Kind kind{Kind::Joint};
        std::string first;
        Option<std::string> second;
        std::array<f64, 5> polynomial{0.0, 1.0, 0.0, 0.0, 0.0};
        Option<physics::SoftConstraint> softness;
    };
    /// A fixed `<tendon>`: the length `sum coefficient q` over hinge and slide joints, a spring of `stiffness` toward
    /// the dead band `spring`, viscous `damping`, dry friction up to `frictionloss`, and a limit to `range`, soft by
    /// its `solreflimit` and `solimplimit`.
    struct Tendon {
        std::string name;
        std::vector<std::pair<std::string, f64>> joints;
        Option<physics::Interval> range;
        f64 stiffness{0.0};
        physics::Interval spring;
        f64 damping{0.0};
        f64 frictionloss{0.0};
        Option<physics::SoftConstraint> softness;
    };

    std::string name;
    std::filesystem::path path;
    /// The model file and every file it includes.
    std::vector<std::filesystem::path> sources;
    /// The world first, then every body after its parent in document order.
    std::vector<Body> bodies;
    std::vector<MeshAsset> meshes;
    std::vector<Material> materials;
    std::vector<Actuator> actuators;
    std::vector<Loop> loops;
    std::vector<Coupling> couplings;
    std::vector<Tendon> tendons;

    /// Reads and compiles the model at `path`. Bodies, joints, geoms, sites, meshes, materials, actuators and tendons
    /// are uniquely named among their kind, and every reference resolves.
    static Result<MjcfModel, std::string> read(const std::filesystem::path &path);

    /// The body named `name`, none if there is none.
    const Body *body(const std::string &name) const;
    /// The files the model reads: its sources, meshes and textures.
    std::vector<std::filesystem::path> files() const;
};

} // namespace robotics
} // namespace vernon

#endif
