#ifndef VERNON_ROBOTICS_ROBOT_ASSETS_H
#define VERNON_ROBOTICS_ROBOT_ASSETS_H

#include "model/model_cook.h"
#include "physics/physics_assets.h"
#include "robotics/urdf.h"

#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace vernon {
namespace robotics {

inline constexpr std::string_view robot_manifest_suffix = ".robot.json";

/// How the root links no URDF joint attaches to the world attach to what the robot is spawned under: by a free joint
/// (a floating base) or a fixed one.
struct RobotOptions {
    JointType base{JointType::Free};
    /// A link with visuals but no collision collides with its visuals' geometry. URDF leaves a link out of contact by
    /// giving it no collision, so this is for robots described by their visuals alone.
    bool collision_from_visuals{false};
};

/// Drives the revolute and prismatic joints whose whole names match `joints`, an ECMAScript regular expression, with
/// `motor` through `gear`; without one, through the joint's transmission's mechanical reduction, or 1 without either.
struct ActuatorGroup {
    std::string joints;
    asset::AssetId motor;
    Option<f64> gear;
    Option<physics::Interval> control_range;
};

/// The assets a URDF splits into, each named under the robot's id: the prefab, whose node 0 is the robot's root, named
/// as the robot, with its skeleton attached; the skeleton, a bone per link but `world`; a body per bone; a collider per
/// URDF collision; the meshes of primitive visuals and of the model files mesh visuals import, and what those files
/// hold beside; and a torque motor per transmission no actuator group drives.
struct RobotAssets {
    PrefabAsset prefab;
    std::vector<std::pair<asset::AssetId, SkeletonAsset>> skeletons;
    std::vector<std::pair<asset::AssetId, MeshAsset>> meshes;
    std::vector<std::pair<asset::AssetId, AnimationAsset>> animations;
    std::vector<std::pair<asset::AssetId, physics::ColliderAsset>> colliders;
    std::vector<std::pair<asset::AssetId, physics::BodyAsset>> bodies;
    std::vector<std::pair<asset::AssetId, physics::MotorAsset>> motors;
    /// What the URDF holds that the assets leave out: mesh collisions, and transmissions of joints that cannot move.
    std::vector<std::string> warnings;
};

/// Where splitting gets material instances and the scenes of the model files mesh visuals draw.
struct RobotSources {
    std::function<Result<asset::AssetId, std::string>(const ImportedMaterial &material)> material;
    std::function<Result<ImportedScene, std::string>(const std::filesystem::path &path)> import;
};

/// Splits `urdf` into assets named under `id`. A URDF material replaces every material of the visual using it. Every
/// actuator group drives some joint, and no joint is driven by two.
Result<RobotAssets, std::string> splitRobot(const UrdfModel &urdf, const asset::AssetId &id,
                                            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
                                            const RobotSources &sources);

/// An authored `*.robot.json`: the robot `id` cooks from the URDF `source`, relative to the manifest, with a `base`
/// of "free" (the default) or "fixed" and `actuators`, each `{joints, motor, gear?, control_range?: [lower, upper]}`.
struct RobotManifest {
    asset::AssetId id;
    std::filesystem::path source;
    RobotOptions options;
    std::vector<ActuatorGroup> actuators;
    std::filesystem::path manifest_path;

    static Result<RobotManifest, std::string> parse(const std::filesystem::path &manifest_path);
};

/// `*.robot.json`: the split assets as `<id>.vprefab` and the parts under `<id>/`, with the material instances, masked
/// materials and cooked textures the visuals draw.
CookKind robotCookKind();

/// The prefab of the URDF at `path`, split (`splitRobot`) with no actuator groups on its first import since the
/// providers were cleared and inserted into them as `transient/robot/<hash of the path and options>`. Warnings are
/// logged.
Result<asset::AssetHandle<PrefabAsset>, std::string> importRobot(const std::filesystem::path &path,
                                                                 const RobotOptions &options = {});

/// Places the URDF at `path` (`importRobot`) simulated in world space (`physics::spawnSimulated`) and returns its
/// root, the root of its articulation, which owns everything placed for it. Nothing is left in `world` on an error.
Result<world::Entity, std::string> spawnRobot(world::World &world, const std::filesystem::path &path,
                                              const RobotOptions &options = {});

} // namespace robotics
} // namespace vernon

#endif
