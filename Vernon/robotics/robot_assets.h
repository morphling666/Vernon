#ifndef VERNON_ROBOTICS_ROBOT_ASSETS_H
#define VERNON_ROBOTICS_ROBOT_ASSETS_H

#include "model/model_cook.h"
#include "physics/physics_assets.h"
#include "robotics/mjcf.h"
#include "robotics/urdf.h"

#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace vernon {
namespace robotics {

inline constexpr std::string_view robot_manifest_suffix = ".robot.json";

/// Options only a URDF takes: MJCF states both in the document, a free joint for a floating base and contype and
/// conaffinity for what collides.
struct RobotOptions {
    /// How the root links no URDF joint attaches to the world attach to what the robot is spawned under: by a free
    /// joint (a floating base, the default) or a fixed one.
    Option<JointType> base;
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

/// The assets a robot description splits into, each named under the robot's id: the prefab, whose node 0 is the
/// robot's root, named as the robot, with its skeleton attached; the skeleton, a bone per link (URDF) or moving body
/// joint (MJCF); a body per link; a collider per collision; the physics materials of the contact properties the
/// description states; the meshes of primitive visuals and of the model files mesh visuals import, and what those files
/// hold beside; and a motor per actuator no actuator group overrides.
struct RobotAssets {
    PrefabAsset prefab;
    std::vector<std::pair<asset::AssetId, SkeletonAsset>> skeletons;
    std::vector<std::pair<asset::AssetId, MeshAsset>> meshes;
    std::vector<std::pair<asset::AssetId, AnimationAsset>> animations;
    std::vector<std::pair<asset::AssetId, physics::ColliderAsset>> colliders;
    std::vector<std::pair<asset::AssetId, physics::BodyAsset>> bodies;
    std::vector<std::pair<asset::AssetId, physics::PhysicsMaterialAsset>> physics_materials;
    std::vector<std::pair<asset::AssetId, physics::MotorAsset>> motors;
    /// What the description holds that the assets change or leave out.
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

/// Splits `mjcf` into assets named under `id`, as MuJoCo compiles it: geoms collide by contype and conaffinity
/// (`physics::CollisionFilter`'s low and high 16 bits), the links of the skeleton with each other, and a geom draws
/// when its group is below 3. A motor, position or velocity actuator becomes a motor of that control; an actuator group
/// replaces the actuators of the joints it matches and drives others. `options` must be the defaults.
Result<RobotAssets, std::string> splitRobot(const MjcfModel &mjcf, const asset::AssetId &id,
                                            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
                                            const RobotSources &sources);

using RobotDescription = std::variant<UrdfModel, MjcfModel>;

/// Reads the URDF (`*.urdf`) or MJCF (`*.xml`) at `path`.
Result<RobotDescription, std::string> readRobot(const std::filesystem::path &path);
/// The files `robot` reads beside its own.
std::vector<std::filesystem::path> robotFiles(const RobotDescription &robot);

/// An authored `*.robot.json`: the robot `id` cooks from the URDF or MJCF `source`, relative to the manifest, with
/// `actuators`, each `{joints, motor, gear?, control_range?: [lower, upper]}`, and for a URDF a `base` of "free" or
/// "fixed" and `collision_from_visuals`.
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

/// The prefab of the URDF or MJCF at `path`, split (`splitRobot`) with no actuator groups on its first import since the
/// providers were cleared and inserted into them as `transient/robot/<hash of the path and options>`. Warnings are
/// logged.
Result<asset::AssetHandle<PrefabAsset>, std::string> importRobot(const std::filesystem::path &path,
                                                                 const RobotOptions &options = {});

/// Places the robot at `path` (`importRobot`) simulated in world space (`physics::spawnSimulated`) and returns its
/// root, the root of its articulation, which owns everything placed for it. Nothing is left in `world` on an error.
Result<world::Entity, std::string> spawnRobot(world::World &world, const std::filesystem::path &path,
                                              const RobotOptions &options = {});

} // namespace robotics
} // namespace vernon

#endif
