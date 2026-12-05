#ifndef VERNON_ROBOTICS_ROBOT_ASSETS_H
#define VERNON_ROBOTICS_ROBOT_ASSETS_H

#include "model/model_cook.h"
#include "model/model_import.h"
#include "model/prefab_cook.h"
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
    /// Not built (`MeshPart`): import writes them as they are, and a cook builds them (`buildMeshes`).
    std::vector<std::pair<asset::AssetId, MeshPart>> meshes;
    std::vector<std::pair<asset::AssetId, AnimationAsset>> animations;
    std::vector<std::pair<asset::AssetId, physics::ColliderAsset>> colliders;
    /// What each collider is made of, by the collider's id: a mesh collision as the mesh it is cut from, which import
    /// writes in place of the computed shapes, as they are derived data (assets/design.md, "Layer rule").
    std::vector<std::pair<asset::AssetId, ColliderRecipe>> collider_recipes;
    /// The surfaces mesh collisions are cut from, in their link's mesh space: meshes nothing draws.
    std::vector<std::pair<asset::AssetId, MeshPart>> collision_meshes;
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

/// Imports `robot` as the Layer 2 assets of `id` into the new folder `folder` (`importInto`, assets/design.md
/// "Import"): its prefab, with its colliders and bodies inline and its actuators as prefab actuators, recording
/// `provenance`; its meshes, skeleton, animations, physics materials and motors as their documents; and the meshes its
/// mesh collisions are cut from, which the prefab's colliders name (`MeshShape`). `import` reads the model files its
/// visuals and collisions name. The `AssetService` must serve the built-in lit materials.
Result<ImportResult, std::string>
importRobot(const RobotDescription &robot, const asset::AssetId &id, const std::filesystem::path &folder,
            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
            const std::function<Result<ImportedScene, std::string>(const std::filesystem::path &path)> &import,
            const ImportProvenance &provenance, bool replace);

} // namespace robotics
} // namespace vernon

#endif
