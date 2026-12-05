#ifndef VERNON_ROBOTICS_ROBOT_BUILD_H
#define VERNON_ROBOTICS_ROBOT_BUILD_H

#include "robotics/robot_assets.h"

#include <map>
#include <regex>
#include <set>
#include <string>
#include <vector>

namespace vernon {
namespace robotics {

/// A visual's color, its alpha the opacity, and the image its base color samples.
struct RobotColor {
    std::string name;
    Eigen::Vector4d rgba{Eigen::Vector4d::Ones()};
    Option<std::filesystem::path> texture;
};

/// The assets a robot description splits into (`splitRobot`), gathered part by part and named under the robot's id.
/// Node 0 of the prefab is the robot's root. Model files, primitive meshes, materials and physics materials are made
/// once each, however many parts use them.
class RobotBuild {
public:
    /// Fails for a group whose `joints` is not a regular expression.
    static Result<RobotBuild, std::string> create(const std::string &name, const asset::AssetId &id,
                                                  const RobotSources &sources,
                                                  const std::vector<ActuatorGroup> &groups);

    PrefabAsset &prefab() { return robot_.prefab; }
    void warn(std::string warning) { robot_.warnings.push_back(std::move(warning)); }

    /// Attaches `skeleton` to the root; its links' colliders meet each other when `self_collision`.
    Result<Unit, std::string> skeleton(SkeletonAsset skeleton, bool self_collision);
    /// Makes the bone or node at `at` a body of `inertia`, its asset named after `name`.
    void body(const PrefabAsset::Place &at, const std::string &name, const physics::BodyInertia &inertia);

    Result<asset::AssetId, std::string> material(const RobotColor &color);
    /// Draws the model file at `file`, scaled by `scale` and placed at `pose` under `parent`; `material` replaces
    /// every material it draws with.
    Result<Unit, std::string> drawModel(const PrefabAsset::Parent &parent, const std::string &name,
                                        const physics::kinematics::JointPose &pose, const std::filesystem::path &file,
                                        const Eigen::Vector3d &scale, const Option<asset::AssetId> &material);
    /// Draws a sphere, box, cylinder or capsule, as `physics::ColliderShape` sizes them along z, at `pose` under
    /// `parent`.
    Result<Unit, std::string> drawPrimitive(const PrefabAsset::Parent &parent, const std::string &name,
                                            const physics::kinematics::JointPose &pose,
                                            const physics::ColliderShape &shape,
                                            const Option<asset::AssetId> &material);

    /// Every surface the model file at `file` draws as one mesh in the file's space, scaled by `scale`.
    Result<geometry::SurfaceMesh, std::string> surface(const std::filesystem::path &file, const Eigen::Vector3d &scale);
    /// `surface` as a collision mesh asset, made once per file and scale.
    Result<std::pair<asset::AssetId, geometry::SurfaceMesh>, std::string>
    collisionMesh(const std::filesystem::path &file, const Eigen::Vector3d &scale);
    /// The physics material of `contact`.
    asset::AssetId physicsMaterial(const physics::ContactMaterial &contact);
    /// A collision named `name` at `at`, of `shapes` placed in its space, which `recipe` makes; without a recipe the
    /// shapes are given whole.
    Result<Unit, std::string> collide(const PrefabAsset::Place &at, const std::string &name,
                                      std::vector<physics::ColliderAsset::Shape> shapes,
                                      const physics::CollisionFilter &filter, Option<ColliderRecipe> recipe = none);

    /// The actuator group whose `joints` match all of `joint`; none for none, and an error for two.
    Result<const ActuatorGroup *, std::string> group(const std::string &joint);
    /// The motor asset of `joint`'s actuator.
    asset::AssetId motor(const std::string &joint, const physics::MotorAsset &motor);

    /// The assets; fails for an actuator group that matched no joint or a prefab that is not valid.
    Result<RobotAssets, std::string> finish() &&;

private:
    RobotBuild(const asset::AssetId &id, const RobotSources &sources, const std::vector<ActuatorGroup> &groups,
               std::vector<std::regex> patterns);

    asset::AssetId part(std::string_view directory, std::string_view leaf) const;
    /// The prefab of a model file, split once per content.
    Result<const PrefabAsset *, std::string> model(const std::filesystem::path &file);
    /// The mesh of a primitive shape, made once per shape.
    Result<asset::AssetId, std::string> primitive(const std::string &key, std::string_view leaf,
                                                  geometry::SurfaceMesh mesh);
    /// Material ids replacing every slot of `mesh` with `material`; none for none.
    std::map<u32, asset::AssetId> override(const asset::AssetId &mesh, const Option<asset::AssetId> &material) const;

    asset::AssetId id_;
    const RobotSources &sources_;
    const std::vector<ActuatorGroup> &groups_;
    std::vector<std::regex> patterns_;
    std::vector<usize> matches_;
    RobotAssets robot_;
    std::map<std::string, asset::AssetId> materials_;
    std::map<std::string, asset::AssetId> physics_materials_;
    std::map<u64, PrefabAsset> models_;
    std::map<std::string, asset::AssetId> primitives_;
    std::map<std::string, std::pair<asset::AssetId, geometry::SurfaceMesh>> collision_meshes_;
    LeafNames collision_mesh_leaves_;
    /// The material slots of each mesh the robot draws, by id.
    std::map<std::string, std::set<u32>> slots_;
    LeafNames body_leaves_;
    LeafNames collider_leaves_;
    LeafNames mesh_leaves_;
    LeafNames model_leaves_;
    LeafNames motor_leaves_;
    LeafNames physics_material_leaves_;
};
} // namespace robotics
} // namespace vernon

#endif
