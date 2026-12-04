#include "robotics/robot_build.h"

#include "geometry/surface_mesh/shapes.h"
#include "model/import/importer.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "render/material/asset/material_provider.h"
#include "render/scene/mesh_geometry.h"
#include "utils/fnv_hash.h"
#include "utils/format.hpp"

namespace vernon {
namespace robotics {

using physics::kinematics::JointPose;

Result<RobotBuild, std::string> RobotBuild::create(const std::string &name, const asset::AssetId &id,
                                                   const RobotSources &sources,
                                                   const std::vector<ActuatorGroup> &groups) {
    std::vector<std::regex> patterns;
    for (const ActuatorGroup &group : groups) {
        try {
            patterns.emplace_back(group.joints, std::regex::ECMAScript);
        } catch (const std::regex_error &error) {
            return Err("actuator group '" + group.joints + "' is not a regular expression: " + error.what());
        }
    }
    RobotBuild build(id, sources, groups, std::move(patterns));
    build.robot_.prefab.nodes.push_back({name, std::monostate{}, JointPose{}, {}});
    return Ok(std::move(build));
}

RobotBuild::RobotBuild(const asset::AssetId &id, const RobotSources &sources, const std::vector<ActuatorGroup> &groups,
                       std::vector<std::regex> patterns)
    : id_(id), sources_(sources), groups_(groups), patterns_(std::move(patterns)), matches_(groups.size(), 0) {}

asset::AssetId RobotBuild::part(std::string_view directory, std::string_view leaf) const {
    return asset::AssetId(id_.string() + "/" + std::string(directory) + "/" + std::string(leaf));
}

Result<Unit, std::string> RobotBuild::skeleton(SkeletonAsset skeleton, bool self_collision) {
    if (auto valid = skeleton.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const asset::AssetId skeleton_id = part("skeletons", "skeleton");
    robot_.prefab.skeletons.push_back({skeleton_id, usize{0}, self_collision});
    robot_.skeletons.emplace_back(skeleton_id, std::move(skeleton));
    return Ok(unit);
}

void RobotBuild::body(const PrefabAsset::Place &at, const std::string &name, const physics::BodyInertia &inertia) {
    const asset::AssetId body_id = part("bodies", body_leaves_.take(name, "body"));
    robot_.prefab.bodies.push_back({at, Option<asset::AssetId>(body_id)});
    robot_.bodies.emplace_back(body_id, physics::BodyAsset{inertia});
}

Result<asset::AssetId, std::string> RobotBuild::material(const RobotColor &color) {
    std::string key = color.texture ? color.texture->generic_string() : std::string();
    for (const f64 channel : color.rgba) {
        key += utils::format(" {}", channel);
    }
    if (const auto found = materials_.find(key); found != materials_.end()) {
        return Ok(found->second);
    }
    // rgba.w is opacity (1 = opaque).
    ImportedMaterial imported{
        color.name.empty() ? "material" : color.name, render::material::phongLitMaterial(color.rgba.cast<f32>()), {}};
    if (color.texture) {
        imported.maps.base_color = ImportedTexture::file(*color.texture, render::TextureContent::Color);
    }
    auto id = sources_.material(imported);
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    materials_.emplace(key, id.unwrap());
    return id;
}

Result<const PrefabAsset *, std::string> RobotBuild::model(const std::filesystem::path &file) {
    u64 hash = utils::fnv_offset;
    if (!utils::fnvFile(hash, file)) {
        return Err("cannot read " + file.string());
    }
    if (const auto found = models_.find(hash); found != models_.end()) {
        return Ok(static_cast<const PrefabAsset *>(&found->second));
    }
    auto scene = sources_.import(file);
    if (!scene) {
        return Err(std::move(scene).unwrap_err());
    }
    std::vector<asset::AssetId> material_ids;
    for (const ImportedMaterial &imported : scene.unwrap().materials) {
        auto id = sources_.material(imported);
        if (!id) {
            return Err(std::move(id).unwrap_err());
        }
        material_ids.push_back(id.unwrap());
    }
    auto split = splitSceneSources(scene.unwrap(), part("models", model_leaves_.take(file.stem().string(), "model")),
                                   material_ids);
    if (!split) {
        return Err(file.string() + ": " + split.unwrap_err());
    }
    ModelSources &assets = split.unwrap();
    for (const auto &[mesh_id, mesh] : assets.meshes) {
        slots_[mesh_id.string()] = meshSlots(mesh.mesh);
    }
    robot_.meshes.insert(robot_.meshes.end(), assets.meshes.begin(), assets.meshes.end());
    robot_.skeletons.insert(robot_.skeletons.end(), assets.skeletons.begin(), assets.skeletons.end());
    robot_.animations.insert(robot_.animations.end(), assets.animations.begin(), assets.animations.end());
    return Ok(static_cast<const PrefabAsset *>(&models_.emplace(hash, std::move(assets.prefab)).first->second));
}

Result<asset::AssetId, std::string> RobotBuild::primitive(const std::string &key, std::string_view leaf,
                                                          geometry::SurfaceMesh mesh) {
    if (const auto found = primitives_.find(key); found != primitives_.end()) {
        return Ok(found->second);
    }
    const asset::AssetId mesh_id = part("meshes", mesh_leaves_.take(leaf, "mesh"));
    slots_[mesh_id.string()] = meshSlots(mesh);
    robot_.meshes.emplace_back(mesh_id, MeshPart{std::move(mesh), {}, none});
    primitives_.emplace(key, mesh_id);
    return Ok(mesh_id);
}

std::map<u32, asset::AssetId> RobotBuild::override(const asset::AssetId &mesh,
                                                   const Option<asset::AssetId> &material) const {
    std::map<u32, asset::AssetId> materials;
    if (material) {
        for (const u32 slot : slots_.at(mesh.string())) {
            materials.emplace(slot, *material);
        }
    }
    return materials;
}

Result<Unit, std::string> RobotBuild::drawModel(const PrefabAsset::Parent &parent, const std::string &name,
                                                const JointPose &pose, const std::filesystem::path &file,
                                                const Eigen::Vector3d &scale, const Option<asset::AssetId> &material) {
    auto scaled = utils::VectorScaleTransform<f64, 3>::from(pose.rotation(), scale, pose.translation());
    if (!scaled) {
        return Err(std::string("its mesh scale is not invertible"));
    }
    auto imported = model(file);
    if (!imported) {
        return Err(std::move(imported).unwrap_err());
    }
    PrefabAsset drawn = *imported.unwrap();
    if (material) {
        for (PrefabAsset::Node &node : drawn.nodes) {
            for (PrefabAsset::Renderer &renderer : node.renderers) {
                renderer.materials = override(renderer.mesh, material);
            }
        }
    }
    robot_.prefab.nodes.push_back({name, parent, std::move(scaled).unwrap(), {}});
    appendPrefab(robot_.prefab, drawn, robot_.prefab.nodes.size() - 1);
    return Ok(unit);
}

Result<Unit, std::string> RobotBuild::drawPrimitive(const PrefabAsset::Parent &parent, const std::string &name,
                                                    const JointPose &pose, const physics::ColliderShape &shape,
                                                    const Option<asset::AssetId> &material) {
    // The shapes' cylinders and capsules lie along z, the meshes' along y.
    const JointPose y_to_z =
        JointPose::from(
            utils::Rotation<f64, 3>::from(Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix())
                .expect("a quarter turn is a rotation"),
            Eigen::Vector3d::Zero())
            .expect("a rotation is finite");
    JointPose at = pose;
    Result<asset::AssetId, std::string> mesh_id = Err(std::string());
    if (const auto *box = std::get_if<geometry::Box3f>(&shape)) {
        const Eigen::Vector3f &size = box->size();
        mesh_id =
            primitive(utils::format("box {} {} {}", size.x(), size.y(), size.z()), "box", geometry::boxMesh(size));
    } else if (const auto *cylinder = std::get_if<geometry::Cylinderf>(&shape)) {
        mesh_id = primitive(utils::format("cylinder {} {}", cylinder->length(), cylinder->radius()), "cylinder",
                            geometry::cylinderMesh(cylinder->length(), cylinder->radius()));
        at = at * y_to_z;
    } else if (const auto *capsule = std::get_if<geometry::Capsule3f>(&shape)) {
        mesh_id = primitive(utils::format("capsule {} {}", capsule->length(), capsule->radius()), "capsule",
                            geometry::capsuleMesh(capsule->length(), capsule->radius()));
        at = at * y_to_z;
    } else if (const auto *sphere = std::get_if<geometry::Sphere3f>(&shape)) {
        mesh_id =
            primitive(utils::format("sphere {}", sphere->radius()), "sphere", geometry::sphereMesh(sphere->radius()));
    } else {
        return Err(std::string("only a sphere, box, cylinder or capsule is drawn as a primitive"));
    }
    if (!mesh_id) {
        return Err(std::move(mesh_id).unwrap_err());
    }
    PrefabAsset::Renderer renderer{name, mesh_id.unwrap(), override(mesh_id.unwrap(), material), none};
    robot_.prefab.nodes.push_back({name, parent, at, {std::move(renderer)}});
    return Ok(unit);
}

Result<geometry::SurfaceMesh, std::string> RobotBuild::surface(const std::filesystem::path &file,
                                                               const Eigen::Vector3d &scale) {
    auto scene = sources_.import(file);
    if (!scene) {
        return Err(std::move(scene).unwrap_err());
    }
    const ImportedScene &imported = scene.unwrap();
    std::vector<Eigen::Vector3f> positions;
    std::vector<u32> face_sizes;
    std::vector<geometry::PointIndex> corners;
    for (usize node = 0; node < imported.nodes.size(); ++node) {
        for (const ImportedRenderer &renderer : imported.nodes[node].renderers) {
            const geometry::SurfaceMesh &surface = imported.meshes[renderer.mesh].mesh;
            const u32 first = static_cast<u32>(positions.size());
            for (const Eigen::Vector3f &position : surface.positions()) {
                Eigen::Vector3d point = position.cast<f64>();
                for (Option<usize> at = node; at; at = imported.nodes[*at].parent) {
                    point = utils::mapPoint(imported.nodes[*at].parent_from_local, point);
                }
                positions.push_back(scale.cwiseProduct(point).cast<f32>());
            }
            for (const geometry::FaceIndex face : surface.faces()) {
                u32 size = 0;
                for (const geometry::CornerIndex corner : surface.faceCorners(face)) {
                    corners.push_back(geometry::PointIndex(first + surface.cornerPoint(corner).value));
                    ++size;
                }
                face_sizes.push_back(size);
            }
        }
    }
    return geometry::SurfaceMesh::fromPolygons(std::move(positions), face_sizes, std::move(corners));
}

Result<std::pair<asset::AssetId, geometry::SurfaceMesh>, std::string>
RobotBuild::collisionMesh(const std::filesystem::path &file, const Eigen::Vector3d &scale) {
    const std::string key = utils::format("{} {} {} {}", file.generic_string(), scale.x(), scale.y(), scale.z());
    if (const auto found = collision_meshes_.find(key); found != collision_meshes_.end()) {
        return Ok(found->second);
    }
    auto made = surface(file, scale);
    if (!made) {
        return Err(std::move(made).unwrap_err());
    }
    const asset::AssetId id = part("collision_meshes", collision_mesh_leaves_.take(file.stem().string(), "mesh"));
    robot_.collision_meshes.emplace_back(id, MeshPart{made.unwrap(), {}, none});
    return Ok(collision_meshes_.emplace(key, std::make_pair(id, std::move(made).unwrap())).first->second);
}

asset::AssetId RobotBuild::physicsMaterial(const physics::ContactMaterial &contact) {
    const physics::PhysicsMaterialAsset asset{contact, none, none, none, none, none};
    const std::string key = physics::physicsMaterialJson(asset::AssetId("key"), asset)["contact"].dump();
    if (const auto found = physics_materials_.find(key); found != physics_materials_.end()) {
        return found->second;
    }
    const asset::AssetId id = part("physics_materials", physics_material_leaves_.take("contact", "contact"));
    robot_.physics_materials.emplace_back(id, asset);
    physics_materials_.emplace(key, id);
    return id;
}

Result<Unit, std::string> RobotBuild::collide(const PrefabAsset::Place &at, const std::string &name,
                                              std::vector<physics::ColliderAsset::Shape> shapes,
                                              const physics::CollisionFilter &filter, Option<ColliderRecipe> recipe) {
    if (!recipe) {
        recipe.emplace();
        for (const physics::ColliderAsset::Shape &shape : shapes) {
            recipe->shapes.push_back({shape.shape, shape.pose, shape.material});
        }
    }
    physics::ColliderAsset collider{std::move(shapes)};
    if (auto valid = collider.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const asset::AssetId collider_id = part("colliders", collider_leaves_.take(name, "collider"));
    robot_.prefab.collisions.push_back({name, at, collider_id, filter});
    robot_.colliders.emplace_back(collider_id, std::move(collider));
    robot_.collider_recipes.emplace_back(collider_id, std::move(*recipe));
    return Ok(unit);
}

Result<const ActuatorGroup *, std::string> RobotBuild::group(const std::string &joint) {
    Option<usize> group;
    for (usize index = 0; index < groups_.size(); ++index) {
        if (!std::regex_match(joint, patterns_[index])) {
            continue;
        }
        if (group) {
            return Err("joint " + joint + " matches actuator groups '" + groups_[*group].joints + "' and '" +
                       groups_[index].joints + "'");
        }
        group = index;
        ++matches_[index];
    }
    return Ok(group ? &groups_[*group] : static_cast<const ActuatorGroup *>(nullptr));
}

asset::AssetId RobotBuild::motor(const std::string &joint, const physics::MotorAsset &motor) {
    const asset::AssetId id = part("motors", motor_leaves_.take(joint, "motor"));
    robot_.motors.emplace_back(id, motor);
    return id;
}

Result<RobotAssets, std::string> RobotBuild::finish() && {
    for (usize index = 0; index < groups_.size(); ++index) {
        if (matches_[index] == 0) {
            return Err("actuator group '" + groups_[index].joints + "' matches no revolute or prismatic joint");
        }
    }
    if (auto valid = robot_.prefab.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(robot_));
}

} // namespace robotics
} // namespace vernon
