#include "robotics/robot_assets.h"

#include "asset/asset_document.h"
#include "geometry/algorithm/convex_decompose.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/import/importer.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/prefab_physics.h"
#include "render/material/asset/material_provider.h"
#include "render/scene/mesh_geometry.h"
#include "utils/fnv_hash.h"
#include "utils/format.hpp"
#include "utils/log.h"
#include "world/owned_by.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <regex>
#include <set>
#include <system_error>

namespace vernon {
namespace robotics {
namespace {

using physics::kinematics::JointPose;
using Model = UrdfModel;

constexpr u32 robot_manifest_version = 1;

Result<JointPose, std::string> originPose(const Model::Origin &origin) {
    auto rotation = utils::Rotation<f64, 3>::fromRollPitchYaw(origin.rpy);
    if (!rotation) {
        return Err(std::string("an origin's rpy is not a rotation"));
    }
    auto pose = JointPose::from(std::move(rotation).unwrap(), origin.xyz);
    if (!pose) {
        return Err(std::string("an origin's xyz is not finite"));
    }
    return Ok(std::move(pose).unwrap());
}

/// The inertia about the center of mass along the link's axes, from the URDF's along the inertial origin's axes.
Result<physics::BodyInertia, std::string> linkInertia(const Model::Inertial &inertial) {
    auto rotation = utils::Rotation<f64, 3>::fromRollPitchYaw(inertial.origin.rpy);
    if (!rotation) {
        return Err(std::string("an inertial origin's rpy is not a rotation"));
    }
    const Eigen::Matrix3d &link_from_inertial = rotation.unwrap().matrix();
    return Ok(physics::BodyInertia{
        inertial.mass, link_from_inertial * inertial.inertia * link_from_inertial.transpose(), inertial.origin.xyz});
}

bool actuatable(Model::JointType type) {
    return type == Model::JointType::Revolute || type == Model::JointType::Continuous ||
           type == Model::JointType::Prismatic;
}

Result<SkeletonAsset::Joint, std::string> skeletonJoint(const Model::Joint &joint) {
    SkeletonAsset::Joint converted;
    converted.name = joint.name;
    converted.axis = joint.axis;
    converted.damping = joint.damping;
    converted.frictionloss = joint.friction;
    const Option<physics::Interval> range =
        joint.lower && joint.upper ? Option<physics::Interval>(physics::Interval{*joint.lower, *joint.upper}) : none;
    switch (joint.type) {
    case Model::JointType::Revolute:
        converted.type = JointType::Revolute;
        converted.range = range;
        break;
    case Model::JointType::Continuous:
        converted.type = JointType::Revolute;
        break;
    case Model::JointType::Prismatic:
        converted.type = JointType::Prismatic;
        converted.range = range;
        break;
    case Model::JointType::Fixed:
        converted.type = JointType::Fixed;
        break;
    case Model::JointType::Floating:
        converted.type = JointType::Free;
        break;
    case Model::JointType::Planar:
        return Err("joint " + joint.name + " is planar, which skeletons do not support");
    }
    return Ok(std::move(converted));
}

/// A whole-name matcher of each group's `joints`.
Result<std::vector<std::regex>, std::string> compileGroups(const std::vector<ActuatorGroup> &groups) {
    std::vector<std::regex> compiled;
    for (const ActuatorGroup &group : groups) {
        try {
            compiled.emplace_back(group.joints, std::regex::ECMAScript);
        } catch (const std::regex_error &error) {
            return Err("actuator group '" + group.joints + "' is not a regular expression: " + error.what());
        }
    }
    return Ok(std::move(compiled));
}

class RobotSplitter {
public:
    RobotSplitter(const Model &urdf, const asset::AssetId &id, const RobotOptions &options,
                  const std::vector<ActuatorGroup> &groups, const RobotSources &sources)
        : urdf_(urdf), id_(id), options_(options), groups_(groups), sources_(sources) {}

    Result<RobotAssets, std::string> split() && {
        if (options_.base != JointType::Free && options_.base != JointType::Fixed) {
            return Err(std::string("a robot's base is free or fixed"));
        }
        robot_.prefab.nodes.push_back({urdf_.name, std::monostate{}, JointPose{}, {}});
        for (auto step :
             {&RobotSplitter::skeleton, &RobotSplitter::links, &RobotSplitter::frames, &RobotSplitter::actuators}) {
            if (auto done = (this->*step)(); !done) {
                return Err("robot " + urdf_.name + ": " + done.unwrap_err());
            }
        }
        if (auto valid = robot_.prefab.validate(); !valid) {
            return Err("robot " + urdf_.name + ": " + valid.unwrap_err());
        }
        return Ok(std::move(robot_));
    }

private:
    asset::AssetId part(std::string_view directory, std::string_view leaf) const {
        return asset::AssetId(id_.string() + "/" + std::string(directory) + "/" + std::string(leaf));
    }

    PrefabAsset::Place place(const std::string &link) const {
        if (link == Model::world_link) {
            return usize{0};
        }
        return PrefabAsset::Bone{0, link};
    }

    PrefabAsset::Parent parent(const std::string &link) const {
        if (link == Model::world_link) {
            return usize{0};
        }
        return PrefabAsset::Bone{0, link};
    }

    /// A bone per link but the world, parents first in document order, each moved by the joint into it; a root no
    /// joint attaches to the world gets the base joint.
    Result<Unit, std::string> skeleton() {
        SkeletonAsset skeleton;
        std::map<std::string, usize> bones;
        std::vector<const Model::Link *> pending;
        for (const Model::Link &link : urdf_.links) {
            if (link.name != Model::world_link) {
                pending.push_back(&link);
            }
        }
        while (!pending.empty()) {
            const usize before = pending.size();
            for (auto link = pending.begin(); link != pending.end();) {
                const Model::Joint *joint = urdf_.jointInto((*link)->name);
                const bool root = joint == nullptr || joint->parent == Model::world_link;
                const auto parent = root ? bones.end() : bones.find(joint->parent);
                if (!root && parent == bones.end()) {
                    ++link;
                    continue;
                }
                SkeletonAsset::Bone bone{(*link)->name, root ? Option<usize>{} : Option<usize>(parent->second),
                                         JointPose{}};
                SkeletonAsset::Joint moving;
                if (joint != nullptr) {
                    auto pose = originPose(joint->origin);
                    auto converted = skeletonJoint(*joint);
                    if (!pose || !converted) {
                        return Err("joint " + joint->name + ": " + (pose ? converted.unwrap_err() : pose.unwrap_err()));
                    }
                    bone.parent_from_local = pose.unwrap();
                    moving = converted.unwrap();
                } else {
                    moving.name = "world_to_" + (*link)->name;
                    moving.type = options_.base;
                    if (urdf_.joint(moving.name) != nullptr) {
                        return Err("its base joint " + moving.name + " would share a URDF joint's name");
                    }
                }
                bones.emplace(bone.name, skeleton.bones.size());
                skeleton.bones.push_back(std::move(bone));
                skeleton.joints.push_back(std::move(moving));
                link = pending.erase(link);
            }
            if (pending.size() == before) {
                return Err("link " + pending.front()->name + " is in a cycle of joints");
            }
        }
        if (auto valid = skeleton.validate(); !valid) {
            return Err(std::move(valid).unwrap_err());
        }
        const asset::AssetId skeleton_id = part("skeletons", "skeleton");
        robot_.prefab.skeletons.push_back({skeleton_id, usize{0}});
        robot_.skeletons.emplace_back(skeleton_id, std::move(skeleton));
        return Ok(unit);
    }

    Result<Unit, std::string> links() {
        for (const Model::Link &link : urdf_.links) {
            if (link.name != Model::world_link) {
                physics::BodyAsset body;
                if (link.inertial) {
                    auto inertia = linkInertia(*link.inertial);
                    if (!inertia) {
                        return Err("link " + link.name + ": " + inertia.unwrap_err());
                    }
                    body.mass = inertia.unwrap();
                } else {
                    body.mass = physics::BodyInertia{};
                }
                const asset::AssetId body_id = part("bodies", body_leaves_.take(link.name, "body"));
                robot_.prefab.bodies.push_back({place(link.name), body_id});
                robot_.bodies.emplace_back(body_id, std::move(body));
            }
            for (usize index = 0; index < link.visuals.size(); ++index) {
                const Model::Visual &visual = link.visuals[index];
                const std::string name = visual.name.value_or(utils::format("{}_visual_{}", link.name, index));
                if (auto added = this->visual(link.name, name, visual); !added) {
                    return Err("visual " + name + " of link " + link.name + ": " + added.unwrap_err());
                }
            }
            for (usize index = 0; index < link.collisions.size(); ++index) {
                const Model::Collision &collision = link.collisions[index];
                const std::string name = collision.name.value_or(utils::format("{}_collision_{}", link.name, index));
                if (auto added = this->collision(link.name, name, collision); !added) {
                    return Err("collision " + name + " of link " + link.name + ": " + added.unwrap_err());
                }
            }
            if (options_.collision_from_visuals && link.collisions.empty()) {
                for (usize index = 0; index < link.visuals.size(); ++index) {
                    const Model::Visual &visual = link.visuals[index];
                    const std::string name = utils::format("{}_visual_collision_{}", link.name, index);
                    if (auto added = this->collision(link.name, name, {none, visual.origin, visual.geometry}); !added) {
                        return Err("collision " + name + " of link " + link.name + ": " + added.unwrap_err());
                    }
                }
            }
        }
        return Ok(unit);
    }

    Result<asset::AssetId, std::string> material(const Model::Material &material) {
        std::string key = material.texture ? material.texture->generic_string() : std::string();
        const Eigen::Vector4d rgba = material.rgba.value_or(Eigen::Vector4d::Ones());
        for (const f64 channel : rgba) {
            key += utils::format(" {}", channel);
        }
        if (const auto found = materials_.find(key); found != materials_.end()) {
            return Ok(found->second);
        }
        // URDF rgba.w is opacity (1 = opaque).
        ImportedMaterial imported{material.name.empty() ? "material" : material.name,
                                  render::material::phongLitMaterial(rgba.cast<f32>()),
                                  {}};
        if (material.texture) {
            imported.maps.base_color = ImportedTexture::file(*material.texture, render::TextureContent::Color);
        }
        auto id = sources_.material(imported);
        if (!id) {
            return Err(std::move(id).unwrap_err());
        }
        materials_.emplace(key, id.unwrap());
        return id;
    }

    /// The prefab of a mesh visual's model file, split once per content.
    Result<const PrefabAsset *, std::string> model(const std::filesystem::path &file) {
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
        auto split =
            splitScene(scene.unwrap(), part("models", model_leaves_.take(file.stem().string(), "model")), material_ids);
        if (!split) {
            return Err(file.string() + ": " + split.unwrap_err());
        }
        ModelAssets &assets = split.unwrap();
        for (const auto &[mesh_id, mesh] : assets.meshes) {
            std::set<u32> &slots = slots_[mesh_id.string()];
            for (const render::GeometrySection &section : mesh.geometry.sections) {
                slots.insert(section.slot);
            }
        }
        robot_.meshes.insert(robot_.meshes.end(), assets.meshes.begin(), assets.meshes.end());
        robot_.skeletons.insert(robot_.skeletons.end(), assets.skeletons.begin(), assets.skeletons.end());
        robot_.animations.insert(robot_.animations.end(), assets.animations.begin(), assets.animations.end());
        return Ok(static_cast<const PrefabAsset *>(&models_.emplace(hash, std::move(assets.prefab)).first->second));
    }

    /// The mesh of a primitive shape, made once per shape.
    Result<asset::AssetId, std::string> primitive(const std::string &key, std::string_view leaf,
                                                  geometry::SurfaceMesh mesh) {
        if (const auto found = primitives_.find(key); found != primitives_.end()) {
            return Ok(found->second);
        }
        auto geometry = buildGeometry(std::move(mesh));
        if (!geometry) {
            return Err(std::move(geometry).unwrap_err());
        }
        const asset::AssetId mesh_id = part("meshes", mesh_leaves_.take(leaf, "mesh"));
        std::set<u32> &slots = slots_[mesh_id.string()];
        for (const render::GeometrySection &section : geometry.unwrap().sections) {
            slots.insert(section.slot);
        }
        robot_.meshes.emplace_back(mesh_id, MeshAsset{std::move(geometry).unwrap(), {}, none});
        primitives_.emplace(key, mesh_id);
        return Ok(mesh_id);
    }

    /// Material ids replacing every slot of `mesh` with `material`; none for none.
    std::map<u32, asset::AssetId> override(const asset::AssetId &mesh, const Option<asset::AssetId> &material) const {
        std::map<u32, asset::AssetId> materials;
        if (material) {
            for (const u32 slot : slots_.at(mesh.string())) {
                materials.emplace(slot, *material);
            }
        }
        return materials;
    }

    Result<Unit, std::string> visual(const std::string &link, const std::string &name, const Model::Visual &visual) {
        auto pose = originPose(visual.origin);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        Option<asset::AssetId> material;
        if (visual.material) {
            auto id = this->material(*visual.material);
            if (!id) {
                return Err(std::move(id).unwrap_err());
            }
            material = id.unwrap();
        }
        if (const auto *mesh = std::get_if<Model::Mesh>(&visual.geometry)) {
            auto scaled = utils::VectorScaleTransform<f64, 3>::from(pose.unwrap().rotation(), mesh->scale,
                                                                    pose.unwrap().translation());
            if (!scaled) {
                return Err(std::string("its mesh scale is not invertible"));
            }
            auto imported = model(mesh->file);
            if (!imported) {
                return Err(std::move(imported).unwrap_err());
            }
            PrefabAsset drawn = *imported.unwrap();
            for (PrefabAsset::Node &node : drawn.nodes) {
                for (PrefabAsset::Renderer &renderer : node.renderers) {
                    if (material) {
                        renderer.materials = override(renderer.mesh, material);
                    }
                }
            }
            robot_.prefab.nodes.push_back({name, parent(link), std::move(scaled).unwrap(), {}});
            appendPrefab(robot_.prefab, drawn, robot_.prefab.nodes.size() - 1);
            return Ok(unit);
        }

        // URDF cylinders and capsules lie along z, the meshes along y.
        const JointPose y_to_z =
            JointPose::from(utils::Rotation<f64, 3>::from(
                                Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix())
                                .expect("a quarter turn is a rotation"),
                            Eigen::Vector3d::Zero())
                .expect("a rotation is finite");
        JointPose at = pose.unwrap();
        Result<asset::AssetId, std::string> mesh_id = Err(std::string());
        if (const auto *box = std::get_if<Model::Box>(&visual.geometry)) {
            mesh_id = primitive(utils::format("box {} {} {}", box->size.x(), box->size.y(), box->size.z()), "box",
                                geometry::boxMesh(box->size.cast<f32>()));
        } else if (const auto *cylinder = std::get_if<Model::Cylinder>(&visual.geometry)) {
            mesh_id = primitive(
                utils::format("cylinder {} {}", cylinder->length, cylinder->radius), "cylinder",
                geometry::cylinderMesh(static_cast<f32>(cylinder->length), static_cast<f32>(cylinder->radius)));
            at = at * y_to_z;
        } else if (const auto *capsule = std::get_if<Model::Capsule>(&visual.geometry)) {
            mesh_id =
                primitive(utils::format("capsule {} {}", capsule->length, capsule->radius), "capsule",
                          geometry::capsuleMesh(static_cast<f32>(capsule->length), static_cast<f32>(capsule->radius)));
            at = at * y_to_z;
        } else {
            const f64 radius = std::get<Model::Sphere>(visual.geometry).radius;
            mesh_id =
                primitive(utils::format("sphere {}", radius), "sphere", geometry::sphereMesh(static_cast<f32>(radius)));
        }
        if (!mesh_id) {
            return Err(std::move(mesh_id).unwrap_err());
        }
        PrefabAsset::Renderer renderer{name, mesh_id.unwrap(), override(mesh_id.unwrap(), material), none};
        robot_.prefab.nodes.push_back({name, parent(link), at, {std::move(renderer)}});
        return Ok(unit);
    }

    /// Every surface the mesh file draws as one mesh, placed by its nodes and scaled as the collision is.
    Result<geometry::SurfaceMesh, std::string> collisionSurface(const Model::Mesh &mesh) {
        auto scene = sources_.import(mesh.file);
        if (!scene) {
            return Err(std::move(scene).unwrap_err());
        }
        const ImportedScene &imported = scene.unwrap();
        std::vector<Eigen::Vector3f> positions;
        std::vector<u32> face_sizes;
        std::vector<geometry::PointIndex> corners;
        for (usize node = 0; node < imported.nodes.size(); ++node) {
            for (const ImportedRenderer &renderer : imported.nodes[node].renderers) {
                const auto input = imported.meshes[renderer.mesh].geometry.inputAs<render::MeshInput>();
                if (!input) {
                    return Err(mesh.file.string() + " draws a collision mesh that is not a surface mesh");
                }
                const geometry::SurfaceMesh &surface = *input->get().mesh;
                const u32 first = static_cast<u32>(positions.size());
                for (const Eigen::Vector3f &position : surface.positions()) {
                    Eigen::Vector3d point = position.cast<f64>();
                    for (Option<usize> at = node; at; at = imported.nodes[*at].parent) {
                        point = utils::mapPoint(imported.nodes[*at].parent_from_local, point);
                    }
                    positions.push_back(mesh.scale.cwiseProduct(point).cast<f32>());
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

    /// The convex pieces standing in for a mesh collision. A flat mesh is thickened to 1 mm or 1% of its size,
    /// whichever is more.
    Result<geometry::ConvexPieces, std::string> meshPieces(const Model::Mesh &mesh) {
        auto surface = collisionSurface(mesh);
        if (!surface) {
            return Err(std::move(surface).unwrap_err());
        }
        geometry::AxisAlignedBound3f bound;
        for (const Eigen::Vector3f &position : surface.unwrap().positions()) {
            bound.Union(position);
        }
        geometry::ConvexDecomposition options;
        options.min_thickness = std::max(1e-3, 1e-2 * static_cast<f64>(bound.sizes().maxCoeff()));
        auto pieces = geometry::convexDecompose(surface.unwrap(), options);
        if (!pieces) {
            return Err(mesh.file.string() + ": " + std::move(pieces).unwrap_err());
        }
        return pieces;
    }

    Result<Unit, std::string> collision(const std::string &link, const std::string &name,
                                        const Model::Collision &collision) {
        auto pose = originPose(collision.origin);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        std::vector<physics::ColliderShape> shapes;
        if (const auto *box = std::get_if<Model::Box>(&collision.geometry)) {
            shapes.emplace_back(geometry::Box3f(box->size.cast<f32>()));
        } else if (const auto *sphere = std::get_if<Model::Sphere>(&collision.geometry)) {
            shapes.emplace_back(geometry::Sphere3f(static_cast<f32>(sphere->radius)));
        } else if (const auto *cylinder = std::get_if<Model::Cylinder>(&collision.geometry)) {
            shapes.emplace_back(
                geometry::Cylinderf(static_cast<f32>(cylinder->length), static_cast<f32>(cylinder->radius)));
        } else if (const auto *capsule = std::get_if<Model::Capsule>(&collision.geometry)) {
            shapes.emplace_back(
                geometry::Capsule3f(static_cast<f32>(capsule->length), static_cast<f32>(capsule->radius)));
        } else {
            auto pieces = meshPieces(std::get<Model::Mesh>(collision.geometry));
            if (!pieces) {
                return Err(std::move(pieces).unwrap_err());
            }
            if (const Option<f64> thickness = pieces.unwrap().thickened) {
                robot_.warnings.push_back(utils::format(
                    "collision {} of link {} is a flat mesh; it is thickened to {} m", name, link, *thickness));
            }
            for (geometry::ConvexHullf &hull : pieces.unwrap().hulls) {
                shapes.emplace_back(std::move(hull));
            }
        }
        physics::ColliderAsset collider;
        for (physics::ColliderShape &shape : shapes) {
            collider.shapes.push_back({std::move(shape), pose.unwrap(), none});
        }
        if (auto valid = collider.validate(); !valid) {
            return Err(std::move(valid).unwrap_err());
        }
        const asset::AssetId collider_id = part("colliders", collider_leaves_.take(name, "collider"));
        robot_.prefab.collisions.push_back({name, place(link), collider_id});
        robot_.colliders.emplace_back(collider_id, std::move(collider));
        return Ok(unit);
    }

    Result<Unit, std::string> frames() {
        for (const Model::Frame &frame : urdf_.frames) {
            auto pose = originPose(frame.origin);
            if (!pose) {
                return Err("frame " + frame.name + ": " + pose.unwrap_err());
            }
            robot_.prefab.nodes.push_back({frame.name, parent(frame.link), pose.unwrap(), {}});
        }
        return Ok(unit);
    }

    /// The joint each transmission drives, and the actuator it names.
    Result<std::map<std::string, const Model::Transmission *>, std::string> transmissions() {
        std::map<std::string, const Model::Transmission *> driven;
        for (const Model::Transmission &transmission : urdf_.transmissions) {
            const std::string label =
                transmission.name.empty() ? "of joint " + transmission.joints.front() : transmission.name;
            if (transmission.joints.size() != 1 || transmission.actuators.size() > 1) {
                return Err("transmission " + label + " couples several joints or actuators");
            }
            const Model::Joint *joint = urdf_.joint(transmission.joints.front());
            if (joint == nullptr) {
                return Err("transmission " + label + " drives joint " + transmission.joints.front() +
                           ", which the robot does not have");
            }
            if (!actuatable(joint->type)) {
                robot_.warnings.push_back("transmission " + label + " drives joint " + joint->name +
                                          ", which is not revolute or prismatic; it is left out");
                continue;
            }
            if (!driven.emplace(joint->name, &transmission).second) {
                return Err("joint " + joint->name + " is driven by two transmissions");
            }
        }
        return Ok(std::move(driven));
    }

    Result<Unit, std::string> actuators() {
        auto patterns = compileGroups(groups_);
        auto driven = transmissions();
        if (!patterns || !driven) {
            return Err(patterns ? driven.unwrap_err() : patterns.unwrap_err());
        }
        std::vector<usize> matches(groups_.size(), 0);
        for (const Model::Joint &joint : urdf_.joints) {
            if (!actuatable(joint.type)) {
                continue;
            }
            Option<usize> group;
            for (usize index = 0; index < groups_.size(); ++index) {
                if (!std::regex_match(joint.name, patterns.unwrap()[index])) {
                    continue;
                }
                if (group) {
                    return Err("joint " + joint.name + " matches actuator groups '" + groups_[*group].joints +
                               "' and '" + groups_[index].joints + "'");
                }
                group = index;
                ++matches[index];
            }
            const auto transmission = driven.unwrap().find(joint.name);
            const Model::Transmission *drive = transmission == driven.unwrap().end() ? nullptr : transmission->second;
            if (!group && drive == nullptr) {
                continue;
            }
            PrefabAsset::Actuator actuator;
            actuator.name = drive != nullptr && !drive->actuators.empty() ? drive->actuators.front() : joint.name;
            actuator.joint = joint.name;
            const f64 reduction = drive != nullptr ? drive->mechanical_reduction.value_or(1.0) : 1.0;
            if (group) {
                actuator.motor = groups_[*group].motor;
                actuator.gear = groups_[*group].gear.value_or(reduction);
                actuator.control_range = groups_[*group].control_range;
            } else {
                physics::MotorAsset motor;
                actuator.gear = reduction;
                if (joint.effort) {
                    motor.effort_limit = std::abs(*joint.effort / reduction);
                }
                actuator.motor = part("motors", motor_leaves_.take(joint.name, "motor"));
                robot_.motors.emplace_back(actuator.motor, motor);
            }
            robot_.prefab.actuators.push_back(std::move(actuator));
        }
        for (usize index = 0; index < groups_.size(); ++index) {
            if (matches[index] == 0) {
                return Err("actuator group '" + groups_[index].joints + "' matches no revolute or prismatic joint");
            }
        }
        return Ok(unit);
    }

    const Model &urdf_;
    const asset::AssetId &id_;
    const RobotOptions &options_;
    const std::vector<ActuatorGroup> &groups_;
    const RobotSources &sources_;
    RobotAssets robot_;
    std::map<std::string, asset::AssetId> materials_;
    std::map<u64, PrefabAsset> models_;
    std::map<std::string, asset::AssetId> primitives_;
    /// The material slots of each mesh the robot draws, by id.
    std::map<std::string, std::set<u32>> slots_;
    LeafNames body_leaves_;
    LeafNames collider_leaves_;
    LeafNames mesh_leaves_;
    LeafNames model_leaves_;
    LeafNames motor_leaves_;
};

Result<Unit, std::string> takeGroups(const nlohmann::json &json, std::vector<ActuatorGroup> &groups) {
    const auto found = json.find("actuators");
    if (found == json.end()) {
        return Ok(unit);
    }
    if (!found->is_array()) {
        return Err(std::string("actuators must be an array"));
    }
    for (const nlohmann::json &entry : *found) {
        if (!entry.is_object()) {
            return Err(std::string("an actuator group must be an object"));
        }
        for (const auto &[key, value] : entry.items()) {
            if (key != "joints" && key != "motor" && key != "gear" && key != "control_range") {
                return Err("an actuator group has an unknown key " + key);
            }
        }
        ActuatorGroup group;
        const auto joints = entry.find("joints");
        if (joints == entry.end() || !joints->is_string() || joints->get<std::string>().empty()) {
            return Err(std::string("an actuator group needs joints, a regular expression"));
        }
        group.joints = joints->get<std::string>();
        auto motor = asset::parseAssetId(entry, "motor");
        if (!motor) {
            return Err("actuator group '" + group.joints + "': " + motor.unwrap_err());
        }
        group.motor = motor.unwrap();
        if (const auto gear = entry.find("gear"); gear != entry.end()) {
            if (!gear->is_number() || !std::isfinite(gear->get<f64>()) || gear->get<f64>() == 0.0) {
                return Err("actuator group '" + group.joints + "' needs a finite nonzero gear");
            }
            group.gear = gear->get<f64>();
        }
        if (const auto range = entry.find("control_range"); range != entry.end()) {
            if (!range->is_array() || range->size() != 2 || !(*range)[0].is_number() || !(*range)[1].is_number()) {
                return Err("actuator group '" + group.joints + "' needs a control_range of [lower, upper]");
            }
            group.control_range = physics::Interval{(*range)[0].get<f64>(), (*range)[1].get<f64>()};
        }
        groups.push_back(std::move(group));
    }
    if (auto patterns = compileGroups(groups); !patterns) {
        return Err(std::move(patterns).unwrap_err());
    }
    return Ok(unit);
}

template <typename T>
Result<Unit, std::string> writeAll(CookWriter &writer, const std::vector<std::pair<asset::AssetId, T>> &assets) {
    for (const auto &[id, asset] : assets) {
        if (auto written = writer.write(id, asset); !written) {
            return written;
        }
    }
    return Ok(unit);
}

template <typename Provider, typename T>
Result<Unit, std::string> insertAll(const std::vector<std::pair<asset::AssetId, T>> &assets) {
    auto provider = asset::AssetService::provider<Provider>();
    if (!provider) {
        return Err(std::move(provider).unwrap_err());
    }
    for (const auto &[id, asset] : assets) {
        if (auto inserted = provider.unwrap().get().insert(id, asset); !inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
    }
    return Ok(unit);
}

} // namespace

Result<RobotAssets, std::string> splitRobot(const UrdfModel &urdf, const asset::AssetId &id,
                                            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
                                            const RobotSources &sources) {
    return RobotSplitter(urdf, id, options, actuators, sources).split();
}

Result<RobotManifest, std::string> RobotManifest::parse(const std::filesystem::path &manifest_path) {
    const auto fail = [&](const std::string &message) -> Result<RobotManifest, std::string> {
        return Err("invalid robot manifest " + manifest_path.string() + ": " + message);
    };
    auto document = asset::readDocument(manifest_path);
    if (!document) {
        return fail(document.unwrap_err());
    }
    const nlohmann::json &json = document.unwrap();
    if (auto header = asset::checkDocument(
            json, "robot", robot_manifest_version,
            {"schema_version", "type", "id", "source", "base", "collision_from_visuals", "actuators"});
        !header) {
        return fail(header.unwrap_err());
    }
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return fail(id.unwrap_err());
    }
    RobotManifest manifest;
    manifest.id = std::move(id).unwrap();
    const auto source = json.find("source");
    if (source == json.end() || !source->is_string() || source->get<std::string>().empty()) {
        return fail("source must be a URDF file relative to the manifest");
    }
    manifest.source = (manifest_path.parent_path() / source->get<std::string>()).lexically_normal();
    if (!std::filesystem::is_regular_file(manifest.source)) {
        return fail("source " + manifest.source.string() + " is not a file");
    }
    if (const auto base = json.find("base"); base != json.end()) {
        if (*base == "fixed") {
            manifest.options.base = JointType::Fixed;
        } else if (*base != "free") {
            return fail("base must be 'free' or 'fixed'");
        }
    }
    if (const auto from_visuals = json.find("collision_from_visuals"); from_visuals != json.end()) {
        if (!from_visuals->is_boolean()) {
            return fail("collision_from_visuals must be a boolean");
        }
        manifest.options.collision_from_visuals = from_visuals->get<bool>();
    }
    if (auto groups = takeGroups(json, manifest.actuators); !groups) {
        return fail(groups.unwrap_err());
    }
    manifest.manifest_path = manifest_path;
    return Ok(std::move(manifest));
}

CookKind robotCookKind() {
    CookKind kind;
    kind.manifest_suffix = robot_manifest_suffix;
    kind.type = "robot";
    kind.outputs = {{ArtifactType<physics::ColliderAsset>::extension, readArtifactHash<physics::ColliderAsset>},
                    {ArtifactType<physics::BodyAsset>::extension, readArtifactHash<physics::BodyAsset>},
                    {DocumentType<physics::MotorAsset>::suffix}};
    kind.parse = [](const std::filesystem::path &manifest_path) -> Result<CookJob, std::string> {
        auto manifest = RobotManifest::parse(manifest_path);
        if (!manifest) {
            return Err(std::move(manifest).unwrap_err());
        }
        auto urdf = UrdfModel::read(manifest.unwrap().source);
        if (!urdf) {
            return Err(manifest_path.string() + ": " + urdf.unwrap_err());
        }
        CookJob job;
        job.id = manifest.unwrap().id;
        job.manifest_path = manifest_path;
        job.inputs = {manifest.unwrap().source.parent_path()};
        for (const std::filesystem::path &file : urdf.unwrap().files()) {
            job.inputs.push_back(file.parent_path());
        }
        job.cook = [manifest = manifest.unwrap(),
                    urdf = urdf.unwrap()](CookWriter &writer) -> Result<Unit, std::string> {
            const RobotSources sources{[&](const ImportedMaterial &material) { return writer.material(material); },
                                       [](const std::filesystem::path &path) { return importFile(path); }};
            auto split = splitRobot(urdf, writer.id(), manifest.options, manifest.actuators, sources);
            if (!split) {
                return Err(std::move(split).unwrap_err());
            }
            const RobotAssets &robot = split.unwrap();
            for (const std::string &warning : robot.warnings) {
                writer.warn(warning);
            }
            if (auto written = writeAll(writer, robot.meshes); !written) {
                return written;
            }
            if (auto written = writeAll(writer, robot.skeletons); !written) {
                return written;
            }
            if (auto written = writeAll(writer, robot.animations); !written) {
                return written;
            }
            if (auto written = writeAll(writer, robot.colliders); !written) {
                return written;
            }
            if (auto written = writeAll(writer, robot.bodies); !written) {
                return written;
            }
            for (const auto &[id, motor] : robot.motors) {
                if (auto written =
                        writer.writeJson(id, DocumentType<physics::MotorAsset>::suffix, physics::motorJson(id, motor));
                    !written) {
                    return written;
                }
            }
            return writer.write(writer.id(), robot.prefab);
        };
        return Ok(std::move(job));
    };
    return kind;
}

Result<asset::AssetHandle<PrefabAsset>, std::string> importRobot(const std::filesystem::path &path,
                                                                 const RobotOptions &options) {
    std::error_code error;
    const std::filesystem::path canonical = std::filesystem::weakly_canonical(path, error);
    const std::string key = (error ? path.lexically_normal() : canonical).generic_string() + "|" +
                            std::to_string(static_cast<u32>(options.base)) + "|" +
                            std::to_string(static_cast<u32>(options.collision_from_visuals));
    const asset::AssetId id("transient/robot/" + std::to_string(std::hash<std::string>{}(key)));
    if (auto imported = asset::AssetService::load<PrefabAsset>(id)) {
        return imported;
    }
    auto urdf = UrdfModel::read(path);
    if (!urdf) {
        return Err(std::move(urdf).unwrap_err());
    }
    auto instances = asset::AssetService::provider<render::material::MaterialInstanceProvider>();
    if (!instances) {
        return Err(std::move(instances).unwrap_err());
    }
    const RobotSources sources{[&](const ImportedMaterial &material) -> Result<asset::AssetId, std::string> {
                                   auto built = buildMaterial(material);
                                   if (!built) {
                                       return Err(std::move(built).unwrap_err());
                                   }
                                   auto inserted = instances.unwrap().get().insert(std::move(built).unwrap());
                                   if (!inserted) {
                                       return Err(std::move(inserted).unwrap_err());
                                   }
                                   return Ok(inserted.unwrap().id());
                               },
                               [](const std::filesystem::path &file) { return importFile(file); }};
    auto split = splitRobot(urdf.unwrap(), id, options, {}, sources);
    if (!split) {
        return Err(std::move(split).unwrap_err());
    }
    const RobotAssets &robot = split.unwrap();
    for (const std::string &warning : robot.warnings) {
        VLogging.getLogger("URDF").VWarning("{}: {}", path, warning);
    }
    const std::function<Result<Unit, std::string>()> inserts[] = {
        [&] { return insertAll<MeshAssetProvider>(robot.meshes); },
        [&] { return insertAll<SkeletonAssetProvider>(robot.skeletons); },
        [&] { return insertAll<AnimationAssetProvider>(robot.animations); },
        [&] { return insertAll<physics::ColliderProvider>(robot.colliders); },
        [&] { return insertAll<physics::BodyProvider>(robot.bodies); },
        [&] { return insertAll<physics::MotorProvider>(robot.motors); }};
    for (const auto &insert : inserts) {
        if (auto inserted = insert(); !inserted) {
            return Err(path.string() + ": " + inserted.unwrap_err());
        }
    }
    auto prefabs = asset::AssetService::provider<PrefabAssetProvider>();
    if (!prefabs) {
        return Err(std::move(prefabs).unwrap_err());
    }
    return prefabs.unwrap().get().insert(id, robot.prefab);
}

Result<world::Entity, std::string> spawnRobot(world::World &world, const std::filesystem::path &path,
                                              const RobotOptions &options) {
    auto prefab = importRobot(path, options);
    if (!prefab) {
        return Err(std::move(prefab).unwrap_err());
    }
    auto spawned = physics::spawnSimulated(world, *prefab.unwrap());
    if (!spawned) {
        return Err(path.string() + ": " + spawned.unwrap_err());
    }
    const world::Entity root = spawned.unwrap().nodes.front();
    for (const auto *records : {&spawned.unwrap().resources.meshes, &spawned.unwrap().resources.materials}) {
        for (const auto &[id, record] : *records) {
            world.set(record, world::OwnedBy{root}).expect("a robot's records and root are alive");
        }
    }
    return Ok(root);
}

} // namespace robotics
} // namespace vernon
