#include "robotics/robot_assets.h"

#include "asset/asset_document.h"
#include "geometry/algorithm/convex_decompose.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/prefab_physics.h"
#include "render/material/asset/material_provider.h"
#include "robotics/robot_build.h"
#include "utils/format.hpp"
#include "utils/log.h"
#include "world/owned_by.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <system_error>

namespace vernon {
namespace robotics {
namespace {

using physics::kinematics::JointPose;
using Model = UrdfModel;

constexpr u32 robot_manifest_version = 1;
/// Raised whenever the URDF or MJCF importer cooks an unchanged source differently, since the cook skips a robot whose
/// sources and manifest hash as before.
constexpr u32 robot_cook_version = 5;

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

physics::ColliderShape primitiveShape(const Model::Geometry &geometry) {
    if (const auto *box = std::get_if<Model::Box>(&geometry)) {
        return geometry::Box3f(box->size.cast<f32>());
    }
    if (const auto *cylinder = std::get_if<Model::Cylinder>(&geometry)) {
        return geometry::Cylinderf(static_cast<f32>(cylinder->length), static_cast<f32>(cylinder->radius));
    }
    if (const auto *capsule = std::get_if<Model::Capsule>(&geometry)) {
        return geometry::Capsule3f(static_cast<f32>(capsule->length), static_cast<f32>(capsule->radius));
    }
    return geometry::Sphere3f(static_cast<f32>(std::get<Model::Sphere>(geometry).radius));
}

class UrdfSplitter {
public:
    UrdfSplitter(const Model &urdf, const RobotOptions &options, RobotBuild build)
        : urdf_(urdf), options_(options), build_(std::move(build)) {}

    Result<RobotAssets, std::string> split() && {
        const JointType base = options_.base.value_or(JointType::Free);
        if (base != JointType::Free && base != JointType::Fixed) {
            return Err(std::string("a robot's base is free or fixed"));
        }
        for (auto step :
             {&UrdfSplitter::skeleton, &UrdfSplitter::links, &UrdfSplitter::frames, &UrdfSplitter::actuators}) {
            if (auto done = (this->*step)(); !done) {
                return Err("robot " + urdf_.name + ": " + done.unwrap_err());
            }
        }
        auto robot = std::move(build_).finish();
        if (!robot) {
            return Err("robot " + urdf_.name + ": " + robot.unwrap_err());
        }
        return robot;
    }

private:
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
                    moving.type = options_.base.value_or(JointType::Free);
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
        // A mimic holds its joint near-rigidly, as MuJoCo's URDF import makes it a joint equality.
        for (const Model::Joint &joint : urdf_.joints) {
            if (joint.mimic) {
                skeleton.constraints.couplings.push_back(
                    physics::Coupling{physics::Coupling::Kind::Joint,
                                      joint.name,
                                      joint.mimic->joint,
                                      {joint.mimic->offset, joint.mimic->multiplier, 0.0, 0.0, 0.0},
                                      none});
            }
        }
        return build_.skeleton(std::move(skeleton), false);
    }

    Result<Unit, std::string> links() {
        for (const Model::Link &link : urdf_.links) {
            if (link.name != Model::world_link) {
                physics::BodyInertia inertia;
                if (link.inertial) {
                    auto converted = linkInertia(*link.inertial);
                    if (!converted) {
                        return Err("link " + link.name + ": " + converted.unwrap_err());
                    }
                    inertia = converted.unwrap();
                }
                build_.body(place(link.name), link.name, inertia);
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

    Result<Unit, std::string> visual(const std::string &link, const std::string &name, const Model::Visual &visual) {
        auto pose = originPose(visual.origin);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        Option<asset::AssetId> material;
        if (visual.material) {
            auto id = build_.material({visual.material->name, visual.material->rgba.value_or(Eigen::Vector4d::Ones()),
                                       visual.material->texture});
            if (!id) {
                return Err(std::move(id).unwrap_err());
            }
            material = id.unwrap();
        }
        if (const auto *mesh = std::get_if<Model::Mesh>(&visual.geometry)) {
            return build_.drawModel(parent(link), name, pose.unwrap(), mesh->file, mesh->scale, material);
        }
        return build_.drawPrimitive(parent(link), name, pose.unwrap(), primitiveShape(visual.geometry), material);
    }

    /// The convex pieces standing in for a mesh collision. A flat mesh is thickened to 1 mm or 1% of its size,
    /// whichever is more.
    Result<geometry::ConvexPieces, std::string> meshPieces(const Model::Mesh &mesh) {
        auto surface = build_.surface(mesh.file, mesh.scale);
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
        std::vector<physics::ColliderAsset::Shape> shapes;
        if (const auto *mesh = std::get_if<Model::Mesh>(&collision.geometry)) {
            auto pieces = meshPieces(*mesh);
            if (!pieces) {
                return Err(std::move(pieces).unwrap_err());
            }
            if (const Option<f64> thickness = pieces.unwrap().thickened) {
                build_.warn(utils::format("collision {} of link {} is a flat mesh; it is thickened to {} m", name, link,
                                          *thickness));
            }
            for (geometry::ConvexHullf &hull : pieces.unwrap().hulls) {
                shapes.push_back({std::move(hull), pose.unwrap(), none});
            }
        } else {
            shapes.push_back({primitiveShape(collision.geometry), pose.unwrap(), none});
        }
        return build_.collide(place(link), name, std::move(shapes), {});
    }

    Result<Unit, std::string> frames() {
        for (const Model::Frame &frame : urdf_.frames) {
            auto pose = originPose(frame.origin);
            if (!pose) {
                return Err("frame " + frame.name + ": " + pose.unwrap_err());
            }
            build_.prefab().nodes.push_back({frame.name, parent(frame.link), pose.unwrap(), {}});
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
                build_.warn("transmission " + label + " drives joint " + joint->name +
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
        auto driven = transmissions();
        if (!driven) {
            return Err(std::move(driven).unwrap_err());
        }
        for (const Model::Joint &joint : urdf_.joints) {
            if (!actuatable(joint.type)) {
                continue;
            }
            auto group = build_.group(joint.name);
            if (!group) {
                return Err(std::move(group).unwrap_err());
            }
            const auto transmission = driven.unwrap().find(joint.name);
            const Model::Transmission *drive = transmission == driven.unwrap().end() ? nullptr : transmission->second;
            if (group.unwrap() == nullptr && drive == nullptr) {
                continue;
            }
            PrefabAsset::Actuator actuator;
            actuator.name = drive != nullptr && !drive->actuators.empty() ? drive->actuators.front() : joint.name;
            actuator.joint = joint.name;
            const f64 reduction = drive != nullptr ? drive->mechanical_reduction.value_or(1.0) : 1.0;
            if (const ActuatorGroup *driving = group.unwrap()) {
                actuator.motor = driving->motor;
                actuator.gear = driving->gear.value_or(reduction);
                actuator.control_range = driving->control_range;
            } else {
                physics::MotorAsset motor;
                actuator.gear = reduction;
                if (joint.effort) {
                    motor.effort_limit = std::abs(*joint.effort / reduction);
                }
                actuator.motor = build_.motor(joint.name, motor);
            }
            build_.prefab().actuators.push_back(std::move(actuator));
        }
        return Ok(unit);
    }

    const Model &urdf_;
    const RobotOptions &options_;
    RobotBuild build_;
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

Result<RobotAssets, std::string> splitDescription(const RobotDescription &robot, const asset::AssetId &id,
                                                  const RobotOptions &options,
                                                  const std::vector<ActuatorGroup> &actuators,
                                                  const RobotSources &sources) {
    return std::visit([&](const auto &model) { return splitRobot(model, id, options, actuators, sources); }, robot);
}

} // namespace

Result<RobotAssets, std::string> splitRobot(const UrdfModel &urdf, const asset::AssetId &id,
                                            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
                                            const RobotSources &sources) {
    auto build = RobotBuild::create(urdf.name, id, sources, actuators);
    if (!build) {
        return Err("robot " + urdf.name + ": " + build.unwrap_err());
    }
    return UrdfSplitter(urdf, options, std::move(build).unwrap()).split();
}

Result<RobotDescription, std::string> readRobot(const std::filesystem::path &path) {
    const std::string extension = path.extension().string();
    if (extension == ".urdf") {
        auto urdf = UrdfModel::read(path);
        if (!urdf) {
            return Err(std::move(urdf).unwrap_err());
        }
        return Ok(RobotDescription(std::move(urdf).unwrap()));
    }
    if (extension == ".xml") {
        auto mjcf = MjcfModel::read(path);
        if (!mjcf) {
            return Err(std::move(mjcf).unwrap_err());
        }
        return Ok(RobotDescription(std::move(mjcf).unwrap()));
    }
    return Err(path.string() + " is not a URDF (.urdf) or MJCF (.xml) file");
}

std::vector<std::filesystem::path> robotFiles(const RobotDescription &robot) {
    return std::visit([](const auto &model) { return model.files(); }, robot);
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
        return fail("source must be a URDF or MJCF file relative to the manifest");
    }
    manifest.source = (manifest_path.parent_path() / source->get<std::string>()).lexically_normal();
    if (!std::filesystem::is_regular_file(manifest.source)) {
        return fail("source " + manifest.source.string() + " is not a file");
    }
    if (const auto base = json.find("base"); base != json.end()) {
        if (*base == "fixed") {
            manifest.options.base = JointType::Fixed;
        } else if (*base == "free") {
            manifest.options.base = JointType::Free;
        } else {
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
    kind.version = robot_cook_version;
    kind.outputs = {{ArtifactType<physics::ColliderAsset>::extension, readArtifactHash<physics::ColliderAsset>},
                    {ArtifactType<physics::BodyAsset>::extension, readArtifactHash<physics::BodyAsset>},
                    {DocumentType<physics::PhysicsMaterialAsset>::suffix},
                    {DocumentType<physics::MotorAsset>::suffix}};
    kind.parse = [](const std::filesystem::path &manifest_path) -> Result<CookJob, std::string> {
        auto manifest = RobotManifest::parse(manifest_path);
        if (!manifest) {
            return Err(std::move(manifest).unwrap_err());
        }
        auto description = readRobot(manifest.unwrap().source);
        if (!description) {
            return Err(manifest_path.string() + ": " + description.unwrap_err());
        }
        CookJob job;
        job.id = manifest.unwrap().id;
        job.manifest_path = manifest_path;
        job.inputs = {manifest.unwrap().source.parent_path()};
        for (const std::filesystem::path &file : robotFiles(description.unwrap())) {
            job.inputs.push_back(file.parent_path());
        }
        job.cook = [manifest = manifest.unwrap(),
                    description = description.unwrap()](CookWriter &writer) -> Result<Unit, std::string> {
            const RobotSources sources{[&](const ImportedMaterial &material) { return writer.material(material); },
                                       [](const std::filesystem::path &path) { return importFile(path); }};
            auto split = splitDescription(description, writer.id(), manifest.options, manifest.actuators, sources);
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
            for (const auto &[id, material] : robot.physics_materials) {
                if (auto written = writer.writeJson(id, DocumentType<physics::PhysicsMaterialAsset>::suffix,
                                                    physics::physicsMaterialJson(id, material));
                    !written) {
                    return written;
                }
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
                            (options.base ? std::to_string(static_cast<u32>(*options.base)) : std::string("-")) + "|" +
                            std::to_string(static_cast<u32>(options.collision_from_visuals));
    const asset::AssetId id("transient/robot/" + std::to_string(std::hash<std::string>{}(key)));
    if (auto imported = asset::AssetService::load<PrefabAsset>(id)) {
        return imported;
    }
    auto description = readRobot(path);
    if (!description) {
        return Err(std::move(description).unwrap_err());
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
    auto split = splitDescription(description.unwrap(), id, options, {}, sources);
    if (!split) {
        return Err(std::move(split).unwrap_err());
    }
    const RobotAssets &robot = split.unwrap();
    for (const std::string &warning : robot.warnings) {
        VLogging.getLogger("Robot").VWarning("{}: {}", path, warning);
    }
    const std::function<Result<Unit, std::string>()> inserts[] = {
        [&] { return insertAll<MeshAssetProvider>(robot.meshes); },
        [&] { return insertAll<SkeletonAssetProvider>(robot.skeletons); },
        [&] { return insertAll<AnimationAssetProvider>(robot.animations); },
        [&] { return insertAll<physics::ColliderProvider>(robot.colliders); },
        [&] { return insertAll<physics::BodyProvider>(robot.bodies); },
        [&] { return insertAll<physics::PhysicsMaterialProvider>(robot.physics_materials); },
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
