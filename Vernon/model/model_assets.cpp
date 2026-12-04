#include "model/model_assets.h"
#include "model/mesh_build.h"

#include "render/scene/mesh_geometry.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <set>
#include <tuple>
#include <type_traits>
#include <variant>

namespace vernon {
namespace {

/// `base`, or `base` with the first free numeric suffix when `taken` has it; taken afterwards.
std::string unique(std::set<std::string> &taken, const std::string &base) {
    std::string name = base;
    for (usize suffix = 1; !taken.insert(name).second; ++suffix) {
        name = base + "_" + std::to_string(suffix);
    }
    return name;
}

Result<Unit, std::string> validId(const asset::AssetId &id, std::string_view what) {
    if (auto valid = id.validate(); !valid) {
        return Err(std::string(what) + ": " + valid.unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> validMaterials(const std::map<u32, asset::AssetId> &materials, std::string_view what) {
    for (const auto &[slot, material] : materials) {
        if (auto valid = validId(material, std::string(what) + " slot " + std::to_string(slot)); !valid) {
            return valid;
        }
    }
    return Ok(unit);
}

/// A node by index, or a bone by its skeleton's index and name.
std::tuple<usize, usize, std::string> placeKey(const PrefabAsset::Place &place) {
    if (const auto *node = std::get_if<usize>(&place)) {
        return {0, *node, {}};
    }
    const auto &bone = std::get<PrefabAsset::Bone>(place);
    return {1, bone.skeleton, bone.bone};
}

Result<Unit, std::string> validPlace(const PrefabAsset &prefab, const PrefabAsset::Place &place,
                                     const std::string &what) {
    const auto *node = std::get_if<usize>(&place);
    const auto *bone = std::get_if<PrefabAsset::Bone>(&place);
    if ((node != nullptr && *node >= prefab.nodes.size()) ||
        (bone != nullptr && (bone->skeleton >= prefab.skeletons.size() || bone->bone.empty()))) {
        return Err(what + " is at a node or bone that does not exist");
    }
    return Ok(unit);
}

/// `body_places` are the bodies' `placeKey`s.
Result<Unit, std::string> validDeformables(const PrefabAsset &prefab,
                                           const std::set<std::tuple<usize, usize, std::string>> &body_places) {
    std::set<std::tuple<usize, usize, std::string>> occupied = body_places;
    for (const PrefabAsset::Collision &collision : prefab.collisions) {
        occupied.insert(placeKey(collision.at));
    }
    std::set<std::string_view> names;
    std::set<usize> nodes;
    for (const PrefabAsset::Deformable &deformable : prefab.deformables) {
        const std::string what = "deformable '" + deformable.name + "'";
        if (deformable.name.empty() || !names.insert(deformable.name).second) {
            return Err(what + " is unnamed or named as another");
        }
        if (auto valid = validPlace(prefab, PrefabAsset::Place(deformable.node), what); !valid) {
            return valid;
        }
        if (!nodes.insert(deformable.node).second) {
            return Err(what + " shares its node with another deformable");
        }
        if (occupied.count(placeKey(PrefabAsset::Place(deformable.node))) != 0) {
            return Err(what + " is at a node with a collision or a body; its simulation mesh is what collides");
        }
        for (auto valid : {validId(deformable.mesh, what + " mesh"), validId(deformable.derived, what + " derivation"),
                           validId(deformable.material, what + " material")}) {
            if (!valid) {
                return valid;
            }
        }
        if (deformable.mass && !(std::isfinite(*deformable.mass) && *deformable.mass > 0.0)) {
            return Err(what + " needs a finite positive mass");
        }
        if (!(std::isfinite(deformable.drag) && deformable.drag >= 0.0)) {
            return Err(what + " needs a finite drag that is not negative");
        }
    }
    names.clear();
    for (const PrefabAsset::Attachment &attachment : prefab.attachments) {
        const std::string what = "attachment '" + attachment.name + "'";
        if (attachment.name.empty() || !names.insert(attachment.name).second) {
            return Err(what + " is unnamed or named as another");
        }
        if (attachment.deformable >= prefab.deformables.size()) {
            return Err(what + " holds a deformable that does not exist");
        }
        if (!attachment.low.allFinite() || !attachment.high.allFinite() ||
            (attachment.low.array() > attachment.high.array()).any()) {
            return Err(what + " needs a finite box with low <= high");
        }
        if (attachment.to) {
            if (auto valid = validPlace(prefab, *attachment.to, what); !valid) {
                return valid;
            }
            const auto *node = std::get_if<usize>(&*attachment.to);
            if (node != nullptr && *node == prefab.deformables[attachment.deformable].node) {
                return Err(what + " holds its deformable to its own node");
            }
        }
        if (!(std::isfinite(attachment.stiffness) && attachment.stiffness >= 0.0)) {
            return Err(what + " needs a finite stiffness that is not negative");
        }
    }
    names.clear();
    u32 beds = 0;
    for (const PrefabAsset::Continuum &continuum : prefab.continua) {
        const std::string what = "continuum '" + continuum.name + "'";
        if (continuum.name.empty() || !names.insert(continuum.name).second) {
            return Err(what + " is unnamed or named as another");
        }
        if (auto valid = validPlace(prefab, PrefabAsset::Place(continuum.node), what); !valid) {
            return valid;
        }
        if (occupied.count(placeKey(PrefabAsset::Place(continuum.node))) != 0 || nodes.count(continuum.node) != 0) {
            return Err(what + " is at a node with a collision, a body or a deformable");
        }
        if (auto valid = validId(continuum.material, what + " material"); !valid) {
            return valid;
        }
        const bool sized = std::visit(
            [](const auto &region) {
                using Region = std::decay_t<decltype(region)>;
                if constexpr (std::is_same_v<Region, geometry::Box3f>) {
                    return region.size().allFinite() && (region.size().array() > 0.0F).all();
                } else if constexpr (std::is_same_v<Region, geometry::Sphere3f>) {
                    return std::isfinite(region.radius()) && region.radius() > 0.0F;
                } else {
                    return std::isfinite(region.radius()) && region.radius() > 0.0F && std::isfinite(region.length()) &&
                           region.length() >= 0.0F;
                }
            },
            continuum.region);
        if (!sized || !continuum.velocity.allFinite()) {
            return Err(what + " needs a region of finite positive extents and a finite velocity");
        }
        if (continuum.bed && !std::holds_alternative<geometry::Box3f>(continuum.region)) {
            return Err(what + " is a bed, which fills a box");
        }
        if (continuum.bed && ++beds > 1) {
            return Err(what + " is a second bed; a world holds one");
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> validPhysics(const PrefabAsset &prefab) {
    for (const PrefabAsset::Collision &collision : prefab.collisions) {
        const std::string what = "collision '" + collision.name + "'";
        if (collision.name.empty()) {
            return Err(std::string("a collision is unnamed"));
        }
        for (auto valid : {validPlace(prefab, collision.at, what), validId(collision.collider, what + " collider")}) {
            if (!valid) {
                return valid;
            }
        }
    }
    std::set<std::tuple<usize, usize, std::string>> places;
    for (const PrefabAsset::Body &body : prefab.bodies) {
        if (auto valid = validPlace(prefab, body.at, "a body"); !valid) {
            return valid;
        }
        if (body.body) {
            if (auto valid = validId(*body.body, "a body's asset"); !valid) {
                return valid;
            }
        }
        if (!places.insert(placeKey(body.at)).second) {
            return Err(std::string("two bodies are at one node or bone"));
        }
    }
    std::set<std::string_view> names;
    std::set<std::pair<usize, std::string_view>> joints;
    for (const PrefabAsset::Actuator &actuator : prefab.actuators) {
        const std::string what = "actuator '" + actuator.name + "'";
        if (actuator.name.empty() || !names.insert(actuator.name).second) {
            return Err(what + " is unnamed or named as another");
        }
        if (auto valid = validId(actuator.motor, what + " motor"); !valid) {
            return valid;
        }
        if (actuator.skeleton >= prefab.skeletons.size() || actuator.joint.empty()) {
            return Err(what + " drives a joint of a skeleton that does not exist");
        }
        if (!joints.emplace(actuator.skeleton, actuator.joint).second) {
            return Err(what + " drives joint " + actuator.joint + ", which another drives");
        }
        if (!std::isfinite(actuator.gear) || actuator.gear == 0.0) {
            return Err(what + " needs a finite gear that is not zero");
        }
        if (actuator.control_range && !actuator.control_range->finiteAndOrdered()) {
            return Err(what + " needs a finite control range with lower <= upper");
        }
    }
    return validDeformables(prefab, places);
}

bool finite(const std::vector<Eigen::VectorXf> &values) {
    return std::all_of(values.begin(), values.end(), [](const Eigen::VectorXf &value) { return value.allFinite(); });
}

Result<Unit, std::string> validKeyFrame(const KeyFrame &key_frame) {
    const Eigen::Index size = key_frame.channel == TransformChannel::Rotation ? 4 : 3;
    const usize keys = key_frame.timeStamp.size();
    const auto sized = [&](const std::vector<Eigen::VectorXf> &values) {
        return values.size() == keys && std::all_of(values.begin(), values.end(),
                                                    [&](const Eigen::VectorXf &value) { return value.size() == size; });
    };
    if (keys == 0) {
        return Err(std::string("has no keys"));
    }
    if (!std::all_of(key_frame.timeStamp.begin(), key_frame.timeStamp.end(),
                     [](f32 time) { return std::isfinite(time); }) ||
        !std::is_sorted(key_frame.timeStamp.begin(), key_frame.timeStamp.end())) {
        return Err(std::string("has key times that are not finite and ascending"));
    }
    const bool cubic = key_frame.interpolation == InterpolationType::CubicSpline;
    if (!sized(key_frame.transform) || (cubic && (!sized(key_frame.in_tangent) || !sized(key_frame.out_tangent))) ||
        (!cubic && (!key_frame.in_tangent.empty() || !key_frame.out_tangent.empty()))) {
        return Err(std::string("does not hold a value of its channel per key, and tangents exactly when cubic"));
    }
    if (!finite(key_frame.transform) || !finite(key_frame.in_tangent) || !finite(key_frame.out_tangent)) {
        return Err(std::string("has values that are not finite"));
    }
    return Ok(unit);
}

} // namespace

std::string LeafNames::take(std::string_view name, std::string_view fallback) {
    std::string leaf;
    for (const char c : name) {
        leaf.push_back(std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-' ? c : '_');
    }
    return unique(taken_, leaf.empty() ? std::string(fallback) : leaf);
}

Result<Unit, std::string> TetMeshAsset::validate() const {
    if (!mesh) {
        return Err(std::string("a tet mesh asset holds no mesh"));
    }
    return mesh->validate();
}

Result<Unit, std::string> PolylineAsset::validate() const {
    if (!line) {
        return Err(std::string("a polyline asset holds no polyline"));
    }
    return line->validate();
}

Result<Unit, std::string> MeshAsset::validate() const {
    const std::shared_ptr<const geometry::SurfaceMesh> mesh = render::geometryMesh(geometry);
    if (mesh == nullptr) {
        return Err(std::string("a mesh asset is not made of a surface mesh"));
    }
    if (auto valid = validMaterials(materials, "a mesh asset's material"); !valid) {
        return valid;
    }
    if (!skin) {
        return Ok(unit);
    }
    if (geometry.kind != render::skinnedMeshKind()) {
        return Err(std::string("a mesh asset names bones but is no SkinnedMesh"));
    }
    if (skin->inverse_binds.size() > skin->bones.size() ||
        !std::all_of(skin->inverse_binds.begin(), skin->inverse_binds.end(),
                     [](const Eigen::Matrix4d &matrix) { return matrix.allFinite(); })) {
        return Err(std::string("a mesh asset has more inverse binds than bones, or ones that are not finite"));
    }
    const auto joints = mesh->attributes().get(geometry::attributes::joint_indices);
    const auto count = static_cast<i32>(skin->bones.size());
    if (joints && !std::all_of(joints->get().begin(), joints->get().end(), [&](const Eigen::Vector4i &indices) {
            return indices.minCoeff() >= 0 && indices.maxCoeff() < count;
        })) {
        return Err("a mesh asset weights a bone beyond the " + std::to_string(count) + " it names");
    }
    return Ok(unit);
}

Option<usize> SkeletonAsset::find(std::string_view name) const {
    const auto found = std::find_if(bones.begin(), bones.end(), [&](const Bone &bone) { return bone.name == name; });
    return found == bones.end() ? Option<usize>{} : Option<usize>(static_cast<usize>(found - bones.begin()));
}

Option<usize> SkeletonAsset::findJoint(std::string_view name) const {
    const auto found =
        std::find_if(joints.begin(), joints.end(), [&](const Joint &joint) { return joint.name == name; });
    return found == joints.end() ? Option<usize>{} : Option<usize>(static_cast<usize>(found - joints.begin()));
}

SpaceTransform SkeletonAsset::jointOrigin(usize index) const {
    if (joints[index].type == JointType::Affine) {
        return utils::RigidTransform<f64, 3>{};
    }
    return bones[index].parent_from_local;
}

Result<Unit, std::string> SkeletonAsset::validate() const {
    if (joints.size() != bones.size()) {
        return Err("a skeleton has " + std::to_string(bones.size()) + " bones but " + std::to_string(joints.size()) +
                   " joints, not one moving each bone");
    }
    std::set<std::string_view> bone_names;
    std::set<std::string_view> joint_names;
    for (usize index = 0; index < bones.size(); ++index) {
        const Bone &bone = bones[index];
        const Joint &joint = joints[index];
        if (bone.name.empty() || !bone_names.insert(bone.name).second) {
            return Err("skeleton bone " + std::to_string(index) + " has no name or another bone's: '" + bone.name +
                       "'");
        }
        if (bone.parent && *bone.parent >= index) {
            return Err("skeleton bone '" + bone.name + "' does not follow its parent");
        }
        if (joint.name.empty() || !joint_names.insert(joint.name).second) {
            return Err("the joint of bone '" + bone.name + "' has no name or another joint's: '" + joint.name + "'");
        }
        const bool axial = joint.type == JointType::Revolute || joint.type == JointType::Prismatic;
        if (axial && (!joint.axis.allFinite() || std::abs(joint.axis.norm() - 1.0) > 1e-6)) {
            return Err("joint '" + joint.name + "' has no unit axis");
        }
        if (joint.range && (!axial || !joint.range->finiteAndOrdered())) {
            return Err("joint '" + joint.name + "' has a range, but is not revolute or prismatic or the range is not " +
                       "finite and ordered");
        }
        const std::array<f64, 4> passive{joint.damping, joint.frictionloss, joint.stiffness, joint.armature};
        if (!std::all_of(passive.begin(), passive.end(),
                         [](f64 value) { return std::isfinite(value) && value >= 0.0; }) ||
            !std::isfinite(joint.springref)) {
            return Err("joint '" + joint.name + "' has damping, friction loss, stiffness or armature that is " +
                       "negative or not finite, or a spring reference that is not finite");
        }
        if (joint.stiffness != 0.0 && !axial) {
            return Err("joint '" + joint.name + "' has a spring but is not revolute or prismatic");
        }
    }
    return validateConstraints();
}

Result<Unit, std::string> SkeletonAsset::validateConstraints() const {
    const auto finite = [](auto values) {
        return std::all_of(values.begin(), values.end(), [](f64 value) { return std::isfinite(value); });
    };
    const auto softValid = [](const Option<physics::SoftConstraint> &softness) {
        return !softness || (softness->validReference() && softness->validImpedance());
    };
    const auto axial = [&](std::string_view name) {
        const Option<usize> joint = findJoint(name);
        return joint && (joints[*joint].type == JointType::Revolute || joints[*joint].type == JointType::Prismatic);
    };
    for (const physics::LoopConstraint &loop : constraints.loops) {
        if (!find(loop.link_a) || (loop.link_b && !find(*loop.link_b))) {
            return Err("a loop constraint of the skeleton names a bone it has not: '" + loop.link_a + "'" +
                       (loop.link_b ? " or '" + *loop.link_b + "'" : std::string()));
        }
        if (!softValid(loop.softness)) {
            return Err("the loop constraint on bone '" + loop.link_a + "' has a solref or solimp MuJoCo rejects");
        }
    }
    std::set<std::string_view> tendon_names;
    for (const physics::FixedTendon &tendon : constraints.tendons) {
        if (tendon.name.empty() || !tendon_names.insert(tendon.name).second || tendon.joints.empty()) {
            return Err("a tendon of the skeleton has no name, another tendon's or no joints: '" + tendon.name + "'");
        }
        for (const auto &[joint, coefficient] : tendon.joints) {
            if (!axial(joint) || !std::isfinite(coefficient)) {
                return Err("tendon '" + tendon.name + "' couples '" + joint +
                           "', which is no revolute or prismatic joint, or by a coefficient that is not finite");
            }
        }
        const std::array<f64, 5> passive{tendon.stiffness, tendon.damping, tendon.frictionloss, tendon.spring.lower,
                                         tendon.spring.upper};
        if (!finite(passive) || tendon.stiffness < 0.0 || tendon.damping < 0.0 || tendon.frictionloss < 0.0 ||
            tendon.spring.lower > tendon.spring.upper || (tendon.range && !tendon.range->finiteAndOrdered()) ||
            !softValid(tendon.softness)) {
            return Err("tendon '" + tendon.name + "' has a negative or not finite spring, damping or friction loss, " +
                       "an unordered spring length or range, or a solref or solimp MuJoCo rejects");
        }
    }
    for (const physics::Coupling &coupling : constraints.couplings) {
        const bool tendons = coupling.kind == physics::Coupling::Kind::Tendon;
        const auto named = [&](const std::string &name) {
            return tendons ? tendon_names.count(name) != 0 : axial(name);
        };
        if (!named(coupling.first) || (coupling.second && !named(*coupling.second))) {
            return Err("a coupling of the skeleton names '" + coupling.first + "'" +
                       (coupling.second ? " or '" + *coupling.second + "'" : std::string()) + ", which is no " +
                       (tendons ? "tendon" : "revolute or prismatic joint") + " of it");
        }
        if (!finite(coupling.polynomial) || !softValid(coupling.softness)) {
            return Err("the coupling of '" + coupling.first + "' has a coefficient that is not finite or a solref " +
                       "or solimp MuJoCo rejects");
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> AnimationAsset::validate() const {
    for (const Channel &channel : channels) {
        if (channel.joint.empty() || !channel.key_frame.joint_index.empty()) {
            return Err("animation '" + name + "' has a channel naming no joint or bound to skeletons");
        }
        if (auto valid = validKeyFrame(channel.key_frame); !valid) {
            return Err("animation '" + name + "' channel of joint '" + channel.joint + "' " + valid.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> PrefabAsset::validate() const {
    for (const Skeleton &skeleton : skeletons) {
        if (auto valid = validId(skeleton.skeleton, "a prefab skeleton"); !valid) {
            return valid;
        }
        if (skeleton.node && *skeleton.node >= nodes.size()) {
            return Err("skeleton " + skeleton.skeleton.string() + " is attached to a node that does not exist");
        }
    }
    for (usize index = 0; index < nodes.size(); ++index) {
        const Node &node = nodes[index];
        const auto *parent = std::get_if<usize>(&node.parent);
        const auto *bone = std::get_if<Bone>(&node.parent);
        if ((parent != nullptr && *parent >= index) ||
            (bone != nullptr && (bone->skeleton >= skeletons.size() ||
                                 (skeletons[bone->skeleton].node && *skeletons[bone->skeleton].node >= index)))) {
            return Err("node '" + node.name + "' does not follow what it is attached to");
        }
        for (const Renderer &renderer : node.renderers) {
            if (auto valid = validId(renderer.mesh, "renderer '" + renderer.name + "' mesh"); !valid) {
                return valid;
            }
            if (auto valid = validMaterials(renderer.materials, "renderer '" + renderer.name + "' material"); !valid) {
                return valid;
            }
            if (renderer.skeleton && *renderer.skeleton >= skeletons.size()) {
                return Err("renderer '" + renderer.name + "' names a skeleton that does not exist");
            }
        }
    }
    for (const asset::AssetId &animation : animations) {
        if (auto valid = validId(animation, "a prefab animation"); !valid) {
            return valid;
        }
    }
    return validPhysics(*this);
}

Result<ModelAssets, std::string> splitScene(const ImportedScene &scene, const asset::AssetId &id,
                                            const std::vector<asset::AssetId> &material_ids) {
    auto sources = splitSceneSources(scene, id, material_ids);
    if (!sources) {
        return Err(std::move(sources).unwrap_err());
    }
    auto meshes = buildMeshes(std::move(sources.unwrap().meshes));
    if (!meshes) {
        return Err(std::move(meshes).unwrap_err());
    }
    return Ok(ModelAssets{std::move(sources.unwrap().prefab), std::move(meshes).unwrap(),
                          std::move(sources.unwrap().skeletons), std::move(sources.unwrap().animations)});
}

Result<std::vector<std::pair<asset::AssetId, MeshAsset>>, std::string>
buildMeshes(std::vector<std::pair<asset::AssetId, MeshPart>> parts) {
    std::vector<std::pair<asset::AssetId, MeshAsset>> meshes;
    for (auto &[mesh_id, part] : parts) {
        auto geometry = buildGeometry(std::move(part.mesh));
        if (!geometry) {
            return Err("mesh " + mesh_id.string() + ": " + geometry.unwrap_err());
        }
        MeshAsset asset{std::move(geometry).unwrap(), std::move(part.materials), std::move(part.skin)};
        if (auto valid = asset.validate(); !valid) {
            return Err("mesh " + mesh_id.string() + ": " + valid.unwrap_err());
        }
        meshes.emplace_back(mesh_id, std::move(asset));
    }
    return Ok(std::move(meshes));
}

std::set<u32> meshSlots(const geometry::SurfaceMesh &mesh) {
    const auto slots = mesh.attributes().get(geometry::attributes::material_slot);
    if (!slots) {
        return mesh.faceCount() == 0 ? std::set<u32>{} : std::set<u32>{0};
    }
    return std::set<u32>(slots->get().begin(), slots->get().end());
}

Result<ModelSources, std::string> splitSceneSources(const ImportedScene &scene, const asset::AssetId &id,
                                                    const std::vector<asset::AssetId> &material_ids) {
    if (auto valid = scene.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    if (material_ids.size() != scene.materials.size()) {
        return Err(std::string("a split scene needs one material instance id per material"));
    }
    const std::string root = id.string() + "/";
    ModelSources model;
    PrefabAsset &prefab = model.prefab;

    // Joints become bones and stop being nodes, so the skeletons come first: every node needs to know whether its
    // parent is a bone.
    std::vector<Option<PrefabAsset::Bone>> bone_of(scene.nodes.size());
    LeafNames skeleton_leaves;
    for (const ImportedSkeleton &imported : scene.skeletons) {
        if (imported.joints.empty()) {
            continue;
        }
        const usize skeleton_index = model.skeletons.size();
        SkeletonAsset skeleton;
        std::set<std::string> bone_names;
        Option<usize> anchor;
        for (usize index = 0; index < imported.joints.size(); ++index) {
            const ImportedSkeleton::Joint &joint = imported.joints[index];
            const ImportedNode &node = scene.nodes[joint.node];
            if (bone_of[joint.node]) {
                return Err("node '" + node.name + "' is a joint of two skeletons");
            }
            if (!joint.parent) {
                const usize no_node = scene.nodes.size();
                if (index != 0 && anchor.value_or(no_node) != node.parent.value_or(no_node)) {
                    return Err("the roots of the skeleton of joint '" + node.name + "' have different parents");
                }
                anchor = node.parent;
            }
            const std::string name =
                unique(bone_names, node.name.empty() ? "bone_" + std::to_string(index) : node.name);
            bone_of[joint.node] = PrefabAsset::Bone{skeleton_index, name};
            // A joint's parent joint is its parent node, so the node's transform is the bone's rest pose. Its
            // translation, rotation and scale are what animations key, so the bone moves by an affine joint.
            skeleton.bones.push_back({name, joint.parent, node.parent_from_local});
            skeleton.joints.push_back({name});
        }
        const asset::AssetId skeleton_id(root + "skeletons/" +
                                         skeleton_leaves.take(skeleton.bones.front().name, "skeleton"));
        model.skeletons.emplace_back(skeleton_id, std::move(skeleton));
        // The anchor is a scene node index until the nodes are mapped below.
        prefab.skeletons.push_back({skeleton_id, anchor});
    }

    std::vector<Option<usize>> node_of(scene.nodes.size());
    for (PrefabAsset::Skeleton &skeleton : prefab.skeletons) {
        if (skeleton.node && bone_of[*skeleton.node]) {
            return Err("skeleton " + skeleton.skeleton.string() + " is attached to a joint of another skeleton");
        }
    }

    LeafNames mesh_leaves;
    std::map<std::pair<usize, usize>, usize> mesh_of;
    const auto renderer = [&](const ImportedRenderer &imported) -> Result<PrefabAsset::Renderer, std::string> {
        PrefabAsset::Renderer drawn;
        drawn.name = imported.name;
        std::map<u32, asset::AssetId> materials;
        for (const auto &[slot, material] : imported.materials) {
            materials.emplace(slot, material_ids[material]);
        }
        Option<MeshSkin> skin;
        if (imported.skin) {
            const ImportedSkin &imported_skin = scene.skins[*imported.skin];
            MeshSkin &named = skin.emplace();
            for (const usize joint : imported_skin.joints) {
                const Option<PrefabAsset::Bone> &bone = bone_of[joint];
                if (!bone || (drawn.skeleton && *drawn.skeleton != bone->skeleton)) {
                    return Err("the skin of renderer '" + imported.name +
                               "' has joints outside one skeleton, such as '" + scene.nodes[joint].name + "'");
                }
                drawn.skeleton = bone->skeleton;
                named.bones.push_back(bone->bone);
            }
            named.inverse_binds = imported_skin.inverse_binds;
        }
        const auto [found, added] =
            mesh_of.try_emplace({imported.mesh, imported.skin ? *imported.skin + 1 : 0}, model.meshes.size());
        if (added) {
            const ImportedGeometry &mesh = scene.meshes[imported.mesh];
            const asset::AssetId mesh_id(root + "meshes/" + mesh_leaves.take(mesh.name, "mesh"));
            model.meshes.emplace_back(mesh_id, MeshPart{mesh.mesh, materials, std::move(skin)});
        }
        const auto &[mesh_id, mesh] = model.meshes[found->second];
        drawn.mesh = mesh_id;
        for (const auto &[slot, material] : mesh.materials) {
            if (materials.count(slot) == 0) {
                return Err("renderer '" + imported.name + "' draws slot " + std::to_string(slot) + " of " +
                           mesh_id.string() + " without a material its other renderers give it");
            }
        }
        for (const auto &[slot, material] : materials) {
            const auto given = mesh.materials.find(slot);
            if (given == mesh.materials.end() || !(given->second == material)) {
                drawn.materials.emplace(slot, material);
            }
        }
        return Ok(std::move(drawn));
    };

    for (usize index = 0; index < scene.nodes.size(); ++index) {
        const ImportedNode &imported = scene.nodes[index];
        PrefabAsset::Node node;
        node.name = imported.name;
        if (bone_of[index]) {
            if (imported.renderers.empty()) {
                continue;
            }
            // What a joint node draws moves to a node at its bone.
            node.parent = *bone_of[index];
        } else {
            node.parent_from_local = imported.parent_from_local;
            if (imported.parent) {
                if (bone_of[*imported.parent]) {
                    node.parent = *bone_of[*imported.parent];
                } else {
                    node.parent = *node_of[*imported.parent];
                }
            }
        }
        for (const ImportedRenderer &imported_renderer : imported.renderers) {
            auto drawn = renderer(imported_renderer);
            if (!drawn) {
                return Err(std::move(drawn).unwrap_err());
            }
            node.renderers.push_back(std::move(drawn).unwrap());
        }
        node_of[index] = prefab.nodes.size();
        prefab.nodes.push_back(std::move(node));
    }
    for (PrefabAsset::Skeleton &skeleton : prefab.skeletons) {
        if (skeleton.node) {
            skeleton.node = node_of[*skeleton.node];
        }
    }

    LeafNames animation_leaves;
    for (const ImportedClip &clip : scene.clips) {
        std::map<usize, AnimationAsset> by_skeleton;
        for (const ImportedClip::Channel &channel : clip.channels) {
            if (const Option<PrefabAsset::Bone> &bone = bone_of[channel.node]) {
                AnimationAsset &animation = by_skeleton[bone->skeleton];
                animation.name = clip.name;
                animation.channels.push_back({bone->bone, channel.key_frame});
                animation.channels.back().key_frame.joint_index.clear();
            }
        }
        for (auto &[skeleton, animation] : by_skeleton) {
            std::string leaf = clip.name;
            if (by_skeleton.size() > 1) {
                leaf += "_" + model.skeletons[skeleton].second.bones.front().name;
            }
            if (auto valid = animation.validate(); !valid) {
                return Err(std::move(valid).unwrap_err());
            }
            const asset::AssetId animation_id(root + "animations/" + animation_leaves.take(leaf, "animation"));
            model.animations.emplace_back(animation_id, std::move(animation));
            prefab.animations.push_back(animation_id);
        }
    }
    if (auto valid = prefab.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(model));
}

void appendPrefab(PrefabAsset &prefab, const PrefabAsset &part, Option<usize> at) {
    const usize node_offset = prefab.nodes.size();
    const usize skeleton_offset = prefab.skeletons.size();
    const auto shiftBone = [&](const PrefabAsset::Bone &bone) {
        return PrefabAsset::Bone{bone.skeleton + skeleton_offset, bone.bone};
    };
    const auto shiftPlace = [&](const PrefabAsset::Place &place) -> PrefabAsset::Place {
        if (const auto *node = std::get_if<usize>(&place)) {
            return *node + node_offset;
        }
        return shiftBone(std::get<PrefabAsset::Bone>(place));
    };
    for (const PrefabAsset::Skeleton &skeleton : part.skeletons) {
        prefab.skeletons.push_back({skeleton.skeleton, skeleton.node ? Option<usize>(*skeleton.node + node_offset) : at,
                                    skeleton.self_collision});
    }
    for (PrefabAsset::Node node : part.nodes) {
        if (const auto *parent = std::get_if<usize>(&node.parent)) {
            node.parent = *parent + node_offset;
        } else if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            node.parent = shiftBone(*bone);
        } else if (at) {
            node.parent = *at;
        }
        for (PrefabAsset::Renderer &renderer : node.renderers) {
            if (renderer.skeleton) {
                *renderer.skeleton += skeleton_offset;
            }
        }
        prefab.nodes.push_back(std::move(node));
    }
    prefab.animations.insert(prefab.animations.end(), part.animations.begin(), part.animations.end());
    for (const PrefabAsset::Collision &collision : part.collisions) {
        prefab.collisions.push_back({collision.name, shiftPlace(collision.at), collision.collider, collision.filter});
    }
    for (const PrefabAsset::Body &body : part.bodies) {
        prefab.bodies.push_back({shiftPlace(body.at), body.body});
    }
    for (PrefabAsset::Actuator actuator : part.actuators) {
        actuator.skeleton += skeleton_offset;
        prefab.actuators.push_back(std::move(actuator));
    }
    const usize deformable_offset = prefab.deformables.size();
    for (PrefabAsset::Deformable deformable : part.deformables) {
        deformable.node += node_offset;
        prefab.deformables.push_back(std::move(deformable));
    }
    for (PrefabAsset::Attachment attachment : part.attachments) {
        attachment.deformable += deformable_offset;
        if (attachment.to) {
            attachment.to = shiftPlace(*attachment.to);
        }
        prefab.attachments.push_back(std::move(attachment));
    }
    for (PrefabAsset::Continuum continuum : part.continua) {
        continuum.node += node_offset;
        prefab.continua.push_back(std::move(continuum));
    }
}

} // namespace vernon
