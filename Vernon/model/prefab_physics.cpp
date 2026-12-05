#include "prefab_physics.h"

#include "model/model_artifact.h"
#include "physics/articulation.h"
#include "physics/deformable_derivation.h"
#include "physics/physics_assets.h"
#include "physics/physics_traits.h"
#include "render/scene/mesh_geometry.h"
#include "utils/format.hpp"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <map>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon {
namespace physics {
namespace {

using kinematics::JointParam;
using world::Entity;

/// What simulating a prefab adds to the world, gathered before anything is added.
struct PhysicsPlan {
    struct Part {
        Entity at;
        std::string name;
        kinematics::JointPose pose;
        Collider collider;
    };
    struct Articulated {
        Entity root;
        std::vector<Entity> links;
        bool self_collision{false};
        /// None for a skeleton without loops, tendons or couplings.
        Option<ArticulationConstraints> constraints;
    };
    std::vector<std::pair<Entity, BodyInertia>> inertias;
    /// Node bodies with their world poses, which they keep when they leave their parents.
    std::vector<std::pair<Entity, ColliderPose>> free;
    std::vector<std::pair<Entity, Joint>> joints;
    std::vector<std::pair<Entity, Actuator>> actuators;
    std::vector<Part> colliders;
    std::vector<Articulated> articulations;
    std::vector<std::pair<Entity, Deformable>> deformables;
    std::vector<std::pair<Entity, DeformableAttachments>> attachments;
    std::vector<std::pair<Entity, Continuum>> continua;
};

JointParam jointParam(const SkeletonAsset::Joint &joint) {
    const Eigen::Vector3f axis = joint.axis.cast<f32>();
    kinematics::JointLimit limit;
    if (joint.range) {
        limit.lower = joint.range->lower;
        limit.upper = joint.range->upper;
    }
    switch (joint.type) {
    case JointType::Revolute:
        return joint.range ? JointParam(kinematics::RevoluteJointParam(axis, limit))
                           : JointParam(kinematics::ContinuousJointParam(axis));
    case JointType::Prismatic:
        return kinematics::PrismaticJointParam(axis, limit);
    case JointType::Free:
        return kinematics::FloatingJointParam{};
    case JointType::Ball:
        return kinematics::SphericalJointParam{};
    case JointType::Fixed:
    case JointType::Affine:
        break;
    }
    return kinematics::FixedJointParam{};
}

Entity parentOf(const world::World &world, Entity entity) {
    const auto local = world.get<ParentFromLocal>(entity);
    return local ? local->get().parent : Entity{};
}

class Planner {
public:
    Planner(const world::World &world, const PrefabAsset &prefab, const SpawnedPrefab &spawned)
        : world_(world), prefab_(prefab), spawned_(spawned), skeletons_(prefab.skeletons.size()),
          bone_bodies_(prefab.skeletons.size()) {}

    Result<PhysicsPlan, std::string> plan() && {
        if (spawned_.nodes.size() != prefab_.nodes.size() || spawned_.skeletons.size() != prefab_.skeletons.size()) {
            return Err(std::string("the spawned prefab has other nodes or skeletons than its prefab"));
        }
        for (const PrefabAsset::Collision &collision : prefab_.collisions) {
            if (auto planned = planCollision(collision); !planned) {
                return Err("collision " + collision.name + ": " + planned.unwrap_err());
            }
        }
        for (const PrefabAsset::Body &body : prefab_.bodies) {
            if (auto planned = planBody(body); !planned) {
                return Err("the body at " + describe(body.at) + ": " + planned.unwrap_err());
            }
        }
        for (const PrefabAsset::Actuator &actuator : prefab_.actuators) {
            if (auto planned = planActuator(actuator); !planned) {
                return Err("actuator " + actuator.name + ": " + planned.unwrap_err());
            }
        }
        std::unordered_set<Entity> roots;
        for (usize index = 0; index < prefab_.skeletons.size(); ++index) {
            if (auto planned = planArticulation(index, roots); !planned) {
                return Err("skeleton " + prefab_.skeletons[index].skeleton.string() + ": " + planned.unwrap_err());
            }
        }
        for (const PrefabAsset::Deformable &deformable : prefab_.deformables) {
            if (auto planned = planDeformable(deformable); !planned) {
                return Err("deformable " + deformable.name + ": " + planned.unwrap_err());
            }
        }
        if (auto planned = planAttachments(); !planned) {
            return Err(std::move(planned).unwrap_err());
        }
        for (const PrefabAsset::Continuum &continuum : prefab_.continua) {
            if (auto planned = planContinuum(continuum); !planned) {
                return Err("continuum " + continuum.name + ": " + planned.unwrap_err());
            }
        }
        return Ok(std::move(plan_));
    }

private:
    std::string describe(const PrefabAsset::Place &place) const {
        if (const auto *node = std::get_if<usize>(&place)) {
            return "node " + prefab_.nodes[*node].name;
        }
        const auto &bone = std::get<PrefabAsset::Bone>(place);
        return "bone " + bone.bone + " of skeleton " + prefab_.skeletons[bone.skeleton].skeleton.string();
    }

    Result<const SkeletonAsset *, std::string> skeleton(usize index) {
        if (!skeletons_[index]) {
            auto loaded = asset::AssetService::load<SkeletonAsset>(prefab_.skeletons[index].skeleton);
            if (!loaded) {
                return Err(std::move(loaded).unwrap_err());
            }
            skeletons_[index] = std::move(loaded).unwrap();
            bone_bodies_[index].resize((*skeletons_[index])->bones.size());
        }
        return Ok(static_cast<const SkeletonAsset *>(&**skeletons_[index]));
    }

    /// The bone's index, for a bone place.
    Result<std::pair<Entity, Option<usize>>, std::string> resolve(const PrefabAsset::Place &place) {
        if (const auto *node = std::get_if<usize>(&place)) {
            return Ok(std::make_pair(spawned_.nodes[*node], Option<usize>{}));
        }
        const auto &bone = std::get<PrefabAsset::Bone>(place);
        auto loaded = skeleton(bone.skeleton);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        const Option<usize> index = loaded.unwrap()->find(bone.bone);
        if (!index) {
            return Err("the skeleton has no bone " + bone.bone);
        }
        return Ok(std::make_pair(spawned_.skeletons[bone.skeleton].bones[*index], index));
    }

    Result<Unit, std::string> planCollision(const PrefabAsset::Collision &collision) {
        auto at = resolve(collision.at);
        auto collider = asset::AssetService::load<ColliderAsset>(collision.collider);
        if (!at || !collider) {
            return Err(at ? collider.unwrap_err() : at.unwrap_err());
        }
        const Entity entity = at.unwrap().first;
        const std::vector<ColliderAsset::Shape> &shapes = collider.unwrap()->shapes;
        for (usize index = 0; index < shapes.size(); ++index) {
            ContactMaterial material;
            Option<f64> density;
            if (shapes[index].material) {
                auto loaded = asset::AssetService::load<PhysicsMaterialAsset>(*shapes[index].material);
                if (!loaded) {
                    return Err(std::move(loaded).unwrap_err());
                }
                material = loaded.unwrap()->contact;
                density = loaded.unwrap()->density;
            }
            plan_.colliders.push_back(
                {entity, shapes.size() == 1 ? collision.name : utils::format("{}_{}", collision.name, index),
                 shapes[index].pose, Collider{shapes[index].shape, material, collision.filter}});
            shapes_at_[entity].emplace_back(shapes[index], density);
        }
        return Ok(unit);
    }

    Result<Unit, std::string> planBody(const PrefabAsset::Body &body) {
        auto at = resolve(body.at);
        if (!at) {
            return Err(std::move(at).unwrap_err());
        }
        const auto [entity, bone] = at.unwrap();
        BodyInertia inertia;
        if (body.body) {
            auto asset = asset::AssetService::load<BodyAsset>(*body.body);
            if (!asset) {
                return Err(std::move(asset).unwrap_err());
            }
            inertia = asset.unwrap()->inertia;
        } else {
            const auto shapes = shapes_at_.find(entity);
            if (shapes == shapes_at_.end()) {
                return Err(std::string("a body without a .vbody has no collider to fill"));
            }
            std::vector<FilledShape> filled;
            for (const auto &[shape, density] : shapes->second) {
                if (!density) {
                    return Err(std::string("a body without a .vbody has a collider whose material gives no density"));
                }
                filled.push_back({shape, *density});
            }
            auto filled_inertia = fillInertia(filled);
            if (!filled_inertia) {
                return Err(std::move(filled_inertia).unwrap_err());
            }
            inertia = std::move(filled_inertia).unwrap();
        }
        if (bone) {
            bone_bodies_[std::get<PrefabAsset::Bone>(body.at).skeleton][*bone] = inertia;
            return Ok(unit);
        }
        if (inertia.mass <= 0.0) {
            return Err(std::string("a free body needs a positive mass"));
        }
        const auto world_from_local = world_.get<WorldFromLocal>(entity);
        if (!world_from_local) {
            return Err(std::string("a free body needs a world pose"));
        }
        const auto pose = transformAs<ColliderPose>(world_from_local->get().transform);
        if (!pose) {
            return Err(std::string("a free body needs a rigid world pose"));
        }
        plan_.inertias.emplace_back(entity, inertia);
        plan_.free.emplace_back(entity, pose->get());
        return Ok(unit);
    }

    Result<Unit, std::string> planActuator(const PrefabAsset::Actuator &actuator) {
        auto loaded = skeleton(actuator.skeleton);
        auto motor = asset::AssetService::load<MotorAsset>(actuator.motor);
        if (!loaded || !motor) {
            return Err(loaded ? motor.unwrap_err() : loaded.unwrap_err());
        }
        const SkeletonAsset &asset = *loaded.unwrap();
        const Option<usize> joint = asset.findJoint(actuator.joint);
        if (!joint) {
            return Err("the skeleton has no joint " + actuator.joint);
        }
        const JointType type = asset.joints[*joint].type;
        if ((type != JointType::Revolute && type != JointType::Prismatic) || !bone_bodies_[actuator.skeleton][*joint]) {
            return Err("joint " + actuator.joint + " is not a revolute or prismatic joint moving a body");
        }
        armatures_[{actuator.skeleton, *joint}] += actuator.gear * actuator.gear * motor.unwrap()->rotor_inertia;
        plan_.actuators.emplace_back(
            spawned_.skeletons[actuator.skeleton].joints[*joint],
            Actuator{actuator.name, *motor.unwrap(), actuator.gear, actuator.control_range, 0.0});
        return Ok(unit);
    }

    /// The bodies on a skeleton's bones become links of one articulation, rooted at what the skeleton is attached to.
    Result<Unit, std::string> planArticulation(usize index, std::unordered_set<Entity> &roots) {
        if (!skeletons_[index]) {
            return Ok(unit);
        }
        const SkeletonAsset &asset = **skeletons_[index];
        const SpawnedSkeleton &spawned = spawned_.skeletons[index];
        const std::vector<Option<BodyInertia>> &inertias = bone_bodies_[index];
        PhysicsPlan::Articulated articulated;
        const usize planned_inertias = plan_.inertias.size();
        const usize planned_joints = plan_.joints.size();
        bool welded = true;
        for (usize bone = 0; bone < asset.bones.size(); ++bone) {
            if (!inertias[bone]) {
                continue;
            }
            const std::string &name = asset.bones[bone].name;
            const SkeletonAsset::Joint &joint = asset.joints[bone];
            welded = welded && joint.type == JointType::Fixed;
            if (name == kinematics::LinkTree::base_link) {
                return Err("bone " + name + " is named as an articulation's base");
            }
            if (joint.type == JointType::Affine || !transformAs<kinematics::JointPose>(asset.jointOrigin(bone))) {
                return Err("bone " + name + " is moved by an affine joint or one whose origin is not rigid");
            }
            if (const Option<usize> parent = asset.bones[bone].parent) {
                if (!inertias[*parent]) {
                    return Err("bone " + name + " hangs from bone " + asset.bones[*parent].name +
                               ", which has no body");
                }
            } else {
                const Entity root = parentOf(world_, spawned.joints[bone]);
                if (!root.valid() || (articulated.root.valid() && articulated.root != root)) {
                    return Err("root bone " + name + " is attached to no entity or to another than the others");
                }
                articulated.root = root;
            }
            const auto armature = armatures_.find({index, bone});
            plan_.inertias.emplace_back(spawned.bones[bone], *inertias[bone]);
            plan_.joints.emplace_back(
                spawned.joints[bone],
                Joint{jointParam(joint),
                      JointDynamics{joint.damping, joint.frictionloss, joint.stiffness, joint.springref,
                                    joint.armature + (armature == armatures_.end() ? 0.0 : armature->second)}});
            articulated.links.push_back(spawned.bones[bone]);
        }
        if (articulated.links.empty()) {
            return Ok(unit);
        }
        if (!articulated.root.valid()) {
            return Err(std::string("no body is on a root bone"));
        }
        const bool free_root = std::any_of(plan_.free.begin(), plan_.free.end(),
                                           [&](const auto &body) { return body.first == articulated.root; });
        const bool moving_root = free_root || world_.get<BodyInertia>(articulated.root) ||
                                 std::any_of(plan_.inertias.begin(), plan_.inertias.end(),
                                             [&](const auto &body) { return body.first == articulated.root; });
        // Welded throughout to a root nothing moves, the skeleton's colliders are static shapes. An articulation
        // without coordinates would be a body per world in a batch, and its links would not meet other articulations'.
        if (welded && !moving_root) {
            plan_.inertias.resize(planned_inertias);
            plan_.joints.resize(planned_joints);
            return Ok(unit);
        }
        if (world_.get<Articulation>(articulated.root) || free_root || !roots.insert(articulated.root).second) {
            return Err(world::describe(articulated.root) + " is already the root of an articulation or a free body");
        }
        articulated.self_collision = prefab_.skeletons[index].self_collision;
        const ArticulationConstraints &constraints = asset.constraints;
        if (!constraints.loops.empty() || !constraints.tendons.empty() || !constraints.couplings.empty()) {
            articulated.constraints = constraints;
        }
        plan_.articulations.push_back(std::move(articulated));
        return Ok(unit);
    }

    /// The particles of the deformable's simulation mesh, one per point.
    static Result<usize, std::string> particles(const PrefabAsset::Deformable &deformable) {
        switch (deformable.kind) {
        case SimulationMesh::Triangles: {
            auto mesh = asset::AssetService::load<MeshAsset>(deformable.mesh);
            if (!mesh) {
                return Err(std::move(mesh).unwrap_err());
            }
            const std::shared_ptr<const geometry::SurfaceMesh> surface = render::geometryMesh(mesh.unwrap()->geometry);
            if (surface == nullptr) {
                return Err("mesh " + deformable.mesh.string() + " is not made of a surface mesh");
            }
            return Ok(surface->pointCount());
        }
        case SimulationMesh::Tets: {
            auto mesh = asset::AssetService::load<TetMeshAsset>(deformable.mesh);
            if (!mesh) {
                return Err(std::move(mesh).unwrap_err());
            }
            return Ok(mesh.unwrap()->mesh->pointCount());
        }
        case SimulationMesh::Polyline: {
            auto line = asset::AssetService::load<PolylineAsset>(deformable.mesh);
            if (!line) {
                return Err(std::move(line).unwrap_err());
            }
            return Ok(line.unwrap()->line->positions().size());
        }
        }
        return Err(std::string("its simulation mesh is of an unknown kind"));
    }

    Result<Unit, std::string> planDeformable(const PrefabAsset::Deformable &deformable) {
        auto material = asset::AssetService::load<PhysicsMaterialAsset>(deformable.material);
        if (!material) {
            return Err(std::move(material).unwrap_err());
        }
        const PhysicsMaterialAsset &sections = *material.unwrap();
        const std::string of = "material " + deformable.material.string();
        if (!sections.density || !sections.elastic) {
            return Err(of + " needs a density and an elastic section");
        }
        if (deformable.kind == SimulationMesh::Triangles && !sections.shell) {
            return Err(of + " needs a shell section for a cloth");
        }
        if (deformable.kind == SimulationMesh::Polyline && !sections.rod) {
            return Err(of + " needs a rod section for a rod");
        }
        auto derived = asset::AssetService::load<DerivedDeformableAsset>(deformable.derived);
        auto count = particles(deformable);
        if (!derived || !count) {
            return Err(derived ? count.unwrap_err() : derived.unwrap_err());
        }
        if (derived.unwrap()->derivation.particles != count.unwrap()) {
            return Err(utils::format("its derived data is over {} particles, not its mesh's {}; cook it again",
                                     derived.unwrap()->derivation.particles, count.unwrap()));
        }
        plan_.deformables.emplace_back(spawned_.nodes[deformable.node],
                                       Deformable{deformable.kind, deformable.mesh, deformable.derived,
                                                  deformable.material, deformable.mass, deformable.drag,
                                                  deformable.self_contact});
        return Ok(unit);
    }

    Result<Unit, std::string> planAttachments() {
        std::vector<DeformableAttachments> held(prefab_.deformables.size());
        for (const PrefabAsset::Attachment &attachment : prefab_.attachments) {
            Entity to;
            if (attachment.to) {
                auto resolved = resolve(*attachment.to);
                if (!resolved) {
                    return Err("attachment " + attachment.name + ": " + resolved.unwrap_err());
                }
                to = resolved.unwrap().first;
            }
            held[attachment.deformable].attachments.push_back(
                {attachment.name, attachment.low, attachment.high, to, attachment.stiffness});
        }
        for (usize index = 0; index < held.size(); ++index) {
            if (!held[index].attachments.empty()) {
                plan_.attachments.emplace_back(spawned_.nodes[prefab_.deformables[index].node], std::move(held[index]));
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> planContinuum(const PrefabAsset::Continuum &continuum) {
        auto material = asset::AssetService::load<PhysicsMaterialAsset>(continuum.material);
        if (!material) {
            return Err(std::move(material).unwrap_err());
        }
        const PhysicsMaterialAsset &sections = *material.unwrap();
        if (!sections.density || !sections.elastic || !sections.granular) {
            return Err("material " + continuum.material.string() +
                       " needs a density, an elastic section and a granular section");
        }
        plan_.continua.emplace_back(spawned_.nodes[continuum.node],
                                    Continuum{continuum.region, continuum.material, continuum.velocity, continuum.bed});
        return Ok(unit);
    }

    const world::World &world_;
    const PrefabAsset &prefab_;
    const SpawnedPrefab &spawned_;
    std::vector<Option<asset::AssetHandle<SkeletonAsset>>> skeletons_;
    /// The inertias of the bodies on each skeleton's bones, by bone index.
    std::vector<std::vector<Option<BodyInertia>>> bone_bodies_;
    /// The colliders' shapes at each place with their materials' densities, which fill a body without a `.vbody`.
    std::unordered_map<Entity, std::vector<std::pair<ColliderAsset::Shape, Option<f64>>>> shapes_at_;
    /// Rotor inertia the actuators reflect onto each joint, by skeleton and joint index.
    std::map<std::pair<usize, usize>, f64> armatures_;
    PhysicsPlan plan_;
};

/// Adds what `Planner` gathered, which `articulate` accepts as the plan checked everything it checks.
void apply(world::World &world, const PhysicsPlan &plan) {
    for (const auto &[entity, inertia] : plan.inertias) {
        world.set(entity, inertia).expect("a spawned body is alive");
    }
    for (const auto &[entity, pose] : plan.free) {
        world.set(entity, ParentFromLocal{Entity{}, pose}).expect("a spawned node is alive");
        world.set(entity, RigidMotion{}).expect("a spawned node is alive");
    }
    for (const auto &[entity, joint] : plan.joints) {
        world.set(entity, joint).expect("a spawned joint is alive");
    }
    for (const auto &[entity, actuator] : plan.actuators) {
        world.set(entity, actuator).expect("a spawned joint is alive");
    }
    for (const PhysicsPlan::Part &part : plan.colliders) {
        const Entity collider = spawnPart(world, part.name, part.at, part.pose);
        world.set(collider, part.collider).expect("a new collider is alive");
    }
    for (const PhysicsPlan::Articulated &articulated : plan.articulations) {
        articulate(world, articulated.root, articulated.links).expect("a planned skeleton articulates");
        if (articulated.self_collision) {
            world.set(articulated.root, SelfCollision{}).expect("an articulated root is alive");
        }
        if (articulated.constraints) {
            world.set(articulated.root, *articulated.constraints).expect("an articulated root is alive");
        }
    }
    for (const auto &[entity, deformable] : plan.deformables) {
        world.set(entity, deformable).expect("a spawned node is alive");
    }
    for (const auto &[entity, attachments] : plan.attachments) {
        world.set(entity, attachments).expect("a spawned node is alive");
    }
    for (const auto &[entity, continuum] : plan.continua) {
        world.set(entity, continuum).expect("a spawned node is alive");
    }
}

} // namespace

Result<Unit, std::string> spawnPhysics(world::World &world, const PrefabAsset &prefab, const SpawnedPrefab &spawned) {
    auto plan = Planner(world, prefab, spawned).plan();
    if (!plan) {
        return Err(std::move(plan).unwrap_err());
    }
    apply(world, plan.unwrap());
    return Ok(unit);
}

Result<SpawnedPrefab, std::string> spawnSimulated(world::World &world, const PrefabAsset &prefab, Entity parent) {
    auto resources = spawnResources(world, prefab, parent);
    if (!resources) {
        return Err(std::move(resources).unwrap_err());
    }
    auto spawned = spawn(world, prefab, resources.unwrap(), parent);
    if (!spawned) {
        destroyResources(world, resources.unwrap());
        return spawned;
    }
    if (auto simulated = spawnPhysics(world, prefab, spawned.unwrap()); !simulated) {
        despawn(world, prefab, spawned.unwrap());
        destroyResources(world, resources.unwrap());
        return Err(std::move(simulated).unwrap_err());
    }
    return spawned;
}

} // namespace physics
} // namespace vernon
