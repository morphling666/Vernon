#include "robotics/robot_assets.h"

#include "geometry/algorithm/quick_hull.h"
#include "robotics/robot_build.h"
#include "utils/format.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace vernon {
namespace robotics {
namespace {

using physics::kinematics::JointPose;
using Model = MjcfModel;

/// MuJoCo draws geom groups 0 to 2 by default; robots put their collision geoms in group 3.
constexpr i32 drawn_groups = 3;

JointPose framePose(const Eigen::Quaterniond &rotation, const Eigen::Vector3d &position) {
    return JointPose::from(utils::Rotation<f64, 3>::from(rotation.normalized().toRotationMatrix())
                               .expect("a unit quaternion is a rotation"),
                           position)
        .expect("MJCF positions are finite");
}

JointPose framePose(const Model::Pose &pose) { return framePose(pose.rotation, pose.position); }

JointPose shift(const Eigen::Vector3d &offset) { return framePose(Eigen::Quaterniond::Identity(), offset); }

/// Which geoms meet as MuJoCo's rule has it: two do when either's contype shares a bit with the other's conaffinity.
/// With contype in the low half of `groups` and the high half of `mask` and conaffinity the other way round, each
/// direction of the filter's test holds exactly when one of MuJoCo's does.
Result<physics::CollisionFilter, std::string> geomFilter(const Model::Geom &geom) {
    if (geom.contype > 0xFFFFU || geom.conaffinity > 0xFFFFU) {
        return Err(std::string("its contype and conaffinity use bits above the 16 the engine's filter holds"));
    }
    return Ok(
        physics::CollisionFilter{geom.contype | (geom.conaffinity << 16U), geom.conaffinity | (geom.contype << 16U)});
}

/// A geom's friction as MuJoCo's contact dimensions use it: condim 1 is frictionless, 3 slides, 4 also resists
/// spinning and 6 also rolling. Two geoms take the larger of each, as MuJoCo does at equal priority. An authored
/// softness is the material's soft constraint, MuJoCo's own.
physics::ContactMaterial geomMaterial(const Model::Geom &geom) {
    physics::ContactMaterial contact;
    const f64 sliding = geom.condim == 1 ? 0.0 : geom.friction.x();
    contact.static_friction = sliding;
    contact.dynamic_friction = sliding;
    contact.torsional_friction = geom.condim >= 4 ? geom.friction.y() : 0.0;
    contact.rolling_friction = geom.condim >= 6 ? geom.friction.z() : 0.0;
    contact.friction_combine = physics::ContactMaterial::Max;
    contact.restitution_combine = physics::ContactMaterial::Max;
    contact.priority = geom.priority;
    contact.soft_constraint = geom.softness;
    return contact;
}

class MjcfSplitter {
public:
    MjcfSplitter(const Model &mjcf, RobotBuild build) : mjcf_(mjcf), build_(std::move(build)) {}

    Result<RobotAssets, std::string> split() && {
        for (auto step : {&MjcfSplitter::skeleton, &MjcfSplitter::bodies, &MjcfSplitter::actuators}) {
            if (auto done = (this->*step)(); !done) {
                return Err("robot " + mjcf_.name + ": " + done.unwrap_err());
            }
        }
        auto robot = std::move(build_).finish();
        if (!robot) {
            return Err("robot " + mjcf_.name + ": " + robot.unwrap_err());
        }
        return robot;
    }

private:
    /// The world's content sits on the root node and every other body's on the bone named after it.
    PrefabAsset::Place place(usize body) const {
        if (body == 0) {
            return usize{0};
        }
        return PrefabAsset::Bone{0, mjcf_.bodies[body].name};
    }

    PrefabAsset::Parent parent(usize body) const {
        if (body == 0) {
            return usize{0};
        }
        return PrefabAsset::Bone{0, mjcf_.bodies[body].name};
    }

    /// The pose of `pose`, given in the body's frame, in the space of the bone holding the body's content.
    JointPose inBone(usize body, const JointPose &pose) const { return shift(-anchors_[body]) * pose; }

    /// A bone per joint of each body but the world, a body with none welded to its parent by a fixed one. MuJoCo moves
    /// a body by its joints in order, each about its own anchor along axes fixed in the body, so each bone sits at its
    /// joint's anchor with the body's axes, and the last one, named after the body, holds the body's content offset by
    /// that anchor. The bones before it are massless.
    Result<Unit, std::string> skeleton() {
        SkeletonAsset skeleton;
        anchors_.assign(mjcf_.bodies.size(), Eigen::Vector3d::Zero());
        std::vector<Option<usize>> bones(mjcf_.bodies.size());
        std::vector<std::string> massless;
        std::set<std::string> joint_names;
        for (const Model::Body &body : mjcf_.bodies) {
            for (const Model::Joint &joint : body.joints) {
                joint_names.insert(joint.name);
            }
        }
        for (usize index = 1; index < mjcf_.bodies.size(); ++index) {
            const Model::Body &body = mjcf_.bodies[index];
            const usize above = *body.parent;
            Option<usize> parent_bone = bones[above];
            // The body's frame in the space of the bone holding its parent's content. A free body's pose is only
            // MuJoCo's initial qpos: its joint's q is the body's pose in the world, as MuJoCo's qpos.
            const bool free = !body.joints.empty() && body.joints.front().type == Model::JointType::Free;
            JointPose at = free ? JointPose{} : above == 0 ? framePose(body.pose) : inBone(above, framePose(body.pose));
            Eigen::Vector3d anchor = Eigen::Vector3d::Zero();
            const auto add = [&](std::string name, SkeletonAsset::Joint joint, const Eigen::Vector3d &to) {
                skeleton.bones.push_back({std::move(name), parent_bone, at * shift(to - anchor)});
                skeleton.joints.push_back(std::move(joint));
                parent_bone = skeleton.bones.size() - 1;
                at = JointPose{};
                anchor = to;
            };
            if (body.joints.empty()) {
                if (joint_names.count(body.name) != 0) {
                    return Err("the fixed joint welding body " + body.name + " would share an MJCF joint's name");
                }
                SkeletonAsset::Joint weld;
                weld.name = body.name;
                weld.type = JointType::Fixed;
                add(body.name, std::move(weld), anchor);
            }
            for (usize at_joint = 0; at_joint < body.joints.size(); ++at_joint) {
                const Model::Joint &joint = body.joints[at_joint];
                auto converted = skeletonJoint(joint);
                if (!converted) {
                    return Err("joint " + joint.name + ": " + converted.unwrap_err());
                }
                const bool last = at_joint + 1 == body.joints.size();
                if (!last) {
                    massless.push_back(body.name + ":" + joint.name);
                }
                add(last ? body.name : massless.back(), std::move(converted).unwrap(), joint.position);
            }
            anchors_[index] = anchor;
            bones[index] = parent_bone;
        }
        auto constraints = articulationConstraints();
        if (!constraints) {
            return Err(std::move(constraints).unwrap_err());
        }
        skeleton.constraints = std::move(constraints).unwrap();
        if (auto attached = build_.skeleton(std::move(skeleton), true); !attached) {
            return attached;
        }
        // A link hangs only from a link, so the bones between a body's joints are links too.
        for (const std::string &bone : massless) {
            build_.body(PrefabAsset::Bone{0, bone}, bone, {});
        }
        return Ok(unit);
    }

    /// The body's frame at qpos0 in the world, through its ancestors' poses.
    JointPose worldPose(usize body) const {
        JointPose pose;
        for (Option<usize> at = body; at && *at != 0; at = mjcf_.bodies[*at].parent) {
            pose = framePose(mjcf_.bodies[*at].pose) * pose;
        }
        return pose;
    }

    /// Whether the body is welded to the world through jointless bodies, so it is no link of the articulation.
    bool welded(usize body) const {
        for (Option<usize> at = body; at && *at != 0; at = mjcf_.bodies[*at].parent) {
            if (!mjcf_.bodies[*at].joints.empty()) {
                return false;
            }
        }
        return true;
    }

    /// MuJoCo's equalities and fixed tendons, a loop's frames in the bones holding its bodies' content. A side welded
    /// to the world is the articulation's base, the second side, so a loop with its first welded swaps its sides.
    Result<physics::ArticulationConstraints, std::string> articulationConstraints() const {
        physics::ArticulationConstraints constraints;
        for (const Model::Loop &loop : mjcf_.loops) {
            const std::string described = loop.name.empty() ? std::string("an equality") : "equality " + loop.name;
            const bool fixed1 = welded(loop.body1);
            const bool fixed2 = welded(loop.body2);
            if (fixed1 && fixed2) {
                return Err(described + " joins two bodies welded to the world");
            }
            const bool swap = fixed1;
            const usize link = swap ? loop.body2 : loop.body1;
            const usize other = swap ? loop.body1 : loop.body2;
            const JointPose frame_link = framePose(swap ? loop.frame2 : loop.frame1);
            const JointPose frame_other = framePose(swap ? loop.frame1 : loop.frame2);
            physics::LoopConstraint converted;
            converted.kind = loop.kind == Model::Loop::Kind::Weld ? physics::LoopConstraint::Kind::Weld
                                                                  : physics::LoopConstraint::Kind::Ball;
            converted.link_a = mjcf_.bodies[link].name;
            converted.frame_a = inBone(link, frame_link);
            if (welded(other)) {
                converted.frame_b = worldPose(other) * frame_other;
            } else {
                converted.link_b = mjcf_.bodies[other].name;
                converted.frame_b = inBone(other, frame_other);
            }
            converted.softness = loop.softness;
            constraints.loops.push_back(std::move(converted));
        }
        for (const Model::Tendon &tendon : mjcf_.tendons) {
            constraints.tendons.push_back(physics::FixedTendon{tendon.name, tendon.joints, tendon.range,
                                                               tendon.stiffness, tendon.spring, tendon.damping,
                                                               tendon.frictionloss, tendon.softness});
        }
        for (const Model::Coupling &coupling : mjcf_.couplings) {
            constraints.couplings.push_back(
                physics::Coupling{coupling.kind == Model::Coupling::Kind::Tendon ? physics::Coupling::Kind::Tendon
                                                                                 : physics::Coupling::Kind::Joint,
                                  coupling.first, coupling.second, coupling.polynomial, coupling.softness});
        }
        return Ok(std::move(constraints));
    }

    static Result<SkeletonAsset::Joint, std::string> skeletonJoint(const Model::Joint &joint) {
        SkeletonAsset::Joint converted;
        converted.name = joint.name;
        converted.axis = joint.axis;
        converted.damping = joint.damping;
        converted.frictionloss = joint.frictionloss;
        converted.armature = joint.armature;
        converted.stiffness = joint.stiffness;
        converted.springref = joint.springref;
        switch (joint.type) {
        case Model::JointType::Hinge:
            converted.type = JointType::Revolute;
            converted.range = joint.range;
            break;
        case Model::JointType::Slide:
            converted.type = JointType::Prismatic;
            converted.range = joint.range;
            break;
        case Model::JointType::Ball:
            if (joint.range) {
                return Err(std::string("it is a ball joint with a range, a cone limit the engine does not have"));
            }
            converted.type = JointType::Ball;
            break;
        case Model::JointType::Free:
            converted.type = JointType::Free;
            break;
        }
        if (joint.type == Model::JointType::Ball || joint.type == Model::JointType::Free) {
            if (joint.stiffness != 0.0) {
                return Err(std::string("it is a ball or free joint with a stiffness, which only a hinge or slide has"));
            }
            converted.axis = Eigen::Vector3d::UnitZ();
        }
        return Ok(std::move(converted));
    }

    Result<physics::ColliderShape, std::string> shape(const Model::Shape &shape) {
        if (const auto *sphere = std::get_if<Model::Sphere>(&shape)) {
            return Ok(physics::ColliderShape(geometry::Sphere3f(static_cast<f32>(sphere->radius))));
        }
        if (const auto *capsule = std::get_if<Model::Capsule>(&shape)) {
            return Ok(physics::ColliderShape(
                geometry::Capsule3f(static_cast<f32>(2.0 * capsule->half_length), static_cast<f32>(capsule->radius))));
        }
        if (const auto *cylinder = std::get_if<Model::Cylinder>(&shape)) {
            return Ok(physics::ColliderShape(geometry::Cylinderf(static_cast<f32>(2.0 * cylinder->half_length),
                                                                 static_cast<f32>(cylinder->radius))));
        }
        if (const auto *box = std::get_if<Model::Box>(&shape)) {
            return Ok(physics::ColliderShape(geometry::Box3f((2.0 * box->half_extents).cast<f32>())));
        }
        if (std::holds_alternative<Model::Plane>(shape)) {
            return Ok(
                physics::ColliderShape(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ())));
        }
        return hull(std::get<Model::Mesh>(shape).asset);
    }

    /// MuJoCo collides with the convex hull of a mesh's vertices.
    Result<physics::ColliderShape, std::string> hull(usize mesh) {
        if (const auto found = hulls_.find(mesh); found != hulls_.end()) {
            return Ok(found->second);
        }
        const Model::MeshAsset &asset = mjcf_.meshes[mesh];
        auto surface = build_.collisionMesh(asset.file, asset.scale);
        if (!surface) {
            return Err(std::move(surface).unwrap_err());
        }
        hull_meshes_.emplace(mesh, surface.unwrap().first);
        std::vector<Eigen::Vector3d> points;
        for (const Eigen::Vector3f &position : surface.unwrap().second.positions()) {
            points.push_back(position.cast<f64>());
        }
        if (points.size() < 4) {
            return Err("mesh " + asset.name + " has fewer than 4 vertices, which bound no volume");
        }
        physics::ColliderShape hull = geometry::ConvexHullf(geometry::QuickHull(points).generate());
        return Ok(hulls_.emplace(mesh, std::move(hull)).first->second);
    }

    Result<Unit, std::string> bodies() {
        for (usize index = 0; index < mjcf_.bodies.size(); ++index) {
            const Model::Body &body = mjcf_.bodies[index];
            std::vector<physics::FilledShape> filled;
            for (usize at = 0; at < body.geoms.size(); ++at) {
                const Model::Geom &geom = body.geoms[at];
                const std::string name = geom.name.empty() ? utils::format("{}_geom{}", body.name, at) : geom.name;
                auto added = this->geom(index, name, geom, filled);
                if (!added) {
                    return Err("geom " + name + " of body " + body.name + ": " + added.unwrap_err());
                }
            }
            for (const Model::Site &site : body.sites) {
                build_.prefab().nodes.push_back(
                    {site.name,
                     parent(index),
                     index == 0 ? framePose(site.pose) : inBone(index, framePose(site.pose)),
                     {}});
            }
            if (index == 0) {
                continue;
            }
            physics::BodyInertia inertia;
            if (body.inertial) {
                inertia = {body.inertial->mass, body.inertial->rotational, body.inertial->center - anchors_[index]};
            } else if (body.inertia_from_geoms && !filled.empty()) {
                auto summed = physics::fillInertia(filled);
                if (!summed) {
                    return Err("body " + body.name + ": " + summed.unwrap_err());
                }
                inertia = summed.unwrap();
            }
            build_.body(place(index), body.name, inertia);
        }
        return Ok(unit);
    }

    /// Draws a geom in groups 0 to 2, collides it when it has a contype or conaffinity, and adds it to `filled` for the
    /// body's inertia when it has mass.
    Result<Unit, std::string> geom(usize body, const std::string &name, const Model::Geom &geom,
                                   std::vector<physics::FilledShape> &filled) {
        const bool plane = std::holds_alternative<Model::Plane>(geom.shape);
        if (plane && body != 0) {
            return Err(std::string("it is a plane on a moving body; MuJoCo has planes only on the world"));
        }
        const JointPose local = body == 0 ? framePose(geom.pose) : inBone(body, framePose(geom.pose));
        auto collider = shape(geom.shape);
        if (!collider) {
            return Err(std::move(collider).unwrap_err());
        }
        if (geom.group < drawn_groups && !plane) {
            if (auto drawn = draw(body, name, local, geom, collider.unwrap()); !drawn) {
                return drawn;
            }
        }
        if (geom.contype != 0 || geom.conaffinity != 0) {
            auto filter = geomFilter(geom);
            if (!filter) {
                return Err(std::move(filter).unwrap_err());
            }
            const asset::AssetId material = build_.physicsMaterial(geomMaterial(geom));
            Option<ColliderRecipe> recipe;
            if (const auto *mesh = std::get_if<Model::Mesh>(&geom.shape)) {
                recipe = ColliderRecipe{
                    {{MeshShape{MeshShape::Kind::Hull, hull_meshes_.at(mesh->asset), none}, local, material}}};
            }
            if (auto collided = build_.collide(place(body), name, {{collider.unwrap(), local, material}},
                                               filter.unwrap(), std::move(recipe));
                !collided) {
                return collided;
            }
        }
        if (body != 0 && !plane && (geom.mass ? *geom.mass > 0.0 : geom.density > 0.0)) {
            physics::FilledShape part{{collider.unwrap(), local, none}, geom.density};
            if (geom.mass) {
                auto volume = physics::fillInertia(std::vector<physics::FilledShape>{{part.shape, 1.0}});
                if (!volume || volume.unwrap().mass <= 0.0) {
                    return Err(std::string("it has a mass but bounds no volume"));
                }
                part.density = *geom.mass / volume.unwrap().mass;
            }
            filled.push_back(std::move(part));
        }
        return Ok(unit);
    }

    Result<Unit, std::string> draw(usize body, const std::string &name, const JointPose &local, const Model::Geom &geom,
                                   const physics::ColliderShape &collider) {
        RobotColor color{"material", geom.rgba, none};
        if (geom.material) {
            const Model::Material &material = mjcf_.materials[*geom.material];
            color.name = material.name;
            color.texture = material.texture;
        }
        auto material = build_.material(color);
        if (!material) {
            return Err(std::move(material).unwrap_err());
        }
        if (const auto *mesh = std::get_if<Model::Mesh>(&geom.shape)) {
            const Model::MeshAsset &asset = mjcf_.meshes[mesh->asset];
            return build_.drawModel(parent(body), name, local, asset.file, asset.scale, material.unwrap());
        }
        return build_.drawPrimitive(parent(body), name, local, collider, material.unwrap());
    }

    /// MuJoCo's actuator force is `gain * control + bias . (1, length, velocity)`; the shortcuts MuJoCo expands into
    /// it are the engine's motor controls, and a torque motor's gain folds into its gear.
    Result<Unit, std::string> actuator(const Model::Actuator &actuator, PrefabAsset::Actuator &converted) {
        physics::MotorAsset motor;
        const f64 gain = actuator.gain;
        const Eigen::Vector3d &bias = actuator.bias;
        f64 force_scale = 1.0;
        if (bias.isZero() && gain != 0.0) {
            converted.gear = actuator.gear * gain;
            force_scale = std::abs(gain);
        } else if (gain > 0.0 && bias.x() == 0.0 && bias.y() == -gain && bias.z() <= 0.0) {
            motor.control = physics::MotorControl::Position;
            motor.kp = gain;
            motor.kv = -bias.z();
            converted.gear = actuator.gear;
        } else if (gain > 0.0 && bias.x() == 0.0 && bias.y() == 0.0 && bias.z() == -gain) {
            motor.control = physics::MotorControl::Velocity;
            motor.kv = gain;
            converted.gear = actuator.gear;
        } else {
            return Err(utils::format("its gain {} and bias ({}, {}, {}) match no torque, position or velocity motor",
                                     gain, bias.x(), bias.y(), bias.z()));
        }
        if (const Option<physics::Interval> &range = actuator.force_range) {
            if (range->lower != -range->upper) {
                return Err(std::string("its forcerange is not symmetric, as the engine's effort limit is"));
            }
            motor.effort_limit = range->upper / force_scale;
        }
        converted.control_range = actuator.control_range;
        // A torque motor's symmetric control range bounds its torque as an effort limit does, and stays a bound on
        // the torque when a trainer drives the joint by position instead.
        if (const Option<physics::Interval> &range = actuator.control_range;
            motor.control == physics::MotorControl::Torque && range && range->lower == -range->upper) {
            motor.effort_limit = std::min(motor.effort_limit, range->upper);
            converted.control_range = none;
        }
        converted.motor = build_.motor(actuator.joint, motor);
        return Ok(unit);
    }

    Result<Unit, std::string> actuators() {
        std::map<std::string, const Model::Actuator *> driving;
        for (const Model::Actuator &actuator : mjcf_.actuators) {
            if (!driving.emplace(actuator.joint, &actuator).second) {
                return Err("joint " + actuator.joint + " is driven by two actuators, and an engine joint by one");
            }
        }
        for (const Model::Body &body : mjcf_.bodies) {
            for (const Model::Joint &joint : body.joints) {
                const bool driven = driving.count(joint.name) != 0;
                if (joint.type != Model::JointType::Hinge && joint.type != Model::JointType::Slide) {
                    if (driven) {
                        return Err("an actuator drives joint " + joint.name + ", which is not a hinge or slide");
                    }
                    continue;
                }
                auto group = build_.group(joint.name);
                if (!group) {
                    return Err(std::move(group).unwrap_err());
                }
                if (group.unwrap() == nullptr && !driven) {
                    continue;
                }
                const Model::Actuator *document = driven ? driving.at(joint.name) : nullptr;
                PrefabAsset::Actuator converted;
                converted.name = document != nullptr && !document->name.empty() ? document->name : joint.name;
                converted.joint = joint.name;
                if (const ActuatorGroup *replacing = group.unwrap()) {
                    converted.motor = replacing->motor;
                    converted.gear = replacing->gear.value_or(document != nullptr ? document->gear : 1.0);
                    converted.control_range = replacing->control_range;
                } else if (auto done = actuator(*document, converted); !done) {
                    return Err("actuator " + converted.name + ": " + done.unwrap_err());
                }
                build_.prefab().actuators.push_back(std::move(converted));
            }
        }
        return Ok(unit);
    }

    const Model &mjcf_;
    RobotBuild build_;
    /// Each body's content offset in its bone: the anchor of its last joint, in the body's frame.
    std::vector<Eigen::Vector3d> anchors_;
    std::map<usize, physics::ColliderShape> hulls_;
    /// The collision mesh each hull is made of, by MJCF mesh index.
    std::map<usize, asset::AssetId> hull_meshes_;
};

} // namespace

Result<RobotAssets, std::string> splitRobot(const MjcfModel &mjcf, const asset::AssetId &id,
                                            const RobotOptions &options, const std::vector<ActuatorGroup> &actuators,
                                            const RobotSources &sources) {
    if (options.base || options.collision_from_visuals) {
        return Err("robot " + mjcf.name +
                   ": an MJCF states its base and collisions, so it takes no base or collision_from_visuals");
    }
    auto build = RobotBuild::create(mjcf.name, id, sources, actuators);
    if (!build) {
        return Err("robot " + mjcf.name + ": " + build.unwrap_err());
    }
    return MjcfSplitter(mjcf, std::move(build).unwrap()).split();
}

} // namespace robotics
} // namespace vernon
