#include "articulation.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace physics {

using kinematics::LinkTree;

f64 motorForce(const Actuator &actuator, f64 position, f64 velocity) {
    const MotorAsset &motor = actuator.motor;
    const f64 control = actuator.control_range
                            ? std::clamp(actuator.control, actuator.control_range->lower, actuator.control_range->upper)
                            : actuator.control;
    const f64 length = actuator.gear * position;
    const f64 speed = actuator.gear * velocity;
    f64 force = control;
    switch (motor.control) {
    case MotorControl::Torque:
        break;
    case MotorControl::Position:
        force = motor.kp * (control - length) - motor.kv * speed;
        break;
    case MotorControl::Velocity:
        force = motor.kv * (control - speed);
        break;
    }
    f64 lower = -motor.effort_limit;
    f64 upper = motor.effort_limit;
    if (motor.dc) {
        const f64 back = speed / motor.dc->velocity_limit;
        upper = std::clamp(motor.dc->saturation_effort * (1.0 - back), 0.0, upper);
        lower = std::clamp(motor.dc->saturation_effort * (-1.0 - back), lower, 0.0);
    }
    return std::clamp(force, lower, upper);
}

Result<Unit, std::string> articulate(world::World &world, world::Entity root, const std::vector<world::Entity> &links) {
    const std::string articulation = "articulation " + world::describe(root);
    if (!world.alive(root)) {
        return Err(articulation + " has no root");
    }
    const auto parentOf = [&](world::Entity entity) {
        const auto local = world.get<ParentFromLocal>(entity);
        return local ? local->get().parent : world::Entity{};
    };
    std::unordered_map<world::Entity, std::string> names;
    std::unordered_map<std::string, world::Entity> by_name;
    auto skeleton = std::make_shared<LinkTree>();
    for (const world::Entity link : links) {
        const std::string described = "link " + world::describe(link) + " of " + articulation;
        const auto name = world.get<world::Name>(link);
        if (!name) {
            return Err(described + " has no name");
        }
        const std::string &value = name->get().value;
        if (value == LinkTree::base_link || !by_name.emplace(value, link).second) {
            return Err(described + " has a name another link or the base has");
        }
        names.emplace(link, value);
        const auto inertia = world.get<BodyInertia>(link);
        if (!inertia) {
            return Err(described + " has no inertia");
        }
        skeleton->addLink(value, inertia->get());
    }

    std::unordered_map<world::Entity, world::Entity> joint_of;
    std::unordered_set<std::string> joint_names;
    for (const world::Entity link : links) {
        const std::string described = "link " + world::describe(link) + " of " + articulation;
        const world::Entity parent = parentOf(link);
        if (parent == root) {
            continue;
        }
        const auto joint = world.get<Joint>(parent);
        if (!joint) {
            return Err(described + " sits in neither a joint nor the root");
        }
        const std::string joint_described = "joint " + world::describe(parent) + " of " + articulation;
        const auto joint_name = world.get<world::Name>(parent);
        if (!joint_name || !joint_names.insert(joint_name->get().value).second) {
            return Err(joint_described + " has no name, shares one with another joint or moves more than one link");
        }
        const world::Entity before = parentOf(parent);
        if (before != root && names.find(before) == names.end()) {
            return Err(joint_described + " sits in neither the root nor another link");
        }
        const auto rest = transformAs<kinematics::JointPose>(world.get<ParentFromLocal>(parent)->get().transform);
        if (!rest) {
            return Err(joint_described + " is not placed by a rigid transform");
        }
        skeleton->addJoint(joint_name->get().value, before == root ? LinkTree::base_link : names.at(before),
                           names.at(link), joint->get().param, rest->get());
        joint_of.emplace(link, parent);
    }
    if (auto finalized = skeleton->finalize(); finalized.is_err()) {
        return finalized;
    }

    const kinematics::KinematicGraph &graph = skeleton->kinematicGraph();
    Articulation built{skeleton,
                       std::vector<world::Entity>(graph.boneCount()),
                       std::vector<world::Entity>(graph.boneCount()),
                       graph.restConfiguration(),
                       Eigen::VectorXd::Zero(graph.degreeOfFreedom()),
                       Eigen::VectorXd::Zero(graph.degreeOfFreedom())};
    built.links[0] = root;
    for (int bone = 1; bone < graph.boneCount(); ++bone) {
        built.links[bone] = by_name.at(graph.boneName(bone));
        if (const auto found = joint_of.find(built.links[bone]); found != joint_of.end()) {
            built.joints[bone] = found->second;
            continue;
        }
        const auto placed =
            transformAs<kinematics::JointPose>(world.get<ParentFromLocal>(built.links[bone])->get().transform);
        if (!placed) {
            return Err("link " + world::describe(built.links[bone]) + " of " + articulation +
                       " is not placed by a rigid transform");
        }
        const Eigen::Quaterniond orientation(placed->get().linear());
        const int start = graph.stateOffset(bone).first;
        built.q.segment<4>(start) << orientation.w(), orientation.x(), orientation.y(), orientation.z();
        built.q.segment<3>(start + 4) = placed->get().translation();
    }
    if (auto set = world.set(root, std::move(built)); set.is_err()) {
        return set;
    }
    return poseLinks(world, root);
}

Result<Unit, std::string>
poseLinks(world::Access<world::Reads<const Articulation>, world::Writes<ParentFromLocal>> world, world::Entity root) {
    const auto articulation = world.get<Articulation>(root);
    if (!articulation) {
        return Err(world::describe(root) + " is not the root of an articulation");
    }
    const kinematics::KinematicGraph &graph = articulation->get().model->kinematicGraph();
    if (articulation->get().q.size() != graph.configLength()) {
        return Err("articulation " + world::describe(root) + " has a configuration of the wrong size");
    }
    const Eigen::VectorXd q = articulation->get().q;
    const std::vector<world::Entity> links = articulation->get().links;
    const std::vector<world::Entity> joints = articulation->get().joints;
    for (int bone = 1; bone < graph.boneCount(); ++bone) {
        // A link without a joint entity hangs from the root by a floating joint resting at the root's frame, so its
        // motion is also its pose in the root.
        const world::Entity parent = joints[bone].valid() ? joints[bone] : links[graph.parentBone(bone)];
        if (auto placed = world.set(links[bone], ParentFromLocal{parent, graph.motion(bone, q)}); placed.is_err()) {
            return placed;
        }
    }
    return Ok(unit);
}

} // namespace physics
} // namespace vernon
