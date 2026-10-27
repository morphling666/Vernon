#include "quadruped.h"

#include "asset/asset_service.h"
#include "logger/logger.h"
#include "physics_engine/prefab_physics.h"
#include "utils/format.hpp"

#include <Eigen/Geometry>

namespace vernon {
namespace robotics {

QuadrupedModel littleDog() {
    QuadrupedModel model;
    model.prefab = asset::AssetId("robots/littledog");
    model.body = "body";
    const std::array<const char *, leg_count> names{"front_left", "front_right", "back_left", "back_right"};
    for (int leg = 0; leg < leg_count; ++leg) {
        const std::string name = names[leg];
        model.legs[leg] = {name + "_hip_roll", name + "_hip_pitch", name + "_knee", name + "_foot_center"};
        // The front knees point backward and the back knees forward, the way their ranges extend, each foot under its
        // hip. Bent the other way, the URDF's stops at 1.0 rad would leave a swing no room to lift the foot; bent less,
        // a leg reaching down a slope or a bump would straighten and flip its knee through the singularity.
        const f64 knee = leg < 2 ? -1.3 : 1.3;
        model.stance[leg] = Eigen::Vector3d(0.0, -knee / 2, knee);
    }
    model.foot_radius = 0.0103;
    // MIT's Mini Cheetah weighs 9 kg on 0.4 m legs; LittleDog 2.9 kg on 0.17 m ones.
    LocomotionOptions &options = model.options;
    options.mpc.segment_time = 0.02;
    options.mpc.max_force = 40.0;
    options.mpc.force_weight = 1e-4;
    options.mpc.weights[0] = 5.0;
    options.mpc.weights[1] = 2.0;
    // Holding x and y stiffer than MIT's keeps the stance from creeping off its asymmetric back right hip; much
    // stiffer (8 and up) and the trot over hills rolls over.
    options.mpc.weights[3] = 4.0;
    options.mpc.weights[4] = 4.0;
    options.swing_height = 0.03;
    options.swing_stiffness = Eigen::Vector3d(300, 300, 150);
    options.foot_damping = Eigen::Vector3d(3, 3, 3);
    options.stance_joint_damping = 0.02;
    options.max_position_lead = 0.05;
    options.max_foot_offset = 0.1;
    return model;
}

Quadruped::Quadruped(world::World &world, world::Entity root) : Robot(world, root) {}

Result<std::unique_ptr<Quadruped>, std::string> Quadruped::spawn(world::World &world, const QuadrupedModel &model,
                                                                 const Eigen::Vector2d &position, f64 yaw,
                                                                 GroundHeight ground) {
    auto prefab = asset::AssetService::load<PrefabAsset>(model.prefab);
    if (!prefab) {
        return Err("cannot load quadruped " + model.prefab.string() + ": " + prefab.unwrap_err());
    }
    auto spawned = physics::spawnSimulated(world, *prefab.unwrap());
    if (!spawned) {
        return Err("cannot spawn quadruped " + model.prefab.string() + ": " + spawned.unwrap_err());
    }
    const world::Entity root = spawned.unwrap().nodes.front();
    std::unique_ptr<Quadruped> robot(new Quadruped(world, root));
    const auto fail = [&](const std::string &error) -> Result<std::unique_ptr<Quadruped>, std::string> {
        world.destroy(root);
        return Err("quadruped " + model.prefab.string() + " " + error);
    };
    const auto body = robot->part(model.body).and_then([&](world::Entity link) { return robot->boneOf(link); });
    if (!body) {
        return fail("has no link " + model.body);
    }
    robot->body_bone_ = *body;

    Eigen::VectorXd q = robot->articulation().q;
    for (int leg = 0; leg < leg_count; ++leg) {
        const QuadrupedLeg &names = model.legs[leg];
        const std::array<const std::string *, 3> joints{&names.hip_roll, &names.hip_pitch, &names.knee};
        for (int j = 0; j < 3; ++j) {
            const auto entity = robot->part(*joints[j]);
            if (!entity) {
                return fail("has no joint " + *joints[j]);
            }
            const auto joint = world.get<physics::Joint>(*entity);
            const auto *revolute = joint ? joint->get().param.as<physics::kinematics::RevoluteJointParam>() : nullptr;
            if (revolute == nullptr || !world.get<physics::Actuator>(*entity)) {
                return fail("joint " + *joints[j] + " is not an actuated revolute joint");
            }
            const auto [config, velocity] = robot->stateOffset(*joints[j]);
            q(config) = model.stance[leg](j);
            robot->legs_[leg].joints[j] = {*entity, revolute->axis().cast<f64>(), velocity};
        }
        const auto foot = robot->part(names.foot);
        if (!foot) {
            return fail("has no foot frame " + names.foot);
        }
        robot->legs_[leg].foot = *foot;
    }
    // The floating base's configuration is its orientation (w, x, y, z), then its position.
    const Eigen::Quaterniond heading(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    q.head<4>() << heading.w(), heading.x(), heading.y(), heading.z();
    q.segment<3>(4) = Eigen::Vector3d(position.x(), position.y(), 0.0);
    robot->setStateVector(q, Eigen::VectorXd::Zero(robot->degreeOfFreedom()));
    // The robot rises until no foot is below the ground under it, so uneven ground pushes no foot out on the first
    // step.
    f64 rise = -std::numeric_limits<f64>::infinity();
    for (const Leg &leg : robot->legs_) {
        const Eigen::Vector3d foot = robot->worldPose(leg.foot).expect("a foot frame is posed").translation();
        rise = std::max(rise, ground(foot.head<2>()) + model.foot_radius - foot.z());
    }
    q(6) = rise;
    robot->setStateVector(q, Eigen::VectorXd::Zero(robot->degreeOfFreedom()));

    LocomotionOptions options = model.options;
    const QuadrupedState state = robot->state();
    const Eigen::Matrix3d body_from_world = state.rotation.transpose();
    options.mpc.mass = robot->mass();
    options.mpc.body_inertia = body_from_world * robot->inertia() * state.rotation;
    for (int leg = 0; leg < leg_count; ++leg) {
        options.feet[leg] = (body_from_world * (state.legs[leg].foot - state.position)).head<2>();
    }
    options.body_height = state.position.z() - ground(state.position.head<2>());
    robot->locomotion_ = std::make_unique<QuadrupedLocomotion>(std::move(options), std::move(ground));
    if (auto commanded = world.set(root, LocomotionCommand{}); !commanded) {
        return fail("cannot take a command: " + commanded.unwrap_err());
    }
    return Ok(std::move(robot));
}

QuadrupedState Quadruped::state() const {
    const LinkPose body = linkPose(body_bone_);
    const physics::Articulation &articulation = this->articulation();
    QuadrupedState state;
    state.rotation = body.linear();
    // The floating base's velocity is its angular, then linear velocity in its own frame.
    state.angular_velocity = state.rotation * articulation.v.head<3>();
    const Eigen::Vector3d body_velocity = state.rotation * articulation.v.segment<3>(3);
    state.position = centerOfMass();
    state.velocity = body_velocity + state.angular_velocity.cross(state.position - body.translation());
    for (int leg = 0; leg < leg_count; ++leg) {
        LegState &limb = state.legs[leg];
        limb.foot = worldPose(legs_[leg].foot).expect("a foot frame is posed").translation();
        for (int j = 0; j < 3; ++j) {
            const Joint &joint = legs_[leg].joints[j];
            const LinkPose frame = worldPose(joint.entity).expect("a joint is posed");
            const Eigen::Vector3d axis = frame.linear() * joint.axis;
            limb.jacobian.col(j) = axis.cross(limb.foot - frame.translation());
            limb.joint_velocity(j) = articulation.v(joint.velocity);
        }
        limb.foot_velocity = body_velocity + state.angular_velocity.cross(limb.foot - body.translation()) +
                             limb.jacobian * limb.joint_velocity;
    }
    return state;
}

void Quadruped::update(const std::vector<physics::ColliderContact> &, f64 time_step) {
    const LocomotionCommand command = world()
                                          .get<LocomotionCommand>(root())
                                          .map([](const auto &found) { return found.get(); })
                                          .value_or(LocomotionCommand{});
    const usize failures = locomotion_->mpcFailures();
    const LegArray<Eigen::Vector3d> torques = locomotion_->step(state(), command, time_step);
    if (locomotion_->mpcFailures() != failures && locomotion_->mpcError() != reported_error_) {
        reported_error_ = locomotion_->mpcError();
        VLogging.getLogger("Locomotion").VWarning("{}", reported_error_);
    }
    for (int leg = 0; leg < leg_count; ++leg) {
        for (int j = 0; j < 3; ++j) {
            physics::Actuator &actuator = world().write<physics::Actuator>(legs_[leg].joints[j].entity)->get();
            actuator.control = torques[leg](j) / actuator.gear;
        }
    }
}

} // namespace robotics
} // namespace vernon
