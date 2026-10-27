#include "locomotion.h"

#include "foot_swing.h"
#include "physics_engine/physics_material.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace vernon {
namespace robotics {

namespace {

/// The command eases toward each new value over this many seconds, as MIT filters it.
constexpr f64 command_easing = 0.02;
/// MIT's shift of the footholds sideways as the body walks forward, by leg, and its gain.
constexpr LegArray<f64> interleave{0.08, -0.08, -0.02, 0.02};
constexpr f64 interleave_gain = -0.2;
/// MIT's gain of the velocity error in the foot placement, in seconds.
constexpr f64 velocity_error_gain = 0.03;

/// Roll, pitch and yaw of `rotation = Rz(yaw) Ry(pitch) Rx(roll)`.
Eigen::Vector3d rpyOf(const Eigen::Matrix3d &rotation) {
    return {std::atan2(rotation(2, 1), rotation(2, 2)), std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0)),
            std::atan2(rotation(1, 0), rotation(0, 0))};
}

Eigen::Matrix3d yawRotation(f64 yaw) { return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }

/// `angle` in (-pi, pi].
f64 wrapped(f64 angle) { return std::remainder(angle, 2.0 * EIGEN_PI); }

} // namespace

QuadrupedLocomotion::QuadrupedLocomotion(LocomotionOptions options, GroundHeight ground)
    : options_(std::move(options)), ground_(std::move(ground)), mpc_(options_.mpc), gait_(Gait::of(GaitKind::Stand)) {
    for (int leg = 0; leg < leg_count; ++leg) {
        forces_[leg].setZero();
        swing_start_[leg].setZero();
        foothold_[leg].setZero();
    }
}

LegArray<bool> QuadrupedLocomotion::contacts() const {
    LegArray<bool> standing{};
    for (int leg = 0; leg < leg_count; ++leg) {
        standing[leg] = gait_.phase(leg, time_ / options_.mpc.segment_time).contact;
    }
    return standing;
}

LegArray<Eigen::Vector3d> QuadrupedLocomotion::step(const QuadrupedState &state, const LocomotionCommand &command,
                                                    f64 time_step) {
    const Eigen::Vector3d rpy = rpyOf(state.rotation);
    const f64 easing = 1.0 - std::exp(-time_step / command_easing);
    command_velocity_.head<2>() += easing * (command.velocity - command_velocity_.head<2>());
    command_yaw_rate_ += easing * (command.yaw_rate - command_yaw_rate_);

    if (!started_ || (command.gait == GaitKind::Stand && gait_.kind != GaitKind::Stand)) {
        stand_position_ = state.position.head<2>();
        stand_yaw_ = rpy.z();
        planned_position_ = stand_position_;
    }
    gait_ = Gait::of(command.gait);
    const Eigen::Vector3d velocity = yawRotation(rpy.z()) * command_velocity_;

    // MIT's integral-like compensation of the roll and pitch walking leans the body into.
    const Eigen::Vector3d &actual = state.velocity;
    if (std::abs(actual.x()) > 0.2) {
        lean_integral_.y() += time_step * -rpy.y() / actual.x();
    }
    if (std::abs(actual.y()) > 0.1) {
        lean_integral_.x() += time_step * -rpy.x() / actual.y();
    }
    lean_integral_ = lean_integral_.cwiseMax(-0.25).cwiseMin(0.25);
    lean_.y() = actual.x() * lean_integral_.y();
    lean_.x() = gait_.kind == GaitKind::Pace ? 0.0 : actual.y() * lean_integral_.x();

    if (gait_.kind != GaitKind::Stand) {
        planned_position_ += time_step * velocity.head<2>();
    }
    if (!started_) {
        for (int leg = 0; leg < leg_count; ++leg) {
            swing_start_[leg] = state.legs[leg].foot;
            foothold_[leg] = state.legs[leg].foot;
        }
        started_ = true;
    }
    placeFeet(state, rpy.z(), velocity, time_step);

    const f64 segment_time = options_.mpc.segment_time;
    const auto segment = static_cast<i64>(std::floor(time_ / segment_time));
    if (!planned_segment_ || *planned_segment_ != segment) {
        planForces(state, rpy, velocity);
        planned_segment_ = segment;
    }

    LegArray<Eigen::Vector3d> torques;
    for (int leg = 0; leg < leg_count; ++leg) {
        const LegState &limb = state.legs[leg];
        const LegPhase phase = gait_.phase(leg, time_ / segment_time);
        Eigen::Vector3d force;
        if (!phase.contact) {
            if (first_swing_[leg]) {
                first_swing_[leg] = false;
                swing_start_[leg] = limb.foot;
            }
            const FootTarget target = footSwing(swing_start_[leg], foothold_[leg], options_.swing_height, phase.swing,
                                                gait_.swingTime(leg, segment_time));
            force = options_.swing_stiffness.cwiseProduct(target.position - limb.foot) +
                    options_.foot_damping.cwiseProduct(target.velocity - limb.foot_velocity);
            torques[leg] = limb.jacobian.transpose() * force;
        } else {
            first_swing_[leg] = true;
            force = -forces_[leg] - options_.foot_damping.cwiseProduct(limb.foot_velocity);
            torques[leg] = limb.jacobian.transpose() * force - options_.stance_joint_damping * limb.joint_velocity;
        }
    }
    time_ += time_step;
    return torques;
}

void QuadrupedLocomotion::placeFeet(const QuadrupedState &state, f64 yaw, const Eigen::Vector3d &velocity,
                                    f64 time_step) {
    const f64 segment_time = options_.mpc.segment_time;
    const Eigen::Matrix3d heading = yawRotation(yaw);
    const Eigen::Vector3d &actual = state.velocity;
    const f64 height = state.position.z() - ground_(state.position.head<2>());
    const f64 capture = 0.5 * height / physics::gravity_acc;
    for (int leg = 0; leg < leg_count; ++leg) {
        const f64 swing_time = gait_.swingTime(leg, segment_time);
        const f64 stance_time = gait_.stanceTime(leg, segment_time);
        if (first_swing_[leg]) {
            swing_remaining_[leg] = swing_time;
        } else {
            swing_remaining_[leg] -= time_step;
        }
        Eigen::Vector3d home(options_.feet[leg].x(), options_.feet[leg].y(), 0.0);
        home.y() += interleave[leg] * std::abs(command_velocity_.x()) * interleave_gain;
        // The foot lands where the hip will be halfway through its stance as the body turns.
        const Eigen::Vector3d turned = yawRotation(-command_yaw_rate_ * stance_time / 2.0) * home;
        Eigen::Vector3d foothold = state.position + heading * (turned + command_velocity_ * swing_remaining_[leg]);
        Eigen::Vector2d offset(actual.x() * 0.5 * stance_time + velocity_error_gain * (actual.x() - velocity.x()) +
                                   capture * actual.y() * command_yaw_rate_,
                               actual.y() * 0.5 * stance_time + velocity_error_gain * (actual.y() - velocity.y()) -
                                   capture * actual.x() * command_yaw_rate_);
        offset = offset.cwiseMax(-options_.max_foot_offset).cwiseMin(options_.max_foot_offset);
        foothold.head<2>() += offset;
        foothold.z() = ground_(foothold.head<2>());
        foothold_[leg] = foothold;
    }
}

void QuadrupedLocomotion::planForces(const QuadrupedState &state, const Eigen::Vector3d &rpy,
                                     const Eigen::Vector3d &velocity) {
    const ConvexMpcOptions &mpc = options_.mpc;
    const auto segment = static_cast<i64>(std::floor(time_ / mpc.segment_time));
    ConvexMpcProblem problem;
    problem.state = {rpy, state.position, state.angular_velocity, state.velocity};
    problem.reference.resize(mpc.horizon);
    problem.contacts.resize(mpc.horizon);
    Eigen::Vector2d start = stand_position_;
    if (gait_.kind != GaitKind::Stand) {
        const Eigen::Vector2d lead = planned_position_ - state.position.head<2>();
        start =
            state.position.head<2>() + lead.cwiseMax(-options_.max_position_lead).cwiseMin(options_.max_position_lead);
        planned_position_ = start;
    }
    for (int i = 0; i < mpc.horizon; ++i) {
        BodyState &reference = problem.reference[i];
        if (gait_.kind == GaitKind::Stand) {
            reference.rpy = Eigen::Vector3d(0.0, 0.0, rpy.z() + wrapped(stand_yaw_ - rpy.z()));
            reference.position.head<2>() = stand_position_;
        } else {
            const f64 ahead = i * mpc.segment_time;
            reference.rpy = Eigen::Vector3d(lean_.x(), lean_.y(), rpy.z() + ahead * command_yaw_rate_);
            reference.position.head<2>() = start + ahead * velocity.head<2>();
            reference.angular_velocity.z() = command_yaw_rate_;
            reference.velocity.head<2>() = velocity.head<2>();
        }
        reference.position.z() = ground_(reference.position.head<2>()) + options_.body_height;
        for (int leg = 0; leg < leg_count; ++leg) {
            problem.contacts[i][leg] = gait_.standsIn(leg, segment + i);
        }
    }
    for (int leg = 0; leg < leg_count; ++leg) {
        problem.feet[leg] = state.legs[leg].foot - state.position;
    }
    auto forces = mpc_.solve(problem);
    if (!forces) {
        ++mpc_failures_;
        mpc_error_ = std::move(forces).unwrap_err();
        return;
    }
    forces_ = std::move(forces).unwrap();
}

} // namespace robotics
} // namespace vernon
