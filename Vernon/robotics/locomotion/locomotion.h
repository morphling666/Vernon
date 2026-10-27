#ifndef VERNON_ROBOTICS_LOCOMOTION_LOCOMOTION_H
#define VERNON_ROBOTICS_LOCOMOTION_LOCOMOTION_H

#include "convex_mpc.h"
#include "gait.h"

#include <Eigen/Core>

#include <functional>
#include <string>

namespace vernon {
namespace robotics {

/// What a quadruped is asked to do, as a component of its root: walk in `gait` at `velocity` in its heading's frame
/// (x forward, y left) while turning at `yaw_rate` radians per second counterclockwise.
struct LocomotionCommand {
    GaitKind gait{GaitKind::Stand};
    Eigen::Vector2d velocity{Eigen::Vector2d::Zero()};
    f64 yaw_rate{0.0};
};

/// A leg as the controller sees it, in world space: its foot, the foot's velocity, and the Jacobian of the foot's
/// velocity relative to the body by the leg's joint velocities (hip roll, hip pitch, knee).
struct LegState {
    Eigen::Vector3d foot{Eigen::Vector3d::Zero()};
    Eigen::Vector3d foot_velocity{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d jacobian{Eigen::Matrix3d::Zero()};
    Eigen::Vector3d joint_velocity{Eigen::Vector3d::Zero()};
};

/// The robot as the controller sees it, in world space: the body's orientation (world from body), the center of mass
/// and its velocity, the body's angular velocity, and the legs.
struct QuadrupedState {
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    LegArray<LegState> legs;
};

/// The height of the ground under a world point's x and y.
using GroundHeight = std::function<f64(const Eigen::Vector2d &)>;

struct LocomotionOptions {
    /// `mpc.segment_time` is also the gaits' segment.
    ConvexMpcOptions mpc;
    /// The center of mass's height above the ground.
    f64 body_height{0.3};
    /// Where each foot lands relative to the center of mass, in the body's frame, when the robot stands still.
    LegArray<Eigen::Vector2d> feet{};
    f64 swing_height{0.06};
    /// A swinging foot's Cartesian stiffness and damping, along world axes; a standing foot keeps the damping.
    Eigen::Vector3d swing_stiffness{700, 700, 150};
    Eigen::Vector3d foot_damping{7, 7, 7};
    /// A standing leg's joint damping.
    f64 stance_joint_damping{0.2};
    /// How far the planned position may lead or lag the body.
    f64 max_position_lead{0.1};
    /// How far the velocity terms of the foot placement may move a foot.
    f64 max_foot_offset{0.3};
};

/// MIT Cheetah-Software's convex MPC locomotion (`ConvexMPCLocomotion`): a gait schedules each leg's stance and swing;
/// standing legs push with the forces the convex MPC plans for the body to follow the commanded velocity and turn,
/// and swinging legs track a swing toward a Raibert-style foothold with a capture-point term.
class QuadrupedLocomotion {
public:
    QuadrupedLocomotion(LocomotionOptions options, GroundHeight ground);

    /// The torques of each leg's joints (hip roll, hip pitch, knee) through the next `time_step` seconds. A failed MPC
    /// keeps the forces it planned last, and counts in `mpcFailures`.
    LegArray<Eigen::Vector3d> step(const QuadrupedState &state, const LocomotionCommand &command, f64 time_step);

    /// The gait whose phases the legs are in.
    GaitKind gait() const { return gait_.kind; }
    /// The legs the gait has on the ground now.
    LegArray<bool> contacts() const;
    usize mpcFailures() const { return mpc_failures_; }
    /// The last MPC error.
    const std::string &mpcError() const { return mpc_error_; }
    const LocomotionOptions &options() const { return options_; }

private:
    void planForces(const QuadrupedState &state, const Eigen::Vector3d &rpy, const Eigen::Vector3d &velocity);
    void placeFeet(const QuadrupedState &state, f64 yaw, const Eigen::Vector3d &velocity, f64 time_step);

    LocomotionOptions options_;
    GroundHeight ground_;
    ConvexMpc mpc_;
    Gait gait_;
    /// Seconds since the controller started; the gaits' phases and the MPC's segments are its multiples.
    f64 time_{0.0};
    /// The segment the MPC last planned in; none before the first step.
    Option<i64> planned_segment_;
    bool started_{false};
    /// Where a standing robot holds its center of mass and heading.
    Eigen::Vector2d stand_position_{Eigen::Vector2d::Zero()};
    f64 stand_yaw_{0.0};
    /// The position the walking body should be at, integrated from the commanded velocity.
    Eigen::Vector2d planned_position_{Eigen::Vector2d::Zero()};
    /// MIT's integral of the roll and pitch errors per unit of velocity, and the lean it gives.
    Eigen::Vector2d lean_integral_{Eigen::Vector2d::Zero()};
    Eigen::Vector2d lean_{Eigen::Vector2d::Zero()};
    Eigen::Vector3d command_velocity_{Eigen::Vector3d::Zero()};
    f64 command_yaw_rate_{0.0};
    LegArray<Eigen::Vector3d> forces_;
    LegArray<bool> first_swing_{true, true, true, true};
    LegArray<f64> swing_remaining_{};
    LegArray<Eigen::Vector3d> swing_start_;
    LegArray<Eigen::Vector3d> foothold_;
    usize mpc_failures_{0};
    std::string mpc_error_;
};

} // namespace robotics
} // namespace vernon

#endif
