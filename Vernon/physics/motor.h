#ifndef VERNON_PHYSICS_MOTOR_H
#define VERNON_PHYSICS_MOTOR_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <limits>
#include <string>

namespace vernon {
namespace physics {

/// What an actuator's control is: the motor's force, or the position or velocity its servo tracks.
enum class MotorControl : u8 { Torque, Position, Velocity };

/// The torque-speed curve of a DC motor: at motor velocity `w` its force lies in
/// `saturation_effort * [-1 - w / velocity_limit, 1 - w / velocity_limit]`, as Isaac Lab's `DCMotor`.
struct DcSaturation {
    f64 saturation_effort{0.0};
    f64 velocity_limit{0.0};
};

/// A motor on the motor side of an actuator's gear, as MuJoCo's position and velocity actuators: with motor length `l`
/// and velocity `w`, a position servo exerts `kp (control - l) - kv w` and a velocity servo `kv (control - w)`. The
/// force is clamped to `effort_limit` and, for a DC motor, to its saturation curve. `rotor_inertia` reflects onto the
/// joint as `gear^2` times it.
struct MotorAsset {
    MotorControl control{MotorControl::Torque};
    f64 kp{0.0};
    f64 kv{0.0};
    f64 effort_limit{std::numeric_limits<f64>::infinity()};
    Option<DcSaturation> dc;
    f64 rotor_inertia{0.0};

    /// Gains match the control: none for torque, `kp > 0` for position, `kv > 0` and no `kp` for velocity.
    Result<Unit, std::string> validate() const;
};

} // namespace physics
} // namespace vernon

#endif
