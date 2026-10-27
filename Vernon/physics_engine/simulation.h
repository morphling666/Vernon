#ifndef VERNON_PHYSICS_SIMULATION_H
#define VERNON_PHYSICS_SIMULATION_H

#include "collision_detector.h"

#include <string>
#include <vector>

namespace vernon {
namespace physics {

/// What a step reads and writes.
using SimulationAccess =
    world::Access<world::Reads<const BodyInertia, const Collider, const WorldFromLocal, const Joint>,
                  world::Writes<RigidMotion, PointMotion, Articulation, ParentFromLocal, Actuator, Rest>>;

/// A body is still while its speed stays under `still_speed` and its spin under `still_spin`, an articulation while
/// each of its velocity coordinates stays under `still_speed`; a group of touching bodies, each still for `rest_time`,
/// sleeps (Box2D's thresholds).
constexpr f64 still_speed = 0.01;
constexpr f64 still_spin = 0.035;
constexpr f64 rest_time = 0.5;

/// The contact margin a step of `time_step` needs: the distance bodies closing at up to `closing_speed` cover in it.
/// Colliders farther apart may meet within the step unseen, and the next step pushes them apart as from a collision.
inline f64 contactMargin(f64 time_step, f64 closing_speed = 10.0) { return time_step * closing_speed; }

/// Advances every rigid body, particle and articulation in `world` by `time_step` seconds under gravity, resolving
/// `contacts`, which `detectContacts` found in the world as it is within `contactMargin(time_step)`. Bodies joined by
/// contacts are solved together; each other body steps alone by semi-implicit Euler, unless its articulation has joint
/// ranges or dry friction, which are solved as contacts are. An articulation's joints add their armature, damping,
/// spring and actuator to its `tau`. Writes each body's pose and velocity, an articulation's state and its links'
/// poses, each actuator's force, and clears the forces. A sleeping group (see `Rest`) keeps its pose at zero velocity
/// and is written nothing.
Result<Unit, std::string> simulate(SimulationAccess world, const std::vector<ColliderContact> &contacts, f64 time_step);

} // namespace physics
} // namespace vernon

#endif
