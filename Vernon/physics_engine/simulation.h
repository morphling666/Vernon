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
                  world::Writes<RigidMotion, PointMotion, Articulation, ParentFromLocal, Actuator>>;

/// Advances every rigid body, particle and articulation in `world` by `time_step` seconds under gravity, resolving
/// `contacts`, which `detectContacts` found in the world as it is. Bodies joined by contacts are solved together; each
/// other body steps alone by semi-implicit Euler, unless it has joints with dry friction, which are solved as contacts
/// are. An articulation's joints add their armature, damping, spring and actuator to its `tau`. Writes each body's pose
/// and velocity, an articulation's state and its links' poses, each actuator's force, and clears the forces.
Result<Unit, std::string> simulate(SimulationAccess world, const std::vector<ColliderContact> &contacts, f64 time_step);

} // namespace physics
} // namespace vernon

#endif
