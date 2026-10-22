#ifndef VERNON_PHYSICS_SIMULATION_H
#define VERNON_PHYSICS_SIMULATION_H

#include "collision_detector.h"

#include <string>
#include <vector>

namespace vernon {
namespace physics {

/// Advances every rigid body, particle and articulation in `world` by `time_step` seconds under gravity, resolving
/// `contacts`, which `detectContacts` found in the world as it is. Bodies joined by contacts are solved together; each
/// other body steps alone by semi-implicit Euler. Writes each body's pose and velocity, an articulation's state and its
/// links' poses, and clears the forces.
Result<Unit, std::string> simulate(world::World &world, const std::vector<ColliderContact> &contacts, f64 time_step);

} // namespace physics
} // namespace vernon

#endif
