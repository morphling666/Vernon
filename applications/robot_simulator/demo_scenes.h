#ifndef DEMO_SCENES_H
#define DEMO_SCENES_H

#include "utils/types.h"
#include "world/world.h"

#include <vector>

namespace vernon {

/// A static ground plane facing +z at `height`, drawn as a 10 m checker-tiled square, transient.
world::Entity spawnGround(world::World &world, f64 height);

/// The bodies `spawnBodyDrop` dropped, each owned by `root`.
struct BodyDrop {
    world::Entity root;
    /// Boxes, slabs, spheres, capsules, cylinders and convex cones.
    std::vector<world::Entity> rigid_bodies;
    std::vector<world::Entity> particles;
    /// The roots of the articulations: capsule chains hinged about alternating axes, and tables on four sprung legs.
    std::vector<world::Entity> articulations;
};

/// Every kind of body the simulation moves, at rest above a plane at height 0 for `spawnGround` to catch: two staggered
/// layers of tumbled rigid bodies over the origin, so the upper layer lands on the lower, a grid of particles above
/// them, tilted articulations either side along y, and one chain falling across the pile. All are transient; destroying
/// `root` destroys them. Drawing them builds materials, which needs a render device; undrawn, they are bodies and
/// colliders alone.
BodyDrop spawnBodyDrop(world::World &world, bool drawn = true);

} // namespace vernon

#endif
