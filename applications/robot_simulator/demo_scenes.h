#ifndef DEMO_SCENES_H
#define DEMO_SCENES_H

#include "utils/types.h"
#include "world/world.h"

#include <Eigen/Core>

#include <utility>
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

enum class DeformableDemo : u8 {
    /// A cloth pinned on its four edges 0.4 m up between four posts, a box and a ball dropped into it.
    Hammock,
    /// A strip curtain hung from a rail across +x 0.7 m ahead of the origin, where the editor stands LittleDog to walk
    /// through it.
    StripCurtain,
    /// A soft cube dropped tumbled onto the edge of a ledge, off which it tips to the ground.
    JellyCube,
    /// A cable pinned at one end 1 m up and held out along +x, falling across a bar below it.
    Cable,
};

/// The entities `spawnDeformableDemo` spawned, each owned by `root`: the deformables, each with the material to draw
/// it with once the physics has stepped it (`drawDeformable`), and where a camera sees the demo from and looks at.
struct DeformableScene {
    world::Entity root;
    std::vector<std::pair<world::Entity, world::Entity>> deformables;
    Eigen::Vector3d eye;
    Eigen::Vector3d focus;
};

/// The builtin deformable `demo` with the bodies and props it meets, above a plane at height 0 for `spawnGround` to
/// catch. All are transient; destroying `root` destroys them. Undrawn, the materials are invalid and the props are
/// their colliders alone.
DeformableScene spawnDeformableDemo(world::World &world, DeformableDemo demo, bool drawn = true);

} // namespace vernon

#endif
