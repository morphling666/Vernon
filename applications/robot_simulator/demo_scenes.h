#ifndef DEMO_SCENES_H
#define DEMO_SCENES_H

#include "robotics/locomotion/quadruped.h"
#include "utils/types.h"
#include "world/world.h"

#include <Eigen/Core>

#include <filesystem>
#include <map>
#include <memory>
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
    /// A strip curtain hung from a rail across +x 0.35 m ahead of the origin, where the editor stands LittleDog to walk
    /// through it.
    StripCurtain,
    /// A soft cube dropped tumbled onto the edge of a ledge, off which it tips to the ground.
    JellyCube,
    /// A cable pinned at one end 1 m up and held out along +x, falling across a bar below it.
    Cable,
    /// A cloth hung by its top edge 0.55 m up, swaying to rest.
    Curtain,
    /// A bed of sand `sand_depth` deep from x -0.39 to 0.69 m and y -0.3 to 0.3 m, on which the editor stands
    /// LittleDog at the origin, its feet enlarged to `sand_foot_radius`. The bed's vertical sides slump about 0.2 m
    /// inward, so a narrower bed runs out from under the feet.
    SandBed,
};

/// The builtin scene `demo` opens (assets/builtin/physics/scenes), whose prefab instance holds the deformable or the
/// continuum and what it meets.
std::filesystem::path demoScene(DeformableDemo demo);

/// Where a camera sees `demo` from and looks at.
struct DemoView {
    Eigen::Vector3d eye;
    Eigen::Vector3d focus;
};
DemoView demoView(DeformableDemo demo);

/// The sand bed's depth and the radius of LittleDog's feet on it: its own 1 cm feet are smaller than the sand's grid
/// cells and sink through the bed.
inline constexpr f64 sand_depth = 0.12;
inline constexpr f64 sand_foot_radius = 0.03;
/// Half the spacing of the bed's points, which `drawContinuum` draws them with.
inline constexpr f32 sand_point_radius = 0.0075F;

/// The material of each kind's slot of a continuum (continuum.py `ELASTIC` ... `CLAY`), owned by `owner`, to draw its
/// points with once the physics has stepped it (`drawContinuum`). Building them needs a render device.
std::map<u32, world::Entity> paintContinuumKinds(world::World &world, world::Entity owner);

/// LittleDog standing at the origin on the `DeformableDemo::SandBed`, its spherical feet `sand_foot_radius`.
Result<std::unique_ptr<robotics::Quadruped>, std::string> spawnSandDog(world::World &world);

} // namespace vernon

#endif
