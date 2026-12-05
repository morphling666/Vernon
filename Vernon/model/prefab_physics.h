#ifndef VERNON_PHYSICS_PREFAB_PHYSICS_H
#define VERNON_PHYSICS_PREFAB_PHYSICS_H

#include "model/model.h"
#include "world/world.h"

#include <string>

namespace vernon {
namespace physics {

/// Simulates `spawned` as `prefab`'s collisions, bodies and actuators say. Each collider shape becomes an entity at its
/// place, named as its collision when it is the collider's only shape and `<collision>_<index>` otherwise. A node's
/// body makes the node a free rigid body: it leaves its parent for world space at its world pose, which must be rigid,
/// and stays owned as it was. The bodies on a skeleton's bones become the links of one articulation, rooted at what the
/// skeleton is attached to, so a body's bone must hang from a root or from another body's bone; the joint entity moving
/// it gets its `Joint`, and an `Actuator` when one drives it, whose rotor inertia adds to the joint's armature. The
/// root takes the skeleton's `ArticulationConstraints` when it has any. A
/// density body's inertia fills the colliders at its place. A deformable's node gets its `Deformable` once its
/// material has the sections the mesh's kind needs and its derived data matches the mesh and embeds each renderer at
/// the node, and its `DeformableAttachments`. Nothing changes when this fails.
Result<Unit, std::string> spawnPhysics(world::World &world, const PrefabAsset &prefab, const SpawnedPrefab &spawned);

/// Places `prefab` with records of its own, owned by `parent` (unowned for none), and simulates it (`spawnPhysics`);
/// nothing is left in `world` when either fails.
Result<SpawnedPrefab, std::string> spawnSimulated(world::World &world, const PrefabAsset &prefab,
                                                  world::Entity parent = world::Entity{});

} // namespace physics
} // namespace vernon

#endif
