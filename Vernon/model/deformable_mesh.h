#ifndef VERNON_MODEL_DEFORMABLE_MESH_H
#define VERNON_MODEL_DEFORMABLE_MESH_H

#include "physics/physics_components.h"
#include "scene/render_components.h"
#include "scene/render_records.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <map>

namespace vernon {

/// Poses the entity's DeformedMesh renderer by the particles of the `physics::DeformableState` of `deformable`, as
/// `spawn` gives each renderer at a prefab's deformable node. The renderer's record holds the mesh at rest and how the
/// particles carry it, so a step changes only the entity's `Deformation`, which `DeformablePoses` writes.
struct DeformedBy {
    static constexpr world::RelationPolicy policy = world::RelationPolicy::Unlink;
    static constexpr bool acyclic = true;

    world::Entity deformable;

    world::Entity target() const { return deformable; }
};

/// Writes the particles of each `physics::DeformableState` that changed into the `Deformation` of each entity
/// `DeformedBy` it, in that entity's frame, and of each entity whose `DeformedBy` changed; and the points of each
/// drawn continuum's `ContinuumState` that changed into its own `Deformation`.
class DeformablePoses : public world::System<DeformablePoses,
                                             world::Reads<const physics::DeformableState, const physics::ContinuumState,
                                                          const DeformedBy, const WorldFromLocal>,
                                             world::Writes<Deformation>> {
public:
    explicit DeformablePoses(world::World &world);

    Result<Unit, std::string> run(Context &world, const world::Clock &clock);

private:
    world::ChangeCursor<physics::DeformableState> deformables_;
    world::ChangeCursor<DeformedBy> deformed_;
    world::ChangeCursor<physics::ContinuumState> continua_;
};

/// Draws `entity`'s continuum once the physics System has stepped it: spawns a ParticleMesh record, owned by the
/// entity, of an octahedron of `radius` per point, smooth as a sphere, whose faces are in the material slot of their
/// point's kind (continuum.py `ELASTIC` ... `CLAY`), and gives the entity a `MeshRenderer` of it, with `materials` by
/// slot, and the `Deformation` of its points now, which `DeformablePoses` keeps current.
Result<Mesh, std::string> drawContinuum(world::World &world, world::Entity entity, f32 radius,
                                        const std::map<u32, world::Entity> &materials = {});

} // namespace vernon

#endif
