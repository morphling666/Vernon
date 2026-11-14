#ifndef VERNON_MODEL_DEFORMABLE_MESH_H
#define VERNON_MODEL_DEFORMABLE_MESH_H

#include "physics/physics_components.h"
#include "scene/render_components.h"
#include "scene/render_records.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

namespace vernon {

/// Draws `entity`'s deformable once the physics System has stepped it: spawns a DeformedMesh record of its asset's
/// render mesh, owned by the entity, and gives the entity a `MeshRenderer` of it, with `material` in slot 0 when
/// valid, and the `Deformation` of its particles now. The record holds the rest mesh and how the particles carry it,
/// so a step changes only the `Deformation`, which `DeformablePoses` writes.
Result<Mesh, std::string> drawDeformable(world::World &world, world::Entity entity, world::Entity material = {});

/// Writes each drawn deformable's `DeformableState` that changed into its `Deformation`: the particles in the entity's
/// frame.
class DeformablePoses
    : public world::System<DeformablePoses, world::Reads<const physics::DeformableState, const WorldFromLocal>,
                           world::Writes<Deformation>> {
public:
    explicit DeformablePoses(world::World &world);

    Result<Unit, std::string> run(Context &world, const world::Clock &clock);

private:
    world::ChangeCursor<physics::DeformableState> states_;
};

} // namespace vernon

#endif
