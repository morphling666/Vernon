#ifndef VERNON_EDITOR_INSPECTOR_H
#define VERNON_EDITOR_INSPECTOR_H

#include "arch/ui_system/ui.h"
#include "physics_engine/articulation.h"
#include "physics_engine/body_inertia.h"
#include "scene/render_components.h"
#include "scene/transform_hierarchy.h"
#include "world/access.h"
#include "world/name.h"

#include <Eigen/Core>

#include <string>

namespace vernon {

/// An entity's `ParentFromLocal` as the inspector edits it: rotation is roll, pitch and yaw in degrees about x, y and
/// z, applied in that order.
struct TransformFields {
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Vector3d rotation{Eigen::Vector3d::Zero()};
    Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
};

/// The fields of `entity`'s transform; none when it has none. An affine transform shows its nearest vector-scale
/// fields, and loses its shear when they are written back.
Option<TransformFields> transformFields(world::Access<world::Reads<const ParentFromLocal>> world, world::Entity entity);
/// Gives `entity` the transform of `fields`, in its parent's space, of the narrowest kind: rigid for unit scales and a
/// similarity for equal ones. A zero scale is an error that leaves the transform as it was.
Result<Unit, std::string> setTransformFields(world::World &world, world::Entity entity, const TransformFields &fields);

/// The inspector's message when the user edits an entity's transform.
struct TransformEdited {
    world::Entity entity;
    TransformFields fields;
};

using InspectorReads = world::Reads<const world::Name, const ParentFromLocal, const MeshRenderer, const MeshResource,
                                    const MaterialResource, const CameraLens, const Sunlight, const physics::Joint,
                                    const physics::BodyInertia, const physics::Articulation>;

/// Shows `entity`'s name and components, its transform as fields whose edits are `TransformEdited`.
void inspect(world::Access<InspectorReads> world, ui::Ui &ui, world::Entity entity);

} // namespace vernon

#endif
