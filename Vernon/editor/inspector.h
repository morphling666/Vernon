#ifndef VERNON_EDITOR_INSPECTOR_H
#define VERNON_EDITOR_INSPECTOR_H

#include "arch/ui_system/gui.h"
#include "arch/ui_system/number.h"
#include "world/world.h"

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
Option<TransformFields> transformFields(const world::World &world, world::Entity entity);
/// Gives `entity` the transform of `fields`, in its parent's space, of the narrowest kind: rigid for unit scales and a
/// similarity for equal ones. A zero scale is an error that leaves the transform as it was.
Result<Unit, std::string> setTransformFields(world::World &world, world::Entity entity, const TransformFields &fields);

/// Shows an entity's name and components, and edits its transform.
class EntityInspector {
public:
    /// Replaces `parent`'s children with `entity`'s fields in `world`, which must outlive them.
    void show(world::World &world, world::Entity entity, GUI &gui, UIElement *parent);
    /// Shows the inspected entity's transform as it is now; call once per frame.
    void refresh();

private:
    void writeTransform();

    world::World *world_{nullptr};
    world::Entity entity_;
    // Null while the inspected entity has no transform.
    InputFloat<3> *translation_{nullptr};
    InputFloat<3> *rotation_{nullptr};
    InputFloat<3> *scale_{nullptr};
};

} // namespace vernon

#endif
