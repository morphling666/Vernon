#ifndef VERNON_EDITOR_TRANSFORM_GIZMO_H
#define VERNON_EDITOR_TRANSFORM_GIZMO_H

#include "render/frame/frame_view.h"
#include "scene/transform_hierarchy.h"
#include "utils/types.h"
#include "world/world.h"

#include <Eigen/Geometry>

#include <vector>

namespace vernon {

enum class GizmoOperation : u8 { Translate, Rotate, Scale };

/// Applies the rigid world-space `motion` to every placed one of `entities` that is not placed in another of them; the
/// entities placed in them follow.
void moveEntities(world::World &world, const std::vector<world::Entity> &entities,
                  const utils::RigidTransform<f64, 3> &motion);
/// Multiplies the local scale of every placed one of `entities` that is not placed in another of them by `factors`,
/// which must be positive; the entities placed in them follow.
void scaleEntities(world::World &world, const std::vector<world::Entity> &entities, const Eigen::Vector3d &factors);

/// Handles that translate and rotate the selection in world axes, or scale it along its own axes, pivoted at the last
/// selected entity.
class TransformGizmo {
public:
    GizmoOperation operation() const { return operation_; }
    void setOperation(GizmoOperation operation) { operation_ = operation; }

    /// Draws the handles into the current ImGui window over `rect`, the screen rectangle showing `view`, and applies
    /// their drag to the placed entities of `selection`. Call once per ImGui frame, after the view's image is drawn.
    void manipulate(world::World &world, const render::FrameView &view, const std::vector<world::Entity> &selection,
                    const Eigen::AlignedBox2f &rect) const;
    /// Whether the mouse was over a handle in the last frame or is dragging one: the view must then leave the mouse
    /// to the gizmo.
    static bool holdsMouse();

private:
    GizmoOperation operation_{GizmoOperation::Translate};
};

} // namespace vernon

#endif
