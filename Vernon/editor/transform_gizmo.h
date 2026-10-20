#ifndef VERNON_EDITOR_TRANSFORM_GIZMO_H
#define VERNON_EDITOR_TRANSFORM_GIZMO_H

#include "render/camera.h"
#include "scene/object.h"
#include "utils/types.h"

#include <Eigen/Geometry>

#include <vector>

namespace vernon {

enum class GizmoOperation : u8 { Translate, Rotate, Scale };

/// Applies the rigid world-space `motion` to every one of `objects` that does not descend from another of them; their
/// descendants follow.
void moveObjects(const std::vector<Object *> &objects, const Eigen::Isometry3f &motion);
/// Multiplies the local scale of every one of `objects` that does not descend from another of them by `factors`;
/// their descendants follow.
void scaleObjects(const std::vector<Object *> &objects, const Eigen::Vector3f &factors);

/// Handles that translate and rotate the selection in world axes, or scale it along its own axes, pivoted at the last
/// selected object.
class TransformGizmo {
public:
    GizmoOperation operation() const { return operation_; }
    void setOperation(GizmoOperation operation) { operation_ = operation; }

    /// Draws the handles into the current ImGui window over `rect`, the screen rectangle showing `camera`'s view, and
    /// applies their drag to `selection`. Call once per ImGui frame, after the view's image is drawn.
    void manipulate(Camera &camera, const std::vector<Object *> &selection, const Eigen::AlignedBox2f &rect) const;
    /// Whether the mouse was over a handle in the last frame or is dragging one: the view must then leave the mouse
    /// to the gizmo.
    static bool holdsMouse();

private:
    GizmoOperation operation_{GizmoOperation::Translate};
};

} // namespace vernon

#endif
