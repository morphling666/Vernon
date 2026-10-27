#ifndef VERNON_EDITOR_TRANSFORM_GIZMO_H
#define VERNON_EDITOR_TRANSFORM_GIZMO_H

#include "geometry/common/bound.hpp"
#include "render/frame/frame_view.h"
#include "scene/transform_hierarchy.h"
#include "utils/types.h"
#include "world/world.h"

#include <Eigen/Geometry>

#include <variant>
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

/// A frame's drag of the gizmo's handles: a rigid world-space motion, or factors of local scale.
struct GizmoDrag {
    std::variant<utils::RigidTransform<f64, 3>, Eigen::Vector3d> change;
};

/// Moves or scales `entities` by `drag`, as `moveEntities` or `scaleEntities`.
void dragEntities(world::World &world, const std::vector<world::Entity> &entities, const GizmoDrag &drag);

/// Draws handles at `world_from_pivot` into the current ImGui window over `rect`, the screen rectangle showing `view`:
/// they translate and rotate in world axes, or scale along the pivot's own axes. Returns their drag this frame. Call
/// once per ImGui frame, after the view's image is drawn.
Option<GizmoDrag> manipulateGizmo(GizmoOperation operation, const SpaceTransform &world_from_pivot,
                                  const render::FrameView &view, const geometry::AxisAlignedBound2f &rect);
/// Whether the mouse was over a handle in the last frame or is dragging one: the view must then leave the mouse to the
/// gizmo.
bool gizmoHoldsMouse();

} // namespace vernon

#endif
