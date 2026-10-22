#ifndef VERNON_EDITOR_EDITOR_CAMERA_H
#define VERNON_EDITOR_EDITOR_CAMERA_H

#include "scene/render_components.h"
#include "world/world.h"

#include <Eigen/Core>

#include <array>
#include <string>

namespace vernon {

/// How the editor flies a camera: about a focus `focus_distance` meters ahead of it, with its image rows kept level,
/// perpendicular to `up`.
struct CameraRig {
    f64 focus_distance{1.0};
    Eigen::Vector3d up{Eigen::Vector3d::UnitZ()};
};

/// A world-space camera named `name` at `eye` looking at `focus` with `up` toward the image's top row, taking `lens`.
Result<world::Entity, std::string> spawnEditorCamera(world::World &world, std::string name, const Eigen::Vector3d &eye,
                                                     const Eigen::Vector3d &focus, const Eigen::Vector3d &up,
                                                     CameraLens lens = {});

/// Moves the camera, and its focus, by `offset` along its own axes.
void flyCamera(world::World &world, world::Entity camera, const Eigen::Vector3d &offset);
/// Turns the camera about its eye as an arcball dragged from pixel `from` to `to` of an image of `extent` pixels.
void turnCamera(world::World &world, world::Entity camera, const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                const std::array<f64, 2> &extent);
/// Turns the camera about its focus as an arcball dragged from pixel `from` to `to` of an image of `extent` pixels.
void orbitCamera(world::World &world, world::Entity camera, const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                 const std::array<f64, 2> &extent);
/// Moves the camera `distance` toward its focus; a move onto or past the focus is ignored.
void dollyCamera(world::World &world, world::Entity camera, f64 distance);

} // namespace vernon

#endif
