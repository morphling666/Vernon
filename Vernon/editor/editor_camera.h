#ifndef VERNON_EDITOR_EDITOR_CAMERA_H
#define VERNON_EDITOR_EDITOR_CAMERA_H

#include "scene/frame_inputs.h"
#include "scene/render_components.h"
#include "world/trait.h"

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

/// A camera the editor flies: a `Camera` with a `CameraRig`, placed in world space by a rigid `ParentFromLocal`.
class EditorCamera : public world::Trait<EditorCamera, world::Reads<CameraRig, const ParentFromLocal>, Camera> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access);

    /// A camera named `name` at `eye` looking at `focus` with `up` toward the image's top row, taking `lens`.
    static Result<EditorCamera, std::string> spawn(world::World &world, std::string name, const Eigen::Vector3d &eye,
                                                   const Eigen::Vector3d &focus, const Eigen::Vector3d &up,
                                                   CameraLens lens = {});

    const CameraRig &rig() const { return get<CameraRig>(); }

    /// Puts the camera at `eye` looking at `focus` with the rig's up toward the image's top row; an error when `eye` is
    /// `focus` or the up lies along the view.
    Result<Unit, std::string> look(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus) const;
    /// Moves the camera, and its focus, by `offset` along its own axes.
    void fly(const Eigen::Vector3d &offset) const;
    /// Moves the camera, and its focus, by `offset` in world space.
    void shift(const Eigen::Vector3d &offset) const;
    /// Turns the camera about its eye as an arcball dragged from pixel `from` to `to` of an image of `extent` pixels.
    void turn(const Eigen::Vector2d &from, const Eigen::Vector2d &to, const std::array<f64, 2> &extent) const;
    /// Turns the camera about its focus as an arcball dragged from pixel `from` to `to` of an image of `extent` pixels.
    void orbit(const Eigen::Vector2d &from, const Eigen::Vector2d &to, const std::array<f64, 2> &extent) const;
    /// Turns the camera `angle` radians about the line through its focus along the rig's up, counterclockwise seen
    /// from above.
    void circle(f64 angle) const;
    /// Moves the camera `distance` toward its focus; a move onto or past the focus is ignored.
    void dolly(f64 distance) const;

private:
    const utils::RigidTransform<f64, 3> &pose() const;
    void place(const utils::Rotation<f64, 3> &rotation, const Eigen::Vector3d &eye) const;
};

} // namespace vernon

#endif
