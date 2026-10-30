#ifndef VERNON_RENDER_FRAME_VIEW_H
#define VERNON_RENDER_FRAME_VIEW_H

#include "utils/types.h"

#include <Eigen/Core>

#include <cmath>

namespace vernon::render {

/// The camera of one frame. Matrices map camera-relative positions (camera at the origin), so planet-scale camera
/// positions never enter f32 matrices.
struct FrameView {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    /// Camera-relative world space to view space: the camera's rotation only.
    Eigen::Matrix4f view{Eigen::Matrix4f::Identity()};
    /// Kept apart from `view` so that anything derived from the projection alone, like cascade sizes, cannot pick up
    /// rounding from the rotation.
    Eigen::Matrix4f projection{Eigen::Matrix4f::Identity()};
    /// The scene clock the frame shows, which materials' stage functions animate by (design.md, "Material vertex
    /// functions").
    f64 seconds{0.0};

    Eigen::Matrix4f viewProjection() const { return projection * view; }
};

/// The OpenGL-convention projection of a camera looking down its -z with `vertical_fov` radians between `z_near` and
/// `z_far`, for an image `aspect` times as wide as it is high: view depth maps to clip depth -1 at the near plane and
/// +1 at the far one.
inline Eigen::Matrix4f perspective(f32 vertical_fov, f32 aspect, f32 z_near, f32 z_far) {
    const f32 focal = 1.0F / std::tan(0.5F * vertical_fov);
    Eigen::Matrix4f projection = Eigen::Matrix4f::Zero();
    projection(0, 0) = focal / aspect;
    projection(1, 1) = focal;
    projection(2, 2) = -(z_near + z_far) / (z_far - z_near);
    projection(2, 3) = -2.0F * z_far * z_near / (z_far - z_near);
    projection(3, 2) = -1.0F;
    return projection;
}

} // namespace vernon::render

#endif
