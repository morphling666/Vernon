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
    /// The normalized device offset of every sample the camera's passes rasterize, which temporal antialiasing moves
    /// from frame to frame (design.md, "Temporal antialiasing"). `projection` stays unjittered, so culling and the
    /// shadow cascades do not shift with it.
    Eigen::Vector2f jitter{Eigen::Vector2f::Zero()};
    /// Mip levels added to the level every material texture samples; temporal antialiasing sets it below zero to
    /// win back the detail its resolve blurs (design.md, "Temporal antialiasing").
    f32 texture_bias{0.0F};
    /// The scene clock the frame shows, which materials' stage functions animate by (design.md, "Material vertex
    /// functions").
    f64 seconds{0.0};

    Eigen::Matrix4f viewProjection() const { return projection * view; }

    Eigen::Matrix4f jitteredProjection() const {
        Eigen::Matrix4f offset = Eigen::Matrix4f::Identity();
        offset(0, 3) = jitter.x();
        offset(1, 3) = jitter.y();
        return offset * projection;
    }

    Eigen::Matrix4f jitteredViewProjection() const { return jitteredProjection() * view; }

    /// Maps (NDC x, NDC y, stored depth, 1) of the jittered passes to camera-relative world meters; stored depth is NDC
    /// z.
    Eigen::Matrix4f screenToWorld() const {
        return (jitteredProjection().cast<f64>() * view.cast<f64>()).inverse().cast<f32>();
    }
};

/// The unjittered camera of the frame before, which the frame measures motion from.
struct PreviousFrameView {
    Eigen::Matrix4f view_projection{Eigen::Matrix4f::Identity()};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
};

/// The projection of a camera looking down its -z with `vertical_fov` radians between `z_near` and `z_far`, for an
/// image `aspect` times as wide as it is high. View depth maps to normalized device depth 0 at the near plane and 1 at
/// the far one, the depth range VernonDSL clips to on every backend.
inline Eigen::Matrix4f perspective(f32 vertical_fov, f32 aspect, f32 z_near, f32 z_far) {
    const f32 focal = 1.0F / std::tan(0.5F * vertical_fov);
    Eigen::Matrix4f projection = Eigen::Matrix4f::Zero();
    projection(0, 0) = focal / aspect;
    projection(1, 1) = focal;
    projection(2, 2) = -z_far / (z_far - z_near);
    projection(2, 3) = -z_far * z_near / (z_far - z_near);
    projection(3, 2) = -1.0F;
    return projection;
}

} // namespace vernon::render

#endif
