#ifndef VERNON_RENDER_FRAME_VIEW_H
#define VERNON_RENDER_FRAME_VIEW_H

#include <Eigen/Core>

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

    Eigen::Matrix4f viewProjection() const { return projection * view; }
};

} // namespace vernon::render

#endif
