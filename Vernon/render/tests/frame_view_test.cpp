#include "render/frame/frame_view.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <cmath>

namespace vernon::render {
namespace {

// NOLINTBEGIN(readability-magic-numbers)

/// `view_point`, in the camera's space, in normalized device coordinates.
Eigen::Vector3f ndc(const Eigen::Matrix4f &projection, const Eigen::Vector3f &view_point) {
    const Eigen::Vector4f clip = projection * view_point.homogeneous();
    return clip.head<3>() / clip.w();
}

TEST(FrameViewTest, PerspectiveMapsTheFrustumOntoTheClipCube) {
    constexpr f32 fov = 1.1F;
    constexpr f32 aspect = 1.6F;
    constexpr f32 z_near = 0.5F;
    constexpr f32 z_far = 80.0F;
    const Eigen::Matrix4f projection = perspective(fov, aspect, z_near, z_far);
    const f32 slope = std::tan(0.5F * fov);
    for (const f32 depth : {z_near, 3.0F, z_far}) {
        // The frustum's top and right edges at `depth` in front of the camera, which looks down its -z.
        const Eigen::Vector3f top = ndc(projection, {0.0F, slope * depth, -depth});
        const Eigen::Vector3f right = ndc(projection, {aspect * slope * depth, 0.0F, -depth});
        EXPECT_NEAR(top.y(), 1.0F, 1e-5F) << depth;
        EXPECT_NEAR(top.x(), 0.0F, 1e-6F) << depth;
        EXPECT_NEAR(right.x(), 1.0F, 1e-5F) << depth;
        EXPECT_NEAR(right.y(), 0.0F, 1e-6F) << depth;
    }
    const auto depthOf = [&](f32 depth) { return ndc(projection, -depth * Eigen::Vector3f::UnitZ()).z(); };
    EXPECT_NEAR(depthOf(z_near), -1.0F, 1e-5F);
    EXPECT_NEAR(depthOf(z_far), 1.0F, 1e-4F);
    EXPECT_LT(depthOf(3.0F), depthOf(4.0F));
}

// NOLINTEND(readability-magic-numbers)

} // namespace
} // namespace vernon::render
