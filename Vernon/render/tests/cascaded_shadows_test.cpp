#include "render/frame/cascaded_shadows.h"
#include "render/frame/frame_view.h"
#include "utils/typed_transform.hpp"

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <gtest/gtest.h>

#include <cmath>

namespace vernon::render {
namespace {

constexpr f32 near_plane = 0.1F;
constexpr f32 far_plane = 500.0F;

/// A camera at `position` turned by `rotation` from looking down -z.
FrameView cameraView(const Eigen::Vector3d &position = Eigen::Vector3d::Zero(),
                     const Eigen::Quaternionf &rotation = Eigen::Quaternionf::Identity()) {
    FrameView view;
    view.position = position;
    view.view.topLeftCorner<3, 3>() = rotation.toRotationMatrix().transpose();
    view.projection = render::perspective(utils::radians(60.0F), 16.0F / 9.0F, near_plane, far_plane);
    return view;
}

Eigen::Vector3f sunDirection() { return Eigen::Vector3f(0.3F, 0.8F, 0.5F).normalized(); }

CascadedShadows fit(const FrameView &view = cameraView(), const FrameShadows &shadows = {}) {
    auto fitted = fitCascades(view, sunDirection(), ShadowSettings{}, shadows);
    EXPECT_TRUE(fitted) << fitted.unwrap_err();
    return fitted ? std::move(fitted).unwrap() : CascadedShadows{};
}

Eigen::Vector4f transform(const Eigen::Matrix4f &matrix, const Eigen::Vector3d &position) {
    return matrix * Eigen::Vector4f(static_cast<f32>(position.x()), static_cast<f32>(position.y()),
                                    static_cast<f32>(position.z()), 1.0F);
}

TEST(CascadedShadowsTest, AtlasPacksTwoTilesPerRow) {
    const ShadowAtlas one = ShadowAtlas::layout({1, 512});
    EXPECT_EQ(one.extent, (std::array<u32, 2>{512, 512}));
    const ShadowAtlas three = ShadowAtlas::layout({3, 512});
    EXPECT_EQ(three.extent, (std::array<u32, 2>{1024, 1024}));
    ASSERT_EQ(three.tiles.size(), 3U);
    EXPECT_EQ(three.tiles[1], (std::array<u32, 2>{512, 0}));
    EXPECT_EQ(three.tiles[2], (std::array<u32, 2>{0, 512}));
    EXPECT_EQ(ShadowAtlas::layout({0, 512}).extent, (std::array<u32, 2>{1, 1}));
}

TEST(CascadedShadowsTest, SplitsFollowThePracticalSchemeAndEndAtTheDistance) {
    const FrameShadows shadows;
    const CascadedShadows fitted = fit();
    ASSERT_EQ(fitted.cascades.size(), max_shadow_cascades);
    const f64 near = near_plane;
    const f64 distance = shadows.distance;
    for (usize index = 0; index + 1 < fitted.cascades.size(); ++index) {
        const f64 fraction = static_cast<f64>(index + 1) / max_shadow_cascades;
        const f64 expected = (shadows.split_lambda * near * std::pow(distance / near, fraction)) +
                             ((1.0 - shadows.split_lambda) * (near + ((distance - near) * fraction)));
        EXPECT_NEAR(fitted.cascades[index].split, expected, 1e-3 * expected) << index;
        EXPECT_LT(fitted.cascades[index].split, fitted.cascades[index + 1].split) << index;
        EXPECT_LT(fitted.cascades[index].texel_size, fitted.cascades[index + 1].texel_size) << index;
    }
    EXPECT_FLOAT_EQ(fitted.cascades.back().split, shadows.distance);
    EXPECT_NEAR(fitted.view_forward.dot(-Eigen::Vector3f::UnitZ()), 1.0F, 1e-5F);
}

TEST(CascadedShadowsTest, EachCascadeContainsItsSliceAndTheBlendBandBeforeIt) {
    const FrameShadows shadows;
    const FrameView view =
        cameraView(Eigen::Vector3d::Zero(), Eigen::Quaternionf(Eigen::AngleAxisf(0.4F, sunDirection())));
    const CascadedShadows fitted = fit(view);
    const Eigen::Matrix4d inverse = view.viewProjection().cast<f64>().inverse();
    const Eigen::Vector3d forward = fitted.view_forward.cast<f64>();
    const auto at_depth = [&](f64 x, f64 y, f64 depth) {
        const Eigen::Vector4d near = inverse * Eigen::Vector4d(x, y, -1.0, 1.0);
        const Eigen::Vector4d far = inverse * Eigen::Vector4d(x, y, 1.0, 1.0);
        const Eigen::Vector3d begin = near.head<3>() / near.w();
        const Eigen::Vector3d end = far.head<3>() / far.w();
        return Eigen::Vector3d(begin + ((end - begin) * ((depth - begin.dot(forward)) / (end - begin).dot(forward))));
    };
    f64 previous = 0.0;
    for (usize index = 0; index < fitted.cascades.size(); ++index) {
        const ShadowCascade &cascade = fitted.cascades[index];
        const f64 band =
            index == 0 ? 0.0 : (previous - (index == 1 ? 0.0 : fitted.cascades[index - 2].split)) * shadows.blend;
        const f64 begin = std::max<f64>(near_plane, previous - band);
        for (const f64 depth : {begin, static_cast<f64>(cascade.split)}) {
            for (const f64 x : {-1.0, 1.0}) {
                for (const f64 y : {-1.0, 1.0}) {
                    const Eigen::Vector4f clip = transform(cascade.caster, at_depth(x, y, depth));
                    EXPECT_LE(std::abs(clip.x()), 1.0F) << index;
                    EXPECT_LE(std::abs(clip.y()), 1.0F) << index;
                    EXPECT_GE(clip.z(), -1.0F) << index;
                    EXPECT_LE(clip.z(), 1.0F) << index;
                }
            }
        }
        previous = cascade.split;
    }
}

TEST(CascadedShadowsTest, CascadesKeepTheirSizeWhileTheCameraTurns) {
    const CascadedShadows ahead = fit();
    for (const f32 angle : {0.013F, 0.4F, 1.1F, 2.9F}) {
        const CascadedShadows turned = fit(
            cameraView(Eigen::Vector3d::Zero(),
                       Eigen::Quaternionf(Eigen::AngleAxisf(angle, Eigen::Vector3f(0.2F, 1.0F, 0.1F).normalized()))));
        ASSERT_EQ(ahead.cascades.size(), turned.cascades.size());
        for (usize index = 0; index < ahead.cascades.size(); ++index) {
            EXPECT_EQ(ahead.cascades[index].radius, turned.cascades[index].radius) << angle << " " << index;
        }
    }
}

/// The texel a world point falls on must move by whole texels only, so shadow edges do not swim.
TEST(CascadedShadowsTest, CameraMotionMovesWorldPointsByWholeTexels) {
    const Eigen::Vector3d point(3.25, -0.5, -7.75);
    const CascadedShadows before = fit();
    for (const Eigen::Vector3d &camera :
         {Eigen::Vector3d(0.013, 0.0, 0.0), Eigen::Vector3d(-0.37, 0.21, 0.05), Eigen::Vector3d(1.9, -0.4, -2.3)}) {
        const CascadedShadows after = fit(cameraView(camera));
        const Eigen::Vector4f old_texel = transform(before.cascades[0].receiver, point);
        const Eigen::Vector4f new_texel = transform(after.cascades[0].receiver, point - camera);
        for (int axis = 0; axis < 2; ++axis) {
            const f32 moved = new_texel[axis] - old_texel[axis];
            EXPECT_NEAR(moved, std::round(moved), 2e-3F) << axis;
        }
    }
}

TEST(CascadedShadowsTest, PlanetScaleCamerasKeepSubTexelPrecision) {
    const Eigen::Vector3d planet(6.4e6, -2.1e6, 1.3e6);
    const Eigen::Vector3d offset(3.25, -0.5, -7.75);
    const CascadedShadows fitted = fit(cameraView(planet));
    const ShadowCascade &cascade = fitted.cascades[0];
    const Eigen::Vector4f texel = transform(cascade.receiver, offset);
    // The same point computed in f64 from world coordinates. Light-space up runs toward the tile's first row.
    const Eigen::Vector3d local = planet + offset - cascade.center;
    const f64 half = cascade.resolution / 2.0;
    EXPECT_NEAR(texel.x(), cascade.tile[0] + half + (half * local.dot(fitted.basis.right) / cascade.radius), 1e-2);
    EXPECT_NEAR(texel.y(), cascade.tile[1] + half - (half * local.dot(fitted.basis.up) / cascade.radius), 1e-2);
}

/// Whether bounds lie in front of every plane of the volume, in f64.
bool castsInto(const CullVolume &volume, const ProxyBounds &bounds) {
    for (usize plane = 0; plane < volume.normals.size(); ++plane) {
        const Eigen::Vector3d normal = volume.normals[plane].cast<f64>();
        if (normal.dot(bounds.center - volume.origin) + normal.cwiseAbs().dot(bounds.extent.cast<f64>()) +
                volume.offsets[plane] <
            0.0) {
            return false;
        }
    }
    return true;
}

TEST(CascadedShadowsTest, CastersTowardTheLightExtendTheNearPlaneUpToTheCasterDistance) {
    FrameShadows shadows;
    shadows.caster_distance = 50.0F;
    CascadedShadows fitted = fit(cameraView(), shadows);
    const ShadowCascade original = fitted.cascades[0];
    const Eigen::Vector3d toward = fitted.basis.toward_light;
    const auto bounds = [&](f64 distance) {
        return ProxyBounds{original.center + (toward * distance), Eigen::Vector3f::Constant(0.5F)};
    };

    const ProxyBounds inside = bounds(0.0);
    EXPECT_TRUE(castsInto(fitted.casterVolume(original, 1), inside));
    fitted.includeCaster(0, inside);
    EXPECT_EQ(fitted.cascades[0].near, original.radius);

    const ProxyBounds above = bounds(original.radius + 20.0);
    EXPECT_TRUE(castsInto(fitted.casterVolume(original, 1), above));
    fitted.includeCaster(0, above);
    const f64 furthest = original.radius + 20.0 + toward.cwiseAbs().dot(Eigen::Vector3d::Constant(0.5));
    EXPECT_NEAR(fitted.cascades[0].near, furthest, 1e-9);
    const ShadowCascade &extended = fitted.cascades[0];
    EXPECT_NEAR(transform(extended.caster, original.center + (toward * extended.near)).z(), -1.0F, 1e-5F);
    EXPECT_NEAR(transform(extended.caster, original.center - (toward * extended.radius)).z(), 1.0F, 1e-5F);

    const ProxyBounds far_above = bounds(original.radius + 80.0);
    EXPECT_FALSE(castsInto(fitted.casterVolume(original, 1), far_above));
    const ProxyBounds straddling = bounds(original.radius + 50.25);
    EXPECT_TRUE(castsInto(fitted.casterVolume(original, 1), straddling));
    fitted.includeCaster(0, straddling);
    EXPECT_EQ(fitted.cascades[0].near, original.radius + 50.0);

    EXPECT_FALSE(castsInto(fitted.casterVolume(original, 1), bounds(-original.radius - 1.0)));
    const ProxyBounds beside{original.center + (fitted.basis.right * (original.radius + 1.0)),
                             Eigen::Vector3f::Constant(0.5F)};
    EXPECT_FALSE(castsInto(fitted.casterVolume(original, 1), beside));
}

TEST(CascadedShadowsTest, ZeroDistanceOrBeyondTheFarPlaneFitsAccordingly) {
    FrameShadows off;
    off.distance = 0.0F;
    EXPECT_TRUE(fit(cameraView(), off).cascades.empty());
    FrameShadows beyond;
    beyond.distance = far_plane * 2.0F;
    const CascadedShadows clamped = fit(cameraView(), beyond);
    ASSERT_FALSE(clamped.cascades.empty());
    // The far plane recovered from an f32 projection is only good to about 1e-4 of its distance.
    EXPECT_NEAR(clamped.cascades.back().split, far_plane, 1e-4F * far_plane);
}

TEST(CascadedShadowsTest, RejectsInvalidInput) {
    EXPECT_FALSE(fitCascades(cameraView(), sunDirection(), {max_shadow_cascades + 1, 512}, {}));
    EXPECT_FALSE(fitCascades(cameraView(), sunDirection(), {2, 0}, {}));
    EXPECT_FALSE(fitCascades(cameraView(), Eigen::Vector3f::Zero(), {}, {}));
    FrameView singular = cameraView();
    singular.projection = Eigen::Matrix4f::Zero();
    EXPECT_FALSE(fitCascades(singular, sunDirection(), {}, {}));
    singular = cameraView();
    singular.view = Eigen::Matrix4f::Zero();
    EXPECT_FALSE(fitCascades(singular, sunDirection(), {}, {}));
    for (FrameShadows shadows :
         {FrameShadows{-1.0F}, FrameShadows{100.0F, 1.5F}, FrameShadows{100.0F, 0.5F, -0.1F},
          FrameShadows{100.0F, 0.5F, 0.1F, NAN}, FrameShadows{100.0F, 0.5F, 0.1F, 1.0F, -1.0F}}) {
        EXPECT_FALSE(fitCascades(cameraView(), sunDirection(), {}, shadows));
    }
}

} // namespace
} // namespace vernon::render
