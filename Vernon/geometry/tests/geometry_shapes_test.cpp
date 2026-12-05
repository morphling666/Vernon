#include "geometry/algorithm/quick_hull.h"
#include "geometry/common/box.hpp"
#include "geometry/common/capsule.hpp"
#include "geometry/common/common.hpp"
#include "geometry/common/convex_hull.hpp"
#include "geometry/common/cylinder.hpp"
#include "geometry/common/sphere.hpp"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

static constexpr float k_tolerance = 1e-5f;

// --- Box ---
TEST(GeometryShapesTest, BoxContain) {
    const Box3f box(Eigen::Vector3f(2, 2, 2));
    EXPECT_TRUE(box.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(box.contain(Eigen::Vector3f(1, 0, 0)));
    EXPECT_FALSE(box.contain(Eigen::Vector3f(2, 0, 0)));
}

TEST(GeometryShapesTest, BoxVolumeSurfaceArea) {
    const Box3f box(Eigen::Vector3f(2, 4, 6));
    EXPECT_FLOAT_EQ(box.volume(), 48.f);
    // S = 2 * (l1*l2 + l1*l3 + l2*l3) = 2*(8+12+24)=88
    EXPECT_NEAR(box.surfaceArea(), 88.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointOnSurfaceOutside) {
    const Box3f box(Eigen::Vector3f(2, 2, 2));
    const auto op = box.closestPointOnSurface(Eigen::Vector3f(5, 0.5f, 0));
    EXPECT_LT((op.point - Eigen::Vector3f(1, 0.5f, 0)).norm(), k_tolerance);
    EXPECT_LT((op.direction - Eigen::Vector3f(1, 0, 0)).norm(), k_tolerance);

    const auto corner = box.closestPointOnSurface(Eigen::Vector3f(3, 3, 0.5f));
    EXPECT_LT((corner.point - Eigen::Vector3f(1, 1, 0.5f)).norm(), k_tolerance);
    EXPECT_LT((corner.direction - Eigen::Vector3f(1, 1, 0).normalized()).norm(), k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointOnSurfaceFromInsideIsTheNearestFace) {
    const Box3f box(Eigen::Vector3f(2, 4, 6));
    const auto op = box.closestPointOnSurface(Eigen::Vector3f(0.2f, 1.5f, -1));
    EXPECT_LT((op.point - Eigen::Vector3f(0.2f, 2, -1)).norm(), k_tolerance);
    EXPECT_LT((op.direction - Eigen::Vector3f(0, 1, 0)).norm(), k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointInVolumeOutside) {
    const Box3f box(Eigen::Vector3f(2, 2, 2));
    const auto op = box.closestPointInVolume(Eigen::Vector3f(5, 0, 0));
    EXPECT_TRUE(box.contain(op.point));
    EXPECT_NEAR(op.point(0), 1.f, k_tolerance);
    EXPECT_LT((op.direction - Eigen::Vector3f(1, 0, 0)).norm(), k_tolerance);
}

TEST(GeometryShapesTest, BoxSupportIsTheCornerNamedByTheDirectionSigns) {
    const Box3f box(Eigen::Vector3f(2, 4, 6));
    const SupportPoint<float, 3> support = box.support(Eigen::Vector3f(1, -1, 1));
    ASSERT_TRUE(support.vertex);
    EXPECT_EQ(*support.vertex, 0b101U);
    EXPECT_EQ(support.pos, Eigen::Vector3f(1, -2, 3));
    EXPECT_EQ(box.corner(*support.vertex), support.pos);
}

TEST(GeometryShapesTest, BoxFeatureIsTheSmallestOneHoldingTheCorners) {
    const Box3f box(Eigen::Vector3f(2, 2, 2));
    EXPECT_EQ(*box.feature({0b011U, 0, 0}, 1), (Feature{FeatureKind::Vertex, 0b011U}));
    // corners 0b001 and 0b011 differ on axis 1: the edge along y with x = +, z = -, packed bits 0b01
    EXPECT_EQ(*box.feature({0b001U, 0b011U, 0}, 2), (Feature{FeatureKind::Edge, (1U << 2) | 0b01U}));
    // diagonal corners of the z = + face
    EXPECT_EQ(*box.feature({0b100U, 0b111U, 0}, 2), (Feature{FeatureKind::Face, (2U * 2) + 1}));
    EXPECT_EQ(*box.feature({0b000U, 0b010U, 0b011U}, 3), (Feature{FeatureKind::Face, 2U * 2}));
    EXPECT_FALSE(box.feature({0b000U, 0b111U, 0}, 2));
}

TEST(GeometryShapesTest, BoxSupportingFaceIsTheFaceMostAlongTheDirection) {
    const Box3f box(Eigen::Vector3f(2, 4, 6));
    const SupportingFace<float> face = box.supportingFace(Eigen::Vector3f(0.1f, -1, 0.2f));
    ASSERT_EQ(face.vertices.size(), 4U);
    ASSERT_TRUE(face.feature);
    EXPECT_EQ(*face.feature, (Feature{FeatureKind::Face, 2U * 1}));
    for (const Eigen::Vector3f &vertex : face.vertices) {
        EXPECT_FLOAT_EQ(vertex.y(), -2);
    }
    // counter-clockwise seen from outside, so the polygon's normal is the face's outward normal
    const Eigen::Vector3f normal = (face.vertices[1] - face.vertices[0]).cross(face.vertices[2] - face.vertices[0]);
    EXPECT_LT((normal.normalized() - Eigen::Vector3f(0, -1, 0)).norm(), k_tolerance);
    for (std::size_t i = 0; i < face.vertices.size(); ++i) {
        ASSERT_TRUE(face.vertex_features[i]);
        EXPECT_EQ(box.corner(face.vertex_features[i]->id), face.vertices[i]);
        ASSERT_TRUE(face.edge_features[i]);
        EXPECT_EQ(face.edge_features[i]->kind, FeatureKind::Edge);
    }
}

TEST(GeometryShapesTest, ShapeBoundsEncloseTheShape) {
    const Box3f box(Eigen::Vector3f(1, 2, 3));
    for (u32 corner = 0; corner < 8; ++corner) {
        EXPECT_TRUE(box.aabb().inBound(box.corner(corner), 1e-5F));
        EXPECT_TRUE(box.sphereBound().inBound(box.corner(corner), 1e-5F));
    }
    const Capsule3f capsule(2, 1);
    EXPECT_EQ(capsule.aabb().minVertex(), Eigen::Vector3f(-1, -1, -2));
    EXPECT_EQ(capsule.aabb().maxVertex(), Eigen::Vector3f(1, 1, 2));
    EXPECT_FLOAT_EQ(capsule.sphereBound().radius(), 2);
    EXPECT_EQ(Sphere3f(2).aabb().maxVertex(), Eigen::Vector3f(2, 2, 2));
    const Cylinderf cylinder(2, 1);
    EXPECT_EQ(cylinder.aabb().maxVertex(), Eigen::Vector3f(1, 1, 1));
    EXPECT_FLOAT_EQ(cylinder.sphereBound().radius(), std::sqrt(2.0F));
}

// --- Sphere ---
TEST(GeometryShapesTest, SphereContain) {
    const Sphere3f s(2.f);
    EXPECT_TRUE(s.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(s.contain(Eigen::Vector3f(2, 0, 0)));
    EXPECT_FALSE(s.contain(Eigen::Vector3f(3, 0, 0)));
}

TEST(GeometryShapesTest, SphereSignedDistance) {
    const Sphere3f s(1.f);
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(0, 0, 0)), -1.f, k_tolerance);
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(2, 0, 0)), 1.f, k_tolerance);
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(1, 0, 0)), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereClosestPointOnSurface) {
    const Sphere3f s(2.f);
    const auto op = s.closestPointOnSurface(Eigen::Vector3f(4, 0, 0));
    EXPECT_NEAR(op.point(0), 2.f, k_tolerance);
    EXPECT_NEAR(op.direction(0), 1.f, k_tolerance);

    const auto center = Sphere3f(1.f).closestPointOnSurface(Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR(center.point.norm(), 1.f, k_tolerance);
    EXPECT_NEAR(center.direction.norm(), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereClosestPointInVolumeInside) {
    const auto op = Sphere3f(2.f).closestPointInVolume(Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR(op.point.norm(), 0.f, k_tolerance);
    EXPECT_NEAR(op.direction.norm(), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereContainIsExactAtTheRadius) {
    EXPECT_FALSE(Sphere3f(1.f).contain(Eigen::Vector3f(1.f + 1e-5f, 0.f, 0.f), 0.f));
}

// ND formulas: S_n = 2*pi^(n/2)/gamma(n/2)*r^(n-1), V_n = pi^(n/2)/gamma(n/2+1)*r^n
TEST(GeometryShapesTest, Sphere3SurfaceAreaAndVolume) {
    const float pi = static_cast<float>(EIGEN_PI);
    const Sphere3f s(2.f);
    EXPECT_NEAR(s.surfaceArea(), 4.f * pi * 4.f, k_tolerance);
    EXPECT_NEAR(s.volume(), (4.f / 3.f) * pi * 8.f, k_tolerance);
}

TEST(GeometryShapesTest, Sphere2SurfaceAreaAndVolume) {
    const float pi = static_cast<float>(EIGEN_PI);
    const Sphere2f s(3.f);
    EXPECT_NEAR(s.surfaceArea(), 2.f * pi * 3.f, k_tolerance);
    EXPECT_NEAR(s.volume(), pi * 9.f, k_tolerance);
}

// --- Capsule: length 2 along local z, centered ---
TEST(GeometryShapesTest, CapsuleContain) {
    const Capsule3f cap(2, 0.5f);
    EXPECT_TRUE(cap.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(cap.contain(Eigen::Vector3f(0.5f, 0, 0)));
    EXPECT_TRUE(cap.contain(Eigen::Vector3f(0, 0, 1.5f)));
    EXPECT_FALSE(cap.contain(Eigen::Vector3f(2, 0, 0)));
    EXPECT_FALSE(cap.contain(Eigen::Vector3f(1, 0, 1)));
}

TEST(GeometryShapesTest, CapsuleSignedDistance) {
    const Capsule3f cap(2, 1.f);
    EXPECT_NEAR(cap.signedDistance(Eigen::Vector3f(2, 0, 0.5f)), 1.f, k_tolerance);
    EXPECT_NEAR(cap.signedDistance(Eigen::Vector3f(0, 0, 4)), 2.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsuleClosestPointOnSurface) {
    const Capsule3f cap(2, 1.f);
    const auto op = cap.closestPointOnSurface(Eigen::Vector3f(0, 3, 0.5f));
    EXPECT_LT((op.point - Eigen::Vector3f(0, 1, 0.5f)).norm(), k_tolerance);
    EXPECT_LT((op.direction - Eigen::Vector3f(0, 1, 0)).norm(), k_tolerance);
}

TEST(GeometryShapesTest, CapsuleAccessors) {
    const Capsule3f cap(2, 1.f);
    EXPECT_NEAR(cap.radius(), 1.f, k_tolerance);
    EXPECT_NEAR(cap.length(), 2.f, k_tolerance);
    EXPECT_EQ(cap.startPoint(), Eigen::Vector3f(0, 0, -1));
    EXPECT_EQ(cap.endPoint(), Eigen::Vector3f(0, 0, 1));
}

TEST(GeometryShapesTest, CapsuleClosestPointInVolumeOfAnInsidePointIsItself) {
    const Capsule3f cap(2, 1.f);
    const Eigen::Vector3f inside(0.5f, 0, 0.3f);
    const auto op = cap.closestPointInVolume(inside);
    EXPECT_NEAR((op.point - inside).norm(), 0.f, k_tolerance);
    EXPECT_NEAR(op.direction.norm(), 0.f, k_tolerance);
}

// --- Cylinder: length 2 along local z, centered ---
TEST(GeometryShapesTest, CylinderContain) {
    const Cylinderf cyl(2.f, 1.f);
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(0.5f, 0, 0.9f)));
    EXPECT_FALSE(cyl.contain(Eigen::Vector3f(2, 0, 0)));
    EXPECT_FALSE(cyl.contain(Eigen::Vector3f(0, 0, 1.5f)));
    EXPECT_FALSE(cyl.contain(Eigen::Vector3f(0.9f, 0, 1.1f)));
}

TEST(GeometryShapesTest, CylinderSignedDistanceIsExact) {
    const Cylinderf cyl(2.f, 1.f);
    EXPECT_NEAR(cyl.signedDistance(Eigen::Vector3f(3, 0, 0)), 2.f, k_tolerance);
    EXPECT_NEAR(cyl.signedDistance(Eigen::Vector3f(0, 0, 3)), 2.f, k_tolerance);
    EXPECT_NEAR(cyl.signedDistance(Eigen::Vector3f(4, 0, 5)), 5.f, k_tolerance);
    EXPECT_NEAR(cyl.signedDistance(Eigen::Vector3f(0.2f, 0, 0.5f)), -0.5f, k_tolerance);
}

TEST(GeometryShapesTest, CylinderClosestPoints) {
    const Cylinderf cyl(2.f, 1.f);
    const auto side = cyl.closestPointOnSurface(Eigen::Vector3f(0, 3, 0.5f));
    EXPECT_LT((side.point - Eigen::Vector3f(0, 1, 0.5f)).norm(), k_tolerance);
    const auto rim = cyl.closestPointOnSurface(Eigen::Vector3f(3, 0, 3));
    EXPECT_LT((rim.point - Eigen::Vector3f(1, 0, 1)).norm(), k_tolerance);
    const auto inside = cyl.closestPointOnSurface(Eigen::Vector3f(0.1f, 0, 0.8f));
    EXPECT_LT((inside.point - Eigen::Vector3f(0.1f, 0, 1)).norm(), k_tolerance);
    EXPECT_LT((inside.direction - Eigen::Vector3f(0, 0, 1)).norm(), k_tolerance);

    const auto clamped = cyl.closestPointInVolume(Eigen::Vector3f(3, 0, 3));
    EXPECT_TRUE(cyl.contain(clamped.point, k_tolerance));
    EXPECT_LT((clamped.point - Eigen::Vector3f(1, 0, 1)).norm(), k_tolerance);
}

TEST(GeometryShapesTest, CylinderSupportingFaceIsACapOrASideLine) {
    const Cylinderf cyl(2.f, 1.f);
    const SupportingFace<float> cap = cyl.supportingFace(Eigen::Vector3f(0, 0, -1));
    EXPECT_GE(cap.vertices.size(), 3U);
    for (const Eigen::Vector3f &vertex : cap.vertices) {
        EXPECT_FLOAT_EQ(vertex.z(), -1);
        EXPECT_NEAR(vertex.head<2>().norm(), 1, k_tolerance);
    }
    const SupportingFace<float> side = cyl.supportingFace(Eigen::Vector3f(1, 0, 0));
    ASSERT_EQ(side.vertices.size(), 2U);
    EXPECT_LT((side.vertices[0] - Eigen::Vector3f(1, 0, side.vertices[0].z())).norm(), k_tolerance);
    EXPECT_FLOAT_EQ(std::abs(side.vertices[0].z() - side.vertices[1].z()), 2);
}

// --- Convex hull ---
TEST(GeometryShapesTest, HullOfACubeMatchesTheBox) {
    std::vector<Eigen::Vector3d> corners;
    for (u32 corner = 0; corner < 8; ++corner) {
        corners.emplace_back((corner & 1) != 0 ? 1.0 : -1.0, (corner & 2) != 0 ? 2.0 : -2.0,
                             (corner & 4) != 0 ? 3.0 : -3.0);
    }
    const ConvexHullf hull(QuickHull(corners).generate());
    ASSERT_TRUE(hull.validate().is_ok());
    const Box3f box(Eigen::Vector3f(2, 4, 6));
    EXPECT_NEAR(hull.volume(), box.volume(), 1e-4F);
    EXPECT_EQ(hull.aabb().maxVertex(), Eigen::Vector3f(1, 2, 3));
    for (const Eigen::Vector3f &dir : {Eigen::Vector3f(1, -1, 1), Eigen::Vector3f(-0.3f, 0.2f, -1)}) {
        EXPECT_EQ(hull.support(dir).pos, box.support(dir).pos);
        const SupportingFace<float> face = hull.supportingFace(dir);
        EXPECT_EQ(face.vertices.size(), 4U);
        ASSERT_TRUE(face.feature);
        EXPECT_EQ(face.feature->kind, FeatureKind::Face);
    }
}
