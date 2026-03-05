#include "geometry/common/box.hpp"
#include "geometry/common/capsule.hpp"
#include "geometry/common/common.hpp"
#include "geometry/common/cylinder.hpp"
#include "geometry/common/sphere.hpp"
#include <gtest/gtest.h>

using namespace vernon::geometry;

static constexpr float k_tolerance = 1e-5f;

// --- Box ---
TEST(GeometryShapesTest, BoxContain) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    EXPECT_TRUE(box.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(box.contain(Eigen::Vector3f(1, 0, 0)));
    EXPECT_FALSE(box.contain(Eigen::Vector3f(2, 0, 0)));
}

TEST(GeometryShapesTest, BoxVolumeSurfaceArea) {
    Box3f box(Eigen::Vector3f(2, 4, 6), Eigen::Vector3f(0, 0, 0));
    EXPECT_FLOAT_EQ(box.volume(), 48.f);
    float sa = box.surfaceArea();
    // S = 2 * (l1*l2 + l1*l3 + l2*l3) = 2*(8+12+24)=88
    EXPECT_NEAR(sa, 88.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointOnSurfaceOutside) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    auto cp = box.closestPointOnSurface(Eigen::Vector3f(5, 0, 0));
    EXPECT_NEAR(cp.point(0), 1.f, k_tolerance);
    EXPECT_NEAR(cp.point(1), 0.f, k_tolerance);
    EXPECT_NEAR(cp.point(2), 0.f, k_tolerance);
    EXPECT_NEAR(cp.direction(0), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointInVolumeOutside) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    auto cp = box.closestPointInVolume(Eigen::Vector3f(5, 0, 0));
    EXPECT_TRUE(box.contain(cp.point));
    EXPECT_NEAR(cp.point(0), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointInVolumeCenter) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f center(0, 0, 0);
    auto cp = box.closestPointInVolume(center);
    EXPECT_NEAR((cp.point - center).norm(), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxGetSupportVertex) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    auto sv = box.getSupportVertex(Eigen::Vector3f(1, 0, 0));
    // Support in direction (1,0,0) is a corner with x=1, y,z in {-1,1}
    EXPECT_NEAR(sv.pos(0), 1.0, 1e-9);
    EXPECT_TRUE(std::abs(sv.pos(1)) == 1.0 && std::abs(sv.pos(2)) == 1.0);
    EXPECT_TRUE(box.contain(Eigen::Vector3f(sv.pos(0), sv.pos(1), sv.pos(2)).cast<float>()));
}

// --- Sphere ---
TEST(GeometryShapesTest, SphereContain) {
    Sphere3f s(2.f, Eigen::Vector3f(0, 0, 0));
    EXPECT_TRUE(s.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(s.contain(Eigen::Vector3f(2, 0, 0)));
    EXPECT_FALSE(s.contain(Eigen::Vector3f(3, 0, 0)));
}

TEST(GeometryShapesTest, SphereSignedDistance) {
    Sphere3f s(1.f, Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(0, 0, 0)), -1.f, k_tolerance);
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(2, 0, 0)), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereClosestPointOnSurface) {
    Sphere3f s(2.f, Eigen::Vector3f(0, 0, 0));
    auto cp = s.closestPointOnSurface(Eigen::Vector3f(4, 0, 0));
    EXPECT_NEAR(cp.point(0), 2.f, k_tolerance);
    EXPECT_NEAR(cp.direction(0), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereClosestPointInVolumeInside) {
    Sphere3f s(2.f, Eigen::Vector3f(0, 0, 0));
    auto cp = s.closestPointInVolume(Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR((cp.point - Eigen::Vector3f(0, 0, 0)).norm(), 0.f, k_tolerance);
    EXPECT_NEAR(cp.direction.norm(), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereGetSupportVertex) {
    Sphere3f s(1.f, Eigen::Vector3f(0, 0, 0));
    auto sv = s.getSupportVertex(Eigen::Vector3f(1, 0, 0));
    EXPECT_NEAR(sv.pos(0), 1.0, 1e-9);
}

// --- Capsule ---
TEST(GeometryShapesTest, CapsuleContain) {
    Capsule3f cap(Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0, 0, 1), 0.5f);
    EXPECT_TRUE(cap.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(cap.contain(Eigen::Vector3f(0.5f, 0, 0)));
    EXPECT_FALSE(cap.contain(Eigen::Vector3f(2, 0, 0)));
}

TEST(GeometryShapesTest, CapsuleSignedDistance) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    float d = cap.signedDistance(Eigen::Vector3f(1, 2, 0));
    EXPECT_NEAR(d, 1.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsuleClosestPointOnSurface) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    auto cp = cap.closestPointOnSurface(Eigen::Vector3f(1, 3, 0));
    EXPECT_NEAR(cp.point(0), 1.f, k_tolerance);
    EXPECT_NEAR(cp.point(1), 1.f, k_tolerance);
    EXPECT_NEAR(cp.direction(1), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsuleGetSupportVertex) {
    Capsule3f cap(Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0, 0, 1), 0.5f);
    auto sv = cap.getSupportVertex(Eigen::Vector3f(0, 0, 1));
    EXPECT_GE(sv.pos(2), 0.5);
}

// --- Cylinder (3D) ---
TEST(GeometryShapesTest, CylinderContain) {
    Cylinderf cyl(2.f, 1.f); // length 2, radius 1, axis Z
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(0, 0, 0)));
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(0.5f, 0, 0)));
    EXPECT_FALSE(cyl.contain(Eigen::Vector3f(2, 0, 0)));
}

TEST(GeometryShapesTest, CylinderSignedDistance) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    float d = cyl.signedDistance(Eigen::Vector3f(1, 2, 0));
    EXPECT_NEAR(d, 1.f, k_tolerance);
}

TEST(GeometryShapesTest, CylinderLength) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 0, 0), 1.f);
    EXPECT_FLOAT_EQ(cyl.length(), 3.f);
}

// --- Box edgeNum and accessors ---
TEST(GeometryShapesTest, BoxEdgeNumAndAccessors) {
    Box3f box(Eigen::Vector3f(2, 3, 4), Eigen::Vector3f(1, 2, 3));
    EXPECT_EQ(box.edgeNum(), 12u); // 3 * 2^(3-1)
    EXPECT_NEAR(box.center()(0), 1.f, k_tolerance);
    EXPECT_NEAR(box.size()(0), 2.f, k_tolerance);
    EXPECT_NEAR(box.orient()(0, 0), 1.f, k_tolerance);
}

// --- Sphere surfaceArea and volume (ND formulas: S_n = 2*pi^(n/2)/gamma(n/2)*r^(n-1), V_n = pi^(n/2)/gamma(n/2+1)*r^n)
// ---
TEST(GeometryShapesTest, Sphere3SurfaceAreaAndVolume) {
    const float pi = static_cast<float>(M_PI);
    Sphere3f s(2.f, Eigen::Vector3f(0, 0, 0));
    float sa = s.surfaceArea();
    float vol = s.volume();
    EXPECT_NEAR(sa, 4.f * pi * 4.f, k_tolerance);          // 4*pi*r^2, r=2
    EXPECT_NEAR(vol, (4.f / 3.f) * pi * 8.f, k_tolerance); // (4/3)*pi*r^3, r=2
}

TEST(GeometryShapesTest, Sphere2SurfaceAreaAndVolume) {
    const float pi = static_cast<float>(M_PI);
    Sphere2f s(3.f, Eigen::Vector2f(0, 0));
    float sa = s.surfaceArea(); // 2*pi*r (circumference)
    float vol = s.volume();     // pi*r^2 (area of disk)
    EXPECT_NEAR(sa, 2.f * pi * 3.f, k_tolerance);
    EXPECT_NEAR(vol, pi * 9.f, k_tolerance);
}

// --- Capsule accessors and closestPointInVolume ---
TEST(GeometryShapesTest, CapsuleAccessors) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    EXPECT_NEAR(cap.radius(), 1.f, k_tolerance);
    EXPECT_NEAR(cap.center()(0), 1.f, k_tolerance);
    EXPECT_NEAR(cap.direction()(0), 2.f, k_tolerance); // end - start, not normalized
    EXPECT_NEAR(cap.startPoint()(0), 0.f, k_tolerance);
    EXPECT_NEAR(cap.endPoint()(0), 2.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsuleClosestPointInVolume) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    auto cp = cap.closestPointInVolume(Eigen::Vector3f(1, 0, 0));
    EXPECT_NEAR(cp.point(0), 1.f, k_tolerance);
    EXPECT_NEAR(cp.direction.norm(), 0.f, k_tolerance);
}

// --- Cylinder accessors and closestPoint ---
TEST(GeometryShapesTest, CylinderAccessors) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    EXPECT_NEAR(cyl.radius(), 1.f, k_tolerance);
    EXPECT_NEAR(cyl.center()(0), 1.f, k_tolerance);
    EXPECT_NEAR(cyl.direction()(0), 2.f, k_tolerance); // end - start, not normalized
}

TEST(GeometryShapesTest, CylinderClosestPointOnSurface) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    auto cp = cyl.closestPointOnSurface(Eigen::Vector3f(1, 3, 0));
    EXPECT_NEAR(cp.point(0), 1.f, k_tolerance);
    EXPECT_NEAR(cp.point(1), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, CylinderClosestPointInVolume) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    auto cp = cyl.closestPointInVolume(Eigen::Vector3f(1, 0.5f, 0));
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(cp.point(0), cp.point(1), cp.point(2)).cast<float>()));
}

// --- Strict / general tests: invariants and edge cases ---

TEST(GeometryShapesTest, BoxInteriorClosestPointInVolumeZeroDirection) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f inside(0.5f, 0, -0.3f);
    auto cp = box.closestPointInVolume(inside);
    EXPECT_NEAR((cp.point - inside).norm(), 0.f, k_tolerance)
        << "interior point closestPointInVolume must return the point itself";
    EXPECT_NEAR(cp.direction.norm(), 0.f, k_tolerance) << "interior point must have zero direction";
}

TEST(GeometryShapesTest, BoxRotatedContainAndClosestPoint) {
    Eigen::Matrix3f R;
    R = Eigen::AngleAxisf(static_cast<float>(M_PI) / 4.f, Eigen::Vector3f::UnitZ());
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0), R);
    Eigen::Vector3f local_corner(1, 1, 0);
    Eigen::Vector3f world_corner = box.center() + box.orient() * local_corner;
    EXPECT_TRUE(box.contain(world_corner));
    Eigen::Vector3f outside = world_corner + box.orient().col(0) * 2.f;
    EXPECT_FALSE(box.contain(outside));
    auto cp = box.closestPointInVolume(outside);
    EXPECT_TRUE(box.contain(cp.point));
    EXPECT_NEAR((cp.point - world_corner).norm(), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxClosestPointOnSurfacePointAtCenter) {
    Box3f box(Eigen::Vector3f(2, 4, 6), Eigen::Vector3f(0, 0, 0));
    auto cp = box.closestPointOnSurface(box.center());
    EXPECT_TRUE(box.contain(cp.point));
    EXPECT_NEAR(cp.direction.norm(), 1.f, k_tolerance);
    EXPECT_NEAR((cp.point - box.center()).norm(), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, Box2DEdgeNumAndVolume) {
    Box2f box(Eigen::Vector2f(3, 4), Eigen::Vector2f(0, 0));
    EXPECT_EQ(box.edgeNum(), 4u); // DIM * 2^(DIM-1) = 2*2
    EXPECT_FLOAT_EQ(box.volume(), 12.f);
}

TEST(GeometryShapesTest, SpherePointJustOutsideNotContained) {
    Sphere3f s(1.f, Eigen::Vector3f(0, 0, 0));
    float eps = 1e-5f;
    Eigen::Vector3f outside(1.f + eps, 0.f, 0.f);
    EXPECT_FALSE(s.contain(outside, 0.f)) << "point just outside radius must not be contained";
}

TEST(GeometryShapesTest, SphereSignedDistanceOnSurface) {
    Sphere3f s(2.f, Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR(s.signedDistance(Eigen::Vector3f(2, 0, 0)), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, SphereClosestPointOnSurfaceAtCenter) {
    Sphere3f s(1.f, Eigen::Vector3f(0, 0, 0));
    auto cp = s.closestPointOnSurface(Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR((cp.point - s.center()).norm(), 1.f, k_tolerance);
    EXPECT_NEAR(cp.direction.norm(), 1.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsuleInteriorClosestPointInVolumeZeroDirection) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    Eigen::Vector3f inside(1.f, 0.5f, 0.f);
    auto cp = cap.closestPointInVolume(inside);
    EXPECT_NEAR(cp.direction.norm(), 0.f, k_tolerance);
    EXPECT_NEAR((cp.point - inside).norm(), 0.f, k_tolerance);
}

TEST(GeometryShapesTest, CapsulePointOutsideCylinderNotContained) {
    Capsule3f cap(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 0.5f);
    EXPECT_FALSE(cap.contain(Eigen::Vector3f(1, 1, 0)));
}

TEST(GeometryShapesTest, CylinderPointAboveCapNotContained) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    Eigen::Vector3f above_cap(1, 0, 3);
    EXPECT_FALSE(cyl.contain(above_cap));
}

TEST(GeometryShapesTest, CylinderPointOnAxisInside) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    EXPECT_TRUE(cyl.contain(Eigen::Vector3f(1, 0, 0)));
}

TEST(GeometryShapesTest, CylinderSignedDistanceOutside) {
    Cylinderf cyl(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), 1.f);
    float d = cyl.signedDistance(Eigen::Vector3f(1, 3, 0));
    EXPECT_NEAR(d, 2.f, k_tolerance);
}

TEST(GeometryShapesTest, BoxContainBoundaryTolerance) {
    Box3f box(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0, 0, 0));
    EXPECT_TRUE(box.contain(Eigen::Vector3f(1, 1, 1), 0.f));
    EXPECT_FALSE(box.contain(Eigen::Vector3f(1.0001f, 1, 1), 0.f));
}
