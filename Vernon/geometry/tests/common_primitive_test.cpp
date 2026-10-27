#include "geometry/common/common.hpp"
#include <gtest/gtest.h>

#include <cmath>

using namespace vernon::geometry;

using Line3f = Line<float, 3>;
using LineSegment3f = LineSegment<float, 3>;

static constexpr float k_tolerance = 1e-5f;

// --- Ray ---
TEST(CommonPrimitiveTest, RayDirectionNormalized) {
    Ray3f ray(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 0));
    float n = ray.direction().norm();
    EXPECT_NEAR(n, 1.f, k_tolerance);
    EXPECT_NEAR(ray.direction()(0), 0.6f, k_tolerance);
    EXPECT_NEAR(ray.direction()(1), 0.8f, k_tolerance);
    EXPECT_NEAR(ray.direction()(2), 0.f, k_tolerance);
}

TEST(CommonPrimitiveTest, RayGetHitPos) {
    Ray3f ray(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 0, 0));
    Eigen::Vector3f p = ray.getHitPos(2.f);
    EXPECT_NEAR(p(0), 3.f, k_tolerance);
    EXPECT_NEAR(p(1), 0.f, k_tolerance);
    EXPECT_NEAR(p(2), 0.f, k_tolerance);
}

TEST(CommonPrimitiveTest, RaySetDirection) {
    Ray3f ray(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 0, 0));
    ray.setDirection(Eigen::Vector3f(0, 2, 0));
    EXPECT_NEAR(ray.direction()(1), 1.f, k_tolerance);
}

// --- Line ---
TEST(CommonPrimitiveTest, LineClosestPointOnLine) {
    Line3f line(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f q = line.closestPointOnLine(Eigen::Vector3f(5, 0, 0));
    EXPECT_NEAR(q(0), 5.f, k_tolerance);
    EXPECT_NEAR(q(1), 0.f, k_tolerance);
    EXPECT_NEAR(q(2), 0.f, k_tolerance);
}

TEST(CommonPrimitiveTest, LineClosestPointOnLineOffAxis) {
    Line3f line(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f p(2, 3, 4);
    Eigen::Vector3f q = line.closestPointOnLine(p);
    EXPECT_NEAR(q(0), 2.f, k_tolerance);
    EXPECT_NEAR(q(1), 0.f, k_tolerance);
    EXPECT_NEAR(q(2), 0.f, k_tolerance);
}

// --- LineSegment ---
TEST(CommonPrimitiveTest, LineSegmentLength) {
    LineSegment3f seg(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 0));
    EXPECT_FLOAT_EQ(seg.length(), 5.f);
}

TEST(CommonPrimitiveTest, LineSegmentClosestPointOnSegmentInside) {
    LineSegment3f seg(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(4, 0, 0));
    Eigen::Vector3f q = seg.closestPointOnSegment(Eigen::Vector3f(2, 1, 0));
    EXPECT_NEAR(q(0), 2.f, k_tolerance);
    EXPECT_NEAR(q(1), 0.f, k_tolerance);
    EXPECT_NEAR(q(2), 0.f, k_tolerance);
}

TEST(CommonPrimitiveTest, LineSegmentClosestPointOnSegmentBeforeStart) {
    LineSegment3f seg(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(3, 0, 0));
    Eigen::Vector3f q = seg.closestPointOnSegment(Eigen::Vector3f(0, 0, 0));
    EXPECT_NEAR(q(0), 1.f, k_tolerance);
}

TEST(CommonPrimitiveTest, LineSegmentClosestPointOnSegmentAfterEnd) {
    LineSegment3f seg(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(3, 0, 0));
    Eigen::Vector3f q = seg.closestPointOnSegment(Eigen::Vector3f(5, 0, 0));
    EXPECT_NEAR(q(0), 3.f, k_tolerance);
}

TEST(CommonPrimitiveTest, LineSegmentSignedDistance) {
    LineSegment3f seg(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0));
    float d = seg.signedDistance(Eigen::Vector3f(1, 1, 0));
    EXPECT_NEAR(d, 1.f, k_tolerance);
}

TEST(CommonPrimitiveTest, LineSegmentToLine) {
    LineSegment3f seg(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 0, 0));
    auto line = seg.toLine();
    Eigen::Vector3f q = line.closestPointOnLine(Eigen::Vector3f(10, 1, 0));
    EXPECT_NEAR(q(0), 10.f, k_tolerance);
    EXPECT_NEAR(q(1), 0.f, k_tolerance);
}

// --- Triangle ---
TEST(CommonPrimitiveTest, TriangleArea) {
    Triangle3f tri(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(0, 1, 0));
    float a = tri.area();
    EXPECT_NEAR(a, 0.5f, k_tolerance);
}

TEST(CommonPrimitiveTest, TriangleAreaNonRight) {
    Triangle3f tri(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(1, 2, 0));
    float a = tri.area();
    EXPECT_NEAR(a, 2.f, k_tolerance);
}

TEST(CommonPrimitiveTest, CollinearTrianglesHaveZeroArea) {
    for (int step = 1; step <= 64; ++step) {
        const Eigen::Vector3f direction = Eigen::Vector3f(0.1F, 0.7F, 1.3F) * static_cast<float>(step) * 0.37F;
        Triangle3f tri(Eigen::Vector3f(0.3F, -0.2F, 0.9F), Eigen::Vector3f(0.3F, -0.2F, 0.9F) + direction,
                       Eigen::Vector3f(0.3F, -0.2F, 0.9F) + (direction * 2.9F));
        const float a = tri.area();
        EXPECT_TRUE(std::isfinite(a)) << "step " << step;
        EXPECT_NEAR(a, 0.F, 1e-3F) << "step " << step;
    }
}

// --- Simplex isDegenerate (extra cases) ---
TEST(CommonPrimitiveTest, SimplexDegenerateLineSegment) {
    Eigen::Matrix<float, 3, 2> verts;
    verts.col(0) = Eigen::Vector3f(0, 0, 0);
    verts.col(1) = Eigen::Vector3f(0, 0, 0);
    EXPECT_TRUE((Simplex<float, 1, 3>::isDegenerate(verts)));
}

TEST(CommonPrimitiveTest, SimplexNonDegenerateLineSegment) {
    Eigen::Matrix<float, 3, 2> verts;
    verts.col(0) = Eigen::Vector3f(0, 0, 0);
    verts.col(1) = Eigen::Vector3f(1, 0, 0);
    EXPECT_FALSE((Simplex<float, 1, 3>::isDegenerate(verts)));
}

// --- Ray position accessor ---
TEST(CommonPrimitiveTest, RayPositionAccessor) {
    Ray3f ray(Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(1, 0, 0));
    EXPECT_NEAR(ray.position()(0), 1.f, k_tolerance);
    ray.position()(0) = 5.f;
    EXPECT_NEAR(ray.position()(0), 5.f, k_tolerance);
}

// --- LineSegment parallel and closestPointsBetweenSegments ---
TEST(CommonPrimitiveTest, LineSegmentParallel) {
    LineSegment3f seg1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 0, 0));
    LineSegment3f seg2(Eigen::Vector3f(0, 1, 0), Eigen::Vector3f(2, 1, 0));
    EXPECT_TRUE(seg1.parallel(seg2));
    LineSegment3f seg3(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0));
    EXPECT_FALSE(seg1.parallel(seg3));
}

TEST(CommonPrimitiveTest, LineSegmentClosestPointsBetweenSegments) {
    LineSegment3f seg1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 0, 0));
    LineSegment3f seg2(Eigen::Vector3f(1, 1, 0), Eigen::Vector3f(3, 1, 0));
    auto result = seg1.closestPointsBetweenSegments(seg2);
    // Result is a segment: vertex(0) on seg1, vertex(1) on seg2; distance between them should be 1
    float dist = (result.vertex(0) - result.vertex(1)).norm();
    EXPECT_NEAR(dist, 1.f, k_tolerance);
}

TEST(CommonPrimitiveTest, CrossingSegmentsMeetWhereTheyCross) {
    const LineSegment3f across_x(Eigen::Vector3f(-1, 0, 0), Eigen::Vector3f(1, 0, 0));
    const LineSegment3f across_y(Eigen::Vector3f(0.5F, -1, 1), Eigen::Vector3f(0.5F, 3, 1));
    const LineSegment3f closest = across_x.closestPointsBetweenSegments(across_y);
    EXPECT_TRUE(closest.vertex(0).isApprox(Eigen::Vector3f(0.5F, 0, 0)));
    EXPECT_TRUE(closest.vertex(1).isApprox(Eigen::Vector3f(0.5F, 0, 1)));
    // past the end of one segment the nearest point clamps to that end
    const LineSegment3f beyond(Eigen::Vector3f(2, -1, 1), Eigen::Vector3f(2, 1, 1));
    const LineSegment3f clamped = across_x.closestPointsBetweenSegments(beyond);
    EXPECT_TRUE(clamped.vertex(0).isApprox(Eigen::Vector3f(1, 0, 0)));
    EXPECT_TRUE(clamped.vertex(1).isApprox(Eigen::Vector3f(2, 0, 1)));
}

// --- getTBFromN ---
TEST(CommonPrimitiveTest, GetTBFromN) {
    Eigen::Vector3f n(0, 0, 1);
    auto [t, b] = getTBFromN(n);
    EXPECT_NEAR(n.dot(t), 0.f, k_tolerance);
    EXPECT_NEAR(n.dot(b), 0.f, k_tolerance);
    EXPECT_NEAR(t.dot(b), 0.f, k_tolerance);
    EXPECT_NEAR(t.norm(), 1.f, k_tolerance);
    EXPECT_NEAR(b.norm(), 1.f, k_tolerance);
}

// --- getOrthogonalVectors ---
TEST(CommonPrimitiveTest, GetOrthogonalVectors) {
    Eigen::Vector3f normal(0, 0, 1);
    auto ortho = getOrthogonalVectors(normal);
    EXPECT_EQ(ortho.size(), 2u);
    for (const auto &v : ortho) {
        EXPECT_NEAR(normal.dot(v), 0.f, k_tolerance);
        EXPECT_NEAR(v.norm(), 1.f, k_tolerance);
    }
    EXPECT_NEAR(ortho[0].dot(ortho[1]), 0.f, k_tolerance);
}