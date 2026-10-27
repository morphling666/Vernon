#include "geometry/common/common.hpp"
#include "geometry/common/plane.hpp"
#include <gtest/gtest.h>

using namespace vernon;

TEST(ShapeTest, Plane) {
    // 1. Test sign distance
    geometry::PlaneSurface3f plane(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    float distance = plane.signedDistance(Eigen::Vector3f(1, 1, 1));
    EXPECT_FLOAT_EQ(distance, std::sqrt(3));
    // 2. Test closest point
    Eigen::Vector3f point = plane.closestPointOnPlane(Eigen::Vector3f(2, 3, 4));
    Eigen::Vector3f expect_point = Eigen::Vector3f(2, 3, 4) - plane.signedDistance(Eigen::Vector3f(2, 3, 4)) *
                                                                  Eigen::Vector3f(1, 1, 1).normalized();
    EXPECT_LT((point - expect_point).norm(), 1e-12);
    // 3. Test relation with AABB
    geometry::AxisAlignedBound3f aabb1(Eigen::Vector3f(-0.1, -0.1, -0.1), Eigen::Vector3f(1, 1, 1));
    geometry::ShapeRelation relation1 = plane.checkRelation(aabb1);
    EXPECT_EQ(static_cast<int>(relation1), static_cast<int>(geometry::ShapeRelation::Intersect));

    geometry::AxisAlignedBound3f aabb2(Eigen::Vector3f(0.1, 0.1, 0.1), Eigen::Vector3f(1, 1, 1));
    geometry::ShapeRelation relation2 = plane.checkRelation(aabb2);
    EXPECT_EQ(static_cast<int>(relation2), static_cast<int>(geometry::ShapeRelation::Disjoint));

    geometry::AxisAlignedBound3f aabb3(Eigen::Vector3f(-1, -1, -1), Eigen::Vector3f(-0.1, -0.1, -0.1));
    geometry::ShapeRelation relation3 = plane.checkRelation(aabb3);
    EXPECT_EQ(static_cast<int>(relation3), static_cast<int>(geometry::ShapeRelation::Contain));
    // boundry case
    geometry::AxisAlignedBound3f aabb4(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    geometry::ShapeRelation relation4 = plane.checkRelation(aabb4);
    EXPECT_EQ(static_cast<int>(relation4), static_cast<int>(geometry::ShapeRelation::Intersect));
    // 4. Test relation with point
    geometry::ShapeRelation relation5 = plane.checkRelation(Eigen::Vector3f(1, 1, 1));
    EXPECT_EQ(static_cast<int>(relation5), static_cast<int>(geometry::ShapeRelation::Disjoint));

    geometry::ShapeRelation relation6 = plane.checkRelation(Eigen::Vector3f(-1, -1, -1));
    EXPECT_EQ(static_cast<int>(relation6), static_cast<int>(geometry::ShapeRelation::Contain));
    // boundry case
    geometry::ShapeRelation relation7 = plane.checkRelation(Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(static_cast<int>(relation7), static_cast<int>(geometry::ShapeRelation::Intersect));
    // 5. Test relation with SphereBound
    geometry::SphereBound3f sphere_on_positive(1.f, Eigen::Vector3f(2, 2, 2));
    geometry::ShapeRelation relation8 = plane.checkRelation(sphere_on_positive);
    EXPECT_EQ(static_cast<int>(relation8), static_cast<int>(geometry::ShapeRelation::Disjoint));
    geometry::SphereBound3f sphere_intersect(2.f, Eigen::Vector3f(0, 0, 0));
    geometry::ShapeRelation relation9 = plane.checkRelation(sphere_intersect);
    EXPECT_EQ(static_cast<int>(relation9), static_cast<int>(geometry::ShapeRelation::Intersect));
}

TEST(ShapeTest, Simplex) {
    Eigen::Matrix3f vertices;
    vertices.col(0) = Eigen::Vector3f(0, 0, 0);
    vertices.col(1) = Eigen::Vector3f(0, 0, 0.00001);
    vertices.col(2) = Eigen::Vector3f(0, 0, 0.00002);
    EXPECT_EQ((geometry::Simplex<float, 2, 3>::isDegenerate(vertices)), true);
    vertices.col(2) = Eigen::Vector3f(0, 0.00001, 0);
    EXPECT_EQ((geometry::Simplex<float, 2, 3>::isDegenerate(vertices)), false);
}

// --- Simplex vertex getter/setter: pos = vertex(i) and vertex(i) = pos ---
TEST(ShapeTest, SimplexVertexGetterLineSegment) {
    using namespace geometry;
    Eigen::Vector3f a(1.f, 2.f, 3.f);
    Eigen::Vector3f b(4.f, 5.f, 6.f);
    LineSegment<float, 3> seg(a, b);
    Eigen::Vector3f got0 = seg.vertex(0);
    Eigen::Vector3f got1 = seg.vertex(1);
    EXPECT_NEAR((got0 - a).norm(), 0.f, 1e-6f) << "vertex(0) must equal first endpoint";
    EXPECT_NEAR((got1 - b).norm(), 0.f, 1e-6f) << "vertex(1) must equal second endpoint";
}

TEST(ShapeTest, SimplexVertexSetterLineSegment) {
    using namespace geometry;
    LineSegment<float, 3> seg(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 0, 0));
    Eigen::Vector3f new_pos(10.f, 20.f, 30.f);
    seg.vertex(0) = new_pos;
    Eigen::Vector3f got = seg.vertex(0);
    EXPECT_NEAR((got - new_pos).norm(), 0.f, 1e-6f) << "after vertex(0)=pos, vertex(0) must equal pos";
    EXPECT_NEAR(seg.length(), (Eigen::Vector3f(10, 20, 30) - Eigen::Vector3f(1, 0, 0)).norm(), 1e-5f)
        << "length() must reflect updated vertex";
}

TEST(ShapeTest, SimplexVertexGetterSetterTriangle) {
    using namespace geometry;
    Eigen::Vector3f a(0, 0, 0);
    Eigen::Vector3f b(1, 0, 0);
    Eigen::Vector3f c(0, 1, 0);
    const Triangle3f immutable_tri(a, b, c);
    Eigen::Vector3f got0 = immutable_tri.vertex(0);
    Eigen::Vector3f got1 = immutable_tri.vertex(1);
    Eigen::Vector3f got2 = immutable_tri.vertex(2);
    EXPECT_NEAR((got0 - a).norm(), 0.f, 1e-6f);
    EXPECT_NEAR((got1 - b).norm(), 0.f, 1e-6f);
    EXPECT_NEAR((got2 - c).norm(), 0.f, 1e-6f);
    Eigen::Vector3f new_c(2.f, 2.f, 0.f);
    Triangle3f mutable_tri(a, b, c);
    mutable_tri.vertex(2) = new_c;
    Eigen::Vector3f got2_after = mutable_tri.vertex(2);
    EXPECT_NEAR((got2_after - new_c).norm(), 0.f, 1e-6f) << "after vertex(2)=pos, vertex(2) must equal pos";
    float area_after = mutable_tri.area();
    EXPECT_GT(area_after, 0.5f) << "area must change after mutating vertex";
}

TEST(ShapeTest, SimplexVertexSetterAllIndices) {
    using namespace geometry;
    Simplex<float, 2, 3> simp;
    simp.vertex(0) = Eigen::Vector3f(0, 0, 0);
    simp.vertex(1) = Eigen::Vector3f(1, 0, 0);
    simp.vertex(2) = Eigen::Vector3f(0, 1, 0);
    EXPECT_NEAR((simp.vertex(0) - Eigen::Vector3f(0, 0, 0)).norm(), 0.f, 1e-6f);
    EXPECT_NEAR((simp.vertex(1) - Eigen::Vector3f(1, 0, 0)).norm(), 0.f, 1e-6f);
    EXPECT_NEAR((simp.vertex(2) - Eigen::Vector3f(0, 1, 0)).norm(), 0.f, 1e-6f);
    Eigen::Matrix3f verts;
    verts.col(0) = simp.vertex(0);
    verts.col(1) = simp.vertex(1);
    verts.col(2) = simp.vertex(2);
    EXPECT_FALSE((geometry::Simplex<float, 2, 3>::isDegenerate(verts)));
}