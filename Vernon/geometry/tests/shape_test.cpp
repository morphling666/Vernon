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
    EXPECT_EQ(static_cast<int>(relation4), static_cast<int>(geometry::ShapeRelation::Disjoint));
    // 4. Test relation with point
    geometry::ShapeRelation relation5 = plane.checkRelation(Eigen::Vector3f(1, 1, 1));
    EXPECT_EQ(static_cast<int>(relation5), static_cast<int>(geometry::ShapeRelation::Disjoint));

    geometry::ShapeRelation relation6 = plane.checkRelation(Eigen::Vector3f(-1, -1, -1));
    EXPECT_EQ(static_cast<int>(relation6), static_cast<int>(geometry::ShapeRelation::Contain));
    // boundry case
    geometry::ShapeRelation relation7 = plane.checkRelation(Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(static_cast<int>(relation7), static_cast<int>(geometry::ShapeRelation::Intersect));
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