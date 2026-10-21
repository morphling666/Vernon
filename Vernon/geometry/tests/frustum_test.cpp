#include "geometry/common/frustum.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace Eigen;
using namespace vernon::geometry;

TEST(FrustumTest, CheckRelation) {
    Frustum3f region;
    region.near_plane = PlaneSurface3f(Vector3f(0.0, 0.0, 0.0), Vector3f(0.0, 0.0, 1.0));
    region.far_plane = PlaneSurface3f(Vector3f(0.0, 0.0, -10.0), Vector3f(0.0, 0.0, -1.0));
    region.left_plane = PlaneSurface3f(Vector3f(-10.0, 0.0, 0.0), Vector3f(-1.0, 0.0, 0.0));
    region.right_plane = PlaneSurface3f(Vector3f(10.0, 0.0, 0.0), Vector3f(1.0, 0.0, 0.0));
    region.top_plane = PlaneSurface3f(Vector3f(0.0, 10.0, 0.0), Vector3f(0.0, 1.0, 0.0));
    region.bottom_plane = PlaneSurface3f(Vector3f(0.0, -10.0, 0.0), Vector3f(0.0, -1.0, 0.0));

    // Test frustum with aabb
    AxisAlignedBound3f box1(Vector3f(-5.0, 0.0, -5.0), Vector3f(5.0, 5.0, -3.0));
    EXPECT_EQ(region.checkRelation(box1), ShapeRelation::Contain);

    AxisAlignedBound3f box2(Vector3f(-5.0, 0.0, -5.0), Vector3f(5.0, 5.0, 3.0));
    EXPECT_EQ(region.checkRelation(box2), ShapeRelation::Intersect);

    AxisAlignedBound3f box3(Vector3f(0.0, 0.0, 1.0), Vector3f(5.0, 5.0, 3.0));
    EXPECT_EQ(region.checkRelation(box3), ShapeRelation::Disjoint);
    // Test frustum with point
    Vector3f pos1(0.0, 0.0, 0.0);
    EXPECT_EQ(region.checkRelation(pos1), ShapeRelation::Intersect);

    Vector3f pos2(0.0, 0.0, -5.0);
    EXPECT_EQ(region.checkRelation(pos2), ShapeRelation::Contain);

    Vector3f pos3(0.0, 0.0, 1.0);
    EXPECT_EQ(region.checkRelation(pos3), ShapeRelation::Disjoint);
    // Test frustum with SphereBound: volume is z in (-10,0], x,y in (-10,10)
    SphereBound3f sphere_inside(1.0f, Vector3f(0.0f, 0.0f, -5.0f));
    EXPECT_EQ(region.checkRelation(sphere_inside), ShapeRelation::Contain);

    SphereBound3f sphere_intersect(2.0f, Vector3f(0.0f, 0.0f, 0.0f));
    EXPECT_EQ(region.checkRelation(sphere_intersect), ShapeRelation::Intersect);

    SphereBound3f sphere_disjoint(1.0f, Vector3f(0.0f, 0.0f, 5.0f));
    EXPECT_EQ(region.checkRelation(sphere_disjoint), ShapeRelation::Disjoint);

    // Corners not set in this test default to zero, so their center is the origin.
    EXPECT_EQ(region.center(), Vector3f::Zero());
}

TEST(FrustumTest, CenterIsTheMeanOfTheCorners) {
    Frustum3f region;
    region.near_left_top = Vector3f(-1.0F, 1.0F, -1.0F);
    region.near_left_bottom = Vector3f(-1.0F, -1.0F, -1.0F);
    region.near_right_top = Vector3f(1.0F, 1.0F, -1.0F);
    region.near_right_bottom = Vector3f(1.0F, -1.0F, -1.0F);
    region.far_left_top = Vector3f(-3.0F, 5.0F, -9.0F);
    region.far_left_bottom = Vector3f(-3.0F, -3.0F, -9.0F);
    region.far_right_top = Vector3f(3.0F, 5.0F, -9.0F);
    region.far_right_bottom = Vector3f(3.0F, -3.0F, -9.0F);
    EXPECT_TRUE(region.center().isApprox(Vector3f(0.0F, 0.5F, -5.0F))) << region.center().transpose();
}
