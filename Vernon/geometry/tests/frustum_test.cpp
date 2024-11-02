#include "geometry/common/frustum.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace Eigen;
using namespace Vernon::Geometry;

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
}
