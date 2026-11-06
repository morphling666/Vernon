#include "geometry/common/frustum.hpp"
#include <gtest/gtest.h>

using namespace Eigen;
using namespace vernon::geometry;

namespace {

/// \brief z in [-10, 0], x and y in [-10, 10]
Frustum3f boxRegion() {
    Frustum3f region;
    region.planes = {PlaneSurface3f(Vector3f(-10, 0, 0), Vector3f(-1, 0, 0)),
                     PlaneSurface3f(Vector3f(10, 0, 0), Vector3f(1, 0, 0)),
                     PlaneSurface3f(Vector3f(0, -10, 0), Vector3f(0, -1, 0)),
                     PlaneSurface3f(Vector3f(0, 10, 0), Vector3f(0, 1, 0)),
                     PlaneSurface3f(Vector3f(0, 0, 0), Vector3f(0, 0, 1)),
                     PlaneSurface3f(Vector3f(0, 0, -10), Vector3f(0, 0, -1))};
    return region;
}

/// \brief a perspective looking down -z, onto normalized device depth [0, 1]
Matrix4d perspective(double vertical_fov, double aspect, double z_near, double z_far) {
    const double focal = 1 / std::tan(vertical_fov / 2);
    Matrix4d projection = Matrix4d::Zero();
    projection(0, 0) = focal / aspect;
    projection(1, 1) = focal;
    projection(2, 2) = z_far / (z_near - z_far);
    projection(2, 3) = z_far * z_near / (z_near - z_far);
    projection(3, 2) = -1;
    return projection;
}

} // namespace

TEST(FrustumTest, CheckRelation) {
    const Frustum3f region = boxRegion();

    EXPECT_EQ(region.checkRelation(AxisAlignedBound3f(Vector3f(-5, 0, -5), Vector3f(5, 5, -3))),
              ShapeRelation::Contain);
    EXPECT_EQ(region.checkRelation(AxisAlignedBound3f(Vector3f(-5, 0, -5), Vector3f(5, 5, 3))),
              ShapeRelation::Intersect);
    EXPECT_EQ(region.checkRelation(AxisAlignedBound3f(Vector3f(0, 0, 1), Vector3f(5, 5, 3))), ShapeRelation::Disjoint);

    EXPECT_EQ(region.checkRelation(Vector3f(0, 0, 0)), ShapeRelation::Intersect);
    EXPECT_EQ(region.checkRelation(Vector3f(0, 0, -5)), ShapeRelation::Contain);
    EXPECT_EQ(region.checkRelation(Vector3f(0, 0, 1)), ShapeRelation::Disjoint);

    EXPECT_EQ(region.checkRelation(SphereBound3f(1, Vector3f(0, 0, -5))), ShapeRelation::Contain);
    EXPECT_EQ(region.checkRelation(SphereBound3f(2, Vector3f(0, 0, 0))), ShapeRelation::Intersect);
    EXPECT_EQ(region.checkRelation(SphereBound3f(1, Vector3f(0, 0, 5))), ShapeRelation::Disjoint);
}

TEST(FrustumTest, PlanesNeedNotBeUnitLength) {
    Frustum3f region = boxRegion();
    for (PlaneSurface3f &plane : region.planes) {
        plane.normal *= 7;
        plane.distance *= 7;
    }
    EXPECT_EQ(region.checkRelation(AxisAlignedBound3f(Vector3f(-5, 0, -5), Vector3f(5, 5, -3))),
              ShapeRelation::Contain);
    EXPECT_EQ(region.checkRelation(AxisAlignedBound3f(Vector3f(-5, 0, -5), Vector3f(5, 5, 3))),
              ShapeRelation::Intersect);
    EXPECT_EQ(region.checkRelation(SphereBound3f(2, Vector3f(0, 0, -5))), ShapeRelation::Contain);
    EXPECT_EQ(region.checkRelation(SphereBound3f(6, Vector3f(0, 0, -5))), ShapeRelation::Intersect);
}

TEST(FrustumTest, ViewProjectionPlanesBoundWhatTheCameraSees) {
    const Frustum3d frustum = Frustum3d::fromViewProjection(perspective(EIGEN_PI / 2, 1, 1, 100));
    EXPECT_EQ(frustum.checkRelation(Vector3d(0, 0, -50)), ShapeRelation::Contain);
    EXPECT_EQ(frustum.checkRelation(Vector3d(0, 0, -0.5)), ShapeRelation::Disjoint);
    EXPECT_EQ(frustum.checkRelation(Vector3d(0, 0, -101)), ShapeRelation::Disjoint);
    // a 90 degree field of view sees x up to the depth
    EXPECT_EQ(frustum.checkRelation(Vector3d(9, 0, -10)), ShapeRelation::Contain);
    EXPECT_EQ(frustum.checkRelation(Vector3d(11, 0, -10)), ShapeRelation::Disjoint);
    EXPECT_EQ(frustum.checkRelation(Vector3d(0, -11, -10)), ShapeRelation::Disjoint);
    EXPECT_EQ(frustum.checkRelation(AxisAlignedBound3d(Vector3d(9, -1, -11), Vector3d(11, 1, -9))),
              ShapeRelation::Intersect);

    const Vector3d eye(1e6, -2e6, 3e6);
    const Frustum3d placed = frustum.translated(eye);
    EXPECT_EQ(placed.checkRelation(Vector3d(eye + Vector3d(9, 0, -10))), ShapeRelation::Contain);
    EXPECT_EQ(placed.checkRelation(Vector3d(eye + Vector3d(11, 0, -10))), ShapeRelation::Disjoint);
}
