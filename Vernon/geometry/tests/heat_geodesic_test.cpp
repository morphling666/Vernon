#include "geometry/algorithm/heat_geodesic.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace vernon;
using namespace vernon::geometry;

namespace {

const std::vector<f32> &distances(const SurfaceMesh &mesh) {
    return mesh.attributes().get<f32>("geodesic_distance").unwrap().get();
}

} // namespace

TEST(HeatGeodesicDistanceTest, MatchesEuclideanDistanceOnAPlane) {
    SurfaceMesh mesh = fixtures::grid(20);
    const PointIndex center(10 * 21 + 10);

    ASSERT_TRUE(HeatGeodesicDistance({center}).run(mesh));

    f64 error = 0.0;
    for (PointIndex point : mesh.points()) {
        const f32 expected = (mesh.positions()[point.value] - mesh.positions()[center.value]).norm();
        EXPECT_NEAR(distances(mesh)[point.value], expected, 0.05F) << "point " << point.value;
        error += std::abs(distances(mesh)[point.value] - expected);
    }
    EXPECT_EQ(distances(mesh)[center.value], 0.0F);
    EXPECT_LT(error / static_cast<f64>(mesh.pointCount()), 0.02);
}

TEST(HeatGeodesicDistanceTest, MeasuresToTheNearestOfSeveralSources) {
    SurfaceMesh mesh = fixtures::grid(20);
    const PointIndex left(10 * 21);
    const PointIndex right(10 * 21 + 20);

    ASSERT_TRUE(HeatGeodesicDistance({left, right}).run(mesh));

    for (PointIndex point : mesh.points()) {
        const Eigen::Vector3f &position = mesh.positions()[point.value];
        const f32 expected = std::min((position - mesh.positions()[left.value]).norm(),
                                      (position - mesh.positions()[right.value]).norm());
        EXPECT_NEAR(distances(mesh)[point.value], expected, 0.06F) << "point " << point.value;
    }
}

TEST(HeatGeodesicDistanceTest, GoesAroundAHole) {
    // A 10 x 10 grid without the cells of x in [0.4, 0.6], y in [0, 0.9]: from (0, 0) to (1, 0) the shortest path
    // runs over the wall's corners (0.4, 0.9) and (0.6, 0.9), 2 sqrt(0.97) + 0.2 long.
    std::vector<u32> wall;
    for (u32 row = 0; row < 9; ++row) {
        wall.push_back(row * 10 + 4);
        wall.push_back(row * 10 + 5);
    }
    SurfaceMesh mesh = fixtures::grid(10, 1.0F, wall);
    const PointIndex left(0);
    const PointIndex right(10);

    ASSERT_TRUE(HeatGeodesicDistance({left}).run(mesh));

    EXPECT_NEAR(distances(mesh)[right.value], (2.0F * std::sqrt(0.97F)) + 0.2F, 0.15F);
}

TEST(HeatGeodesicDistanceTest, ComponentsWithoutSourceAreInfinitelyFar) {
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {5, 0, 0}, {6, 0, 0}, {5, 1, 0}};
    polygons.addFace({0, 1, 2});
    polygons.addFace({3, 4, 5});
    SurfaceMesh mesh = std::move(polygons).build();

    ASSERT_TRUE(HeatGeodesicDistance({PointIndex(0)}).run(mesh));

    EXPECT_TRUE(std::isfinite(distances(mesh)[1]));
    EXPECT_EQ(distances(mesh)[4], std::numeric_limits<f32>::infinity());
}

TEST(HeatGeodesicDistanceTest, RejectsPolygons) {
    SurfaceMesh mesh = fixtures::cube();

    auto run = HeatGeodesicDistance({PointIndex(0)}).run(mesh);

    ASSERT_FALSE(run);
    EXPECT_NE(run.unwrap_err().find("triangle mesh"), std::string::npos) << run.unwrap_err();
}
