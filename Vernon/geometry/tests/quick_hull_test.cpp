#include "geometry/algorithm/quick_hull.h"
#include "geometry/common/convex_hull.hpp"
#include "geometry/surface_mesh/shapes.h"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
using namespace vernon;

namespace {

bool isManifold(geometry::SurfaceMesh mesh) { return mesh.buildRadialEdgeAdjacency().isManifold(); }

} // namespace

TEST(QuickHullTest, AlgorithmValidate) {
    const geometry::SurfaceMesh box = geometry::boxMesh();
    std::vector<Eigen::Vector3d> points;
    for (const Eigen::Vector3f &position : box.positions()) {
        points.push_back(position.cast<double>());
    }

    geometry::SurfaceMesh hull = geometry::QuickHull(points).generate();

    // box convex still be box
    EXPECT_EQ(hull.pointCount(), 8);
    EXPECT_EQ(hull.faceCount(), 12);
    EXPECT_TRUE(isManifold(hull));
    auto valid = hull.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

TEST(QuickHullTest, InteriorPointsAreDropped) {
    std::vector<Eigen::Vector3d> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.1, 0.1, 0.1}, {0.2, 0.1, 0.3}};

    geometry::SurfaceMesh hull = geometry::QuickHull(points).generate();

    EXPECT_EQ(hull.pointCount(), 4);
    EXPECT_EQ(hull.faceCount(), 4);
    EXPECT_EQ(hull.edgeCount(), 6);
    EXPECT_TRUE(isManifold(hull));
}

TEST(QuickHullTest, SupportVertexClimbsBeyondTheOneRing) {
    // A 16-sided prism: the support in most directions is several edges away from the previous support vertex.
    constexpr int sides = 16;
    std::vector<Eigen::Vector3d> points;
    for (int i = 0; i < sides; ++i) {
        const double angle = 2.0 * EIGEN_PI * i / sides;
        points.emplace_back(std::cos(angle), std::sin(angle), -1.0);
        points.emplace_back(std::cos(angle), std::sin(angle), 1.0);
    }
    geometry::SurfaceMesh hull = geometry::QuickHull(points).generate();
    geometry::ConvexHulld convex(hull);
    ASSERT_TRUE(convex.validate().is_ok());
    // the caps' triangles join into two facets, each a ring of every cap point
    EXPECT_EQ(convex.supportingFace(Eigen::Vector3d::UnitZ()).vertices.size(), static_cast<std::size_t>(sides));

    for (int i = 0; i < 2 * sides; ++i) {
        const double angle = 2.0 * EIGEN_PI * (i * 7 % (2 * sides)) / (2 * sides) + 0.01;
        const Eigen::Vector3d dir(std::cos(angle), std::sin(angle), 0.3);
        double expected = -std::numeric_limits<double>::infinity();
        for (const Eigen::Vector3f &position : hull.positions()) {
            expected = std::max(expected, dir.dot(position.cast<double>()));
        }
        EXPECT_NEAR(convex.support(dir).pos.dot(dir), expected, 1e-6) << "direction " << i;
    }
}
