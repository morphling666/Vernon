#include "geometry/algorithm/weld.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

namespace {

/// Two triangles of a unit square, each with its own three points; point 3 lies `offset` from point 2 and point 5
/// `offset` from point 1, so the shared diagonal is split.
SurfaceMesh splitSquare(f32 offset) {
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {offset, 1, 0}, {1, 1, 0}, {1, offset, 0}};
    polygons.addFace({0, 1, 2});
    polygons.addFace({5, 4, 3});
    return std::move(polygons).build();
}

void expectValid(const SurfaceMesh &mesh) {
    auto valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

} // namespace

TEST(WeldTest, JoinsSplitPointsWithinTheDistance) {
    SurfaceMesh mesh = splitSquare(1e-4F);

    ASSERT_TRUE(Weld(1e-3F).run(mesh));

    expectValid(mesh);
    EXPECT_EQ(mesh.pointCount(), 4U);
    const RadialEdgeAdjacency adjacency = mesh.buildRadialEdgeAdjacency();
    const auto diagonal = adjacency.findEdge(PointIndex(1), PointIndex(2));
    ASSERT_TRUE(diagonal);
    EXPECT_EQ(adjacency.edgeFaceCount(diagonal.unwrap()), 2U);
    EXPECT_EQ(mesh.positions()[2], Eigen::Vector3f(0, 1, 0));
}

TEST(WeldTest, KeepsPointsFartherThanTheDistance) {
    // Close enough to land in a neighbouring grid cell, so the distance test decides.
    SurfaceMesh mesh = splitSquare(1.5e-3F);

    ASSERT_TRUE(Weld(1e-3F).run(mesh));

    EXPECT_EQ(mesh.pointCount(), 6U);
}

TEST(WeldTest, ZeroDistanceJoinsOnlyCoincidentPoints) {
    SurfaceMesh coincident = splitSquare(0.0F);
    SurfaceMesh close = splitSquare(1e-6F);

    ASSERT_TRUE(Weld(0.0F).run(coincident));
    ASSERT_TRUE(Weld(0.0F).run(close));

    EXPECT_EQ(coincident.pointCount(), 4U);
    EXPECT_EQ(close.pointCount(), 6U);
}

TEST(WeldTest, KeepsPointsWhosePointAttributesDiffer) {
    SurfaceMesh mesh = splitSquare(0.0F);
    const Attribute<u32> joint{"joint", AttributeDomain::Point};
    ASSERT_TRUE(mesh.attributes().add(joint));
    ASSERT_TRUE(mesh.attributes().set(joint, 3, 7U));

    ASSERT_TRUE(Weld(1e-3F).run(mesh));

    expectValid(mesh);
    // Point 3 stays with its joint; point 5 joins point 1, and the kept points keep their order.
    ASSERT_EQ(mesh.pointCount(), 5U);
    EXPECT_EQ(mesh.attributes().get(joint).unwrap().get()[3], 7U);
    EXPECT_EQ(mesh.positions()[4], Eigen::Vector3f(1, 1, 0));
}

TEST(WeldTest, ClustersDoNotDriftAlongChainsOfClosePoints) {
    SurfaceMesh mesh;
    for (f32 x : {0.0F, 0.6F, 1.2F}) {
        mesh.addPoint(Eigen::Vector3f(x, 0, 0));
    }

    ASSERT_TRUE(Weld(1.0F).run(mesh));

    ASSERT_EQ(mesh.pointCount(), 2U);
    EXPECT_EQ(mesh.positions()[0], Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(mesh.positions()[1], Eigen::Vector3f(1.2F, 0, 0));
}

TEST(WeldTest, RejectsANegativeDistance) {
    SurfaceMesh mesh = splitSquare(0.0F);

    EXPECT_FALSE(Weld(-1.0F).run(mesh));
}
