#include "geometry/algorithm/quadric_error_metric.h"
#include <gtest/gtest.h>

using namespace vernon::geometry;

namespace {

SurfaceMesh createMesh(const std::vector<Eigen::Vector3f> &positions,
                       const std::vector<std::vector<vernon::u32>> &faces) {
    std::vector<vernon::u32> face_sizes;
    std::vector<PointIndex> corner_points;
    for (const auto &face : faces) {
        face_sizes.push_back(static_cast<vernon::u32>(face.size()));
        for (vernon::u32 point : face) {
            corner_points.emplace_back(point);
        }
    }
    return SurfaceMesh::fromPolygons(positions, face_sizes, corner_points).expect("test faces are simple");
}

SurfaceMesh createOctahedronMesh() {
    return createMesh({{0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}},
                      {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 1}, {5, 2, 1}, {5, 3, 2}, {5, 4, 3}, {5, 1, 4}});
}

SurfaceMesh createDiamondMesh() {
    return createMesh({{0, 0, 0}, {2, 0, 0}, {1, 1, 0}, {3, 0.5f, 0}, {1, -1, 0}},
                      {{0, 1, 2}, {1, 3, 2}, {0, 4, 1}, {1, 4, 3}});
}

void expectValid(const SurfaceMesh &mesh) {
    auto valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

} // namespace

TEST(QuadricErrorMetricTest, ConstructionLeavesMeshUnchanged) {
    SurfaceMesh mesh = createOctahedronMesh();

    QuadricErrorMetric qem(mesh);

    EXPECT_EQ(mesh.pointCount(), 6);
    EXPECT_EQ(mesh.faceCount(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyZeroNoChange) {
    SurfaceMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplify(0);

    EXPECT_EQ(mesh.pointCount(), 6);
    EXPECT_EQ(mesh.faceCount(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyOneContraction) {
    SurfaceMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplify(1);

    EXPECT_EQ(mesh.pointCount(), 5);
    // Collapsing an octahedron edge removes the two triangles on it.
    EXPECT_EQ(mesh.faceCount(), 6);
    expectValid(mesh);
}

TEST(QuadricErrorMetricTest, SimplifyToFaceCountNearTarget) {
    SurfaceMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplifyToFaceCount(6);

    EXPECT_LE(mesh.faceCount(), 6u);
    EXPECT_GT(mesh.faceCount(), 0u);
    expectValid(mesh);
}

TEST(QuadricErrorMetricTest, SimplifyToFaceCountAlreadyBelow) {
    SurfaceMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplifyToFaceCount(100);

    EXPECT_EQ(mesh.faceCount(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyToErrorZeroThresholdKeepsCurvedMesh) {
    SurfaceMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplifyToError(0.0f);

    // Every octahedron contraction moves a point off a face plane, so none is free.
    EXPECT_EQ(mesh.pointCount(), 6);
}

TEST(QuadricErrorMetricTest, SimplifyToErrorContractsFreePairs) {
    SurfaceMesh mesh = createDiamondMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplifyToError(1e-6f);

    // The diamond is planar, so every contraction is free and the connected mesh ends as one point.
    EXPECT_EQ(mesh.pointCount(), 1);
    EXPECT_EQ(mesh.faceCount(), 0);
    expectValid(mesh);
}

TEST(QuadricErrorMetricTest, AggregationJoinsDisjointComponents) {
    // Two triangles whose nearest corners are 0.1 apart but share no edge.
    auto create = [] {
        return createMesh({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1.1f, 0, 0}, {2, 0, 0}, {2, 1, 0}},
                          {{0, 1, 2}, {3, 4, 5}});
    };
    SurfaceMesh edges_only = create();
    QuadricErrorMetric(edges_only).simplify(100);
    SurfaceMesh aggregated = create();
    QuadricErrorMetric(aggregated, 0.2f).simplify(100);

    // Edge contractions shrink each triangle to a point; only the aggregated pair crosses between them.
    EXPECT_EQ(edges_only.pointCount(), 2);
    EXPECT_EQ(aggregated.pointCount(), 1);
    expectValid(edges_only);
    expectValid(aggregated);
}

TEST(QuadricErrorMetricTest, SimplifyDiamondMesh) {
    SurfaceMesh mesh = createDiamondMesh();
    QuadricErrorMetric qem(mesh);

    qem.simplify(1);

    EXPECT_EQ(mesh.pointCount(), 4);
    EXPECT_LT(mesh.faceCount(), 4u);
    EXPECT_GT(mesh.faceCount(), 0u);
    expectValid(mesh);
}
