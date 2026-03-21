#include "geometry/algorithm/quadric_error_metric.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include <gtest/gtest.h>

using namespace vernon::geometry;

namespace {

EditableMesh createOctahedronMesh() {
    EditableMesh mesh;
    mesh.addVertex(0, Eigen::Vector3f(0, 0, 1));
    mesh.addVertex(1, Eigen::Vector3f(1, 0, 0));
    mesh.addVertex(2, Eigen::Vector3f(0, 1, 0));
    mesh.addVertex(3, Eigen::Vector3f(-1, 0, 0));
    mesh.addVertex(4, Eigen::Vector3f(0, -1, 0));
    mesh.addVertex(5, Eigen::Vector3f(0, 0, -1));

    mesh.addFace(0, {0, 1, 2});
    mesh.addFace(1, {0, 2, 3});
    mesh.addFace(2, {0, 3, 4});
    mesh.addFace(3, {0, 4, 1});
    mesh.addFace(4, {5, 2, 1});
    mesh.addFace(5, {5, 3, 2});
    mesh.addFace(6, {5, 4, 3});
    mesh.addFace(7, {5, 1, 4});

    mesh.build();
    return mesh;
}

EditableMesh createDiamondMesh() {
    EditableMesh mesh;
    mesh.addVertex(0, Eigen::Vector3f(0, 0, 0));
    mesh.addVertex(1, Eigen::Vector3f(2, 0, 0));
    mesh.addVertex(2, Eigen::Vector3f(1, 1, 0));
    mesh.addVertex(3, Eigen::Vector3f(3, 0.5f, 0));
    mesh.addVertex(4, Eigen::Vector3f(1, -1, 0));

    mesh.addFace(0, {0, 1, 2});
    mesh.addFace(1, {1, 3, 2});
    mesh.addFace(2, {0, 4, 1});
    mesh.addFace(3, {1, 4, 3});

    mesh.build();
    return mesh;
}

} // namespace

TEST(QuadricErrorMetricTest, ConstructFromEditableMesh) {
    EditableMesh mesh = createOctahedronMesh();
    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), 6);
    EXPECT_EQ(mesh.getDescriptor()->faceNum(), 8);

    QuadricErrorMetric qem(mesh.getDescriptor());

    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), 6);
    EXPECT_EQ(mesh.getDescriptor()->faceNum(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyZeroNoChange) {
    EditableMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh.getDescriptor());

    qem.simplify(0);

    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), 6);
    EXPECT_EQ(mesh.getDescriptor()->faceNum(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyOneContraction) {
    EditableMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh.getDescriptor());

    size_t origVertices = mesh.getDescriptor()->vertexNum();
    size_t origFaces = mesh.getDescriptor()->faceNum();

    qem.simplify(1);

    EXPECT_LT(mesh.getDescriptor()->vertexNum(), origVertices);
    EXPECT_LT(mesh.getDescriptor()->faceNum(), origFaces);
    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), origVertices - 1);
}

TEST(QuadricErrorMetricTest, SimplifyToFaceCountNearTarget) {
    EditableMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh.getDescriptor());

    qem.simplifyToFaceCount(6);

    EXPECT_LE(mesh.getDescriptor()->faceNum(), 6u);
    EXPECT_GT(mesh.getDescriptor()->faceNum(), 0u);
}

TEST(QuadricErrorMetricTest, SimplifyToFaceCountAlreadyBelow) {
    EditableMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh.getDescriptor());

    qem.simplifyToFaceCount(100);

    EXPECT_EQ(mesh.getDescriptor()->faceNum(), 8);
}

TEST(QuadricErrorMetricTest, SimplifyToErrorZeroThreshold) {
    EditableMesh mesh = createOctahedronMesh();
    QuadricErrorMetric qem(mesh.getDescriptor());

    qem.simplifyToError(0.0f);

    EXPECT_GT(mesh.getDescriptor()->vertexNum(), 0u);
}

TEST(QuadricErrorMetricTest, ConstructWithAggregationThreshold) {
    EditableMesh mesh = createOctahedronMesh();

    QuadricErrorMetric qem(mesh.getDescriptor(), 5.0f);

    qem.simplify(1);

    EXPECT_LT(mesh.getDescriptor()->vertexNum(), 6u);
}

TEST(QuadricErrorMetricTest, SimplifyDiamondMesh) {
    EditableMesh mesh = createDiamondMesh();
    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), 5);
    EXPECT_EQ(mesh.getDescriptor()->faceNum(), 4);

    QuadricErrorMetric qem(mesh.getDescriptor());

    qem.simplify(1);

    EXPECT_EQ(mesh.getDescriptor()->vertexNum(), 4);
    EXPECT_LT(mesh.getDescriptor()->faceNum(), 4u);
    EXPECT_GT(mesh.getDescriptor()->faceNum(), 0u);
}
