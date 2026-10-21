#include "geometry/algorithm/compute_normals.h"
#include "geometry/algorithm/generate_tangents.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

namespace {

void computeFlatNormals(SurfaceMesh &mesh) {
    mesh.buildRadialEdgeAdjacency();
    ComputeNormals(0.0F).run(mesh).expect("normals");
}

/// The grid with flat normals and uv = (u_sign * x, y) at every corner.
SurfaceMesh mappedGrid(f32 u_sign) {
    SurfaceMesh mesh = fixtures::grid(3);
    computeFlatNormals(mesh);
    auto &uvs = mesh.attributes().writable(attributes::uv0).unwrap().get();
    for (CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f &position = mesh.positions()[mesh.cornerPoint(corner).value];
        uvs[corner.value] = {u_sign * position.x(), position.y()};
    }
    return mesh;
}

void expectTangents(SurfaceMesh &mesh, const Eigen::Vector4f &expected) {
    ASSERT_TRUE(GenerateTangents().run(mesh));
    const auto &tangents = mesh.attributes().get(attributes::tangent).unwrap().get();
    for (CornerIndex corner : mesh.corners()) {
        EXPECT_TRUE(tangents[corner.value].isApprox(expected, 1e-5F)) << tangents[corner.value].transpose();
    }
}

} // namespace

TEST(GenerateTangentsTest, TangentPointsAlongIncreasingU) {
    SurfaceMesh mesh = mappedGrid(1.0F);
    expectTangents(mesh, {1, 0, 0, 1});
}

TEST(GenerateTangentsTest, MirroredUvFlipsTheBitangentSign) {
    SurfaceMesh mesh = mappedGrid(-1.0F);
    expectTangents(mesh, {-1, 0, 0, -1});
}

TEST(GenerateTangentsTest, CornersOnAUvSeamKeepSeparateTangents) {
    // Two triangles sharing edge 1-2 whose uv runs along +x in the first and along +y in the second.
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}};
    polygons.addFace({0, 1, 2});
    polygons.addFace({1, 3, 2});
    SurfaceMesh mesh = std::move(polygons).build();
    const FaceIndex first(0);
    const FaceIndex second(1);
    computeFlatNormals(mesh);
    auto &uvs = mesh.attributes().writable(attributes::uv0).unwrap().get();
    for (CornerIndex corner : mesh.faceCorners(first)) {
        const Eigen::Vector3f &position = mesh.positions()[mesh.cornerPoint(corner).value];
        uvs[corner.value] = {position.x(), position.y()};
    }
    for (CornerIndex corner : mesh.faceCorners(second)) {
        const Eigen::Vector3f &position = mesh.positions()[mesh.cornerPoint(corner).value];
        uvs[corner.value] = {position.y(), -position.x()};
    }

    ASSERT_TRUE(GenerateTangents().run(mesh));

    const auto &tangents = mesh.attributes().get(attributes::tangent).unwrap().get();
    for (CornerIndex corner : mesh.faceCorners(first)) {
        EXPECT_TRUE(tangents[corner.value].isApprox(Eigen::Vector4f(1, 0, 0, 1), 1e-5F))
            << tangents[corner.value].transpose();
    }
    for (CornerIndex corner : mesh.faceCorners(second)) {
        EXPECT_TRUE(tangents[corner.value].isApprox(Eigen::Vector4f(0, 1, 0, 1), 1e-5F))
            << tangents[corner.value].transpose();
    }
}

TEST(GenerateTangentsTest, NeedsCornerUvs) {
    SurfaceMesh mesh = fixtures::grid(1);
    computeFlatNormals(mesh);

    auto generated = GenerateTangents().run(mesh);

    ASSERT_FALSE(generated);
    EXPECT_NE(generated.unwrap_err().find("uv0"), std::string::npos) << generated.unwrap_err();
}
