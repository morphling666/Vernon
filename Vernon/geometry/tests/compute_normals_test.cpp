#include "geometry/algorithm/compute_normals.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

#include <map>

using namespace vernon;
using namespace vernon::geometry;

namespace {

Result<Unit, std::string> computeNormals(SurfaceMesh &mesh, f32 max_smooth_angle) {
    mesh.buildRadialEdgeAdjacency();
    return ComputeNormals(max_smooth_angle).run(mesh);
}

const std::vector<Eigen::Vector3f> &normals(const SurfaceMesh &mesh) {
    return mesh.attributes().get(attributes::normal).unwrap().get();
}

} // namespace

TEST(ComputeNormalsTest, SharpCubeCornersTakeTheirFaceNormal) {
    SurfaceMesh mesh = fixtures::cube();

    ASSERT_TRUE(computeNormals(mesh, static_cast<f32>(EIGEN_PI / 4)));

    for (FaceIndex face : mesh.faces()) {
        const Eigen::Vector3f expected = mesh.faceNormal(face).normalized();
        for (CornerIndex corner : mesh.faceCorners(face)) {
            EXPECT_TRUE(normals(mesh)[corner.value].isApprox(expected, 1e-6F)) << "face " << face.value;
        }
    }
}

TEST(ComputeNormalsTest, SmoothCubeCornersPointAlongTheDiagonal) {
    SurfaceMesh mesh = fixtures::cube();

    ASSERT_TRUE(computeNormals(mesh, static_cast<f32>(EIGEN_PI)));

    for (CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f diagonal =
            (mesh.positions()[mesh.cornerPoint(corner).value] - Eigen::Vector3f::Constant(0.5F)).normalized();
        EXPECT_TRUE(normals(mesh)[corner.value].isApprox(diagonal, 1e-6F)) << "corner " << corner.value;
    }
}

TEST(ComputeNormalsTest, WeightsFaceNormalsByCornerAngle) {
    // A fan around point 0 with a 90 degree corner in the floor and two 45 degree corners in a wall: angle weights
    // make the floor and the wall count equally, where face counts would favour the wall two to one.
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 0, -1}, {0, 0, -1}};
    polygons.addFace({0, 1, 2});
    polygons.addFace({0, 3, 1});
    polygons.addFace({0, 4, 3});
    SurfaceMesh mesh = std::move(polygons).build();

    ASSERT_TRUE(computeNormals(mesh, static_cast<f32>(EIGEN_PI)));

    const CornerIndex corner = mesh.faceFirst(FaceIndex(0));
    ASSERT_EQ(mesh.cornerPoint(corner), PointIndex(0));
    EXPECT_TRUE(normals(mesh)[corner.value].isApprox(Eigen::Vector3f(0, -1, 1).normalized(), 1e-6F))
        << normals(mesh)[corner.value].transpose();
}

TEST(ComputeNormalsTest, SmoothModelCornersAgreePerPoint) {
    SurfaceMesh mesh = fixtures::loadTestObj("bunny_head/Bunny_head.obj");

    ASSERT_TRUE(computeNormals(mesh, static_cast<f32>(EIGEN_PI)));

    std::map<u32, Eigen::Vector3f> point_normal;
    for (CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f &normal = normals(mesh)[corner.value];
        EXPECT_NEAR(normal.norm(), 1.0F, 1e-5F);
        auto [entry, added] = point_normal.emplace(mesh.cornerPoint(corner).value, normal);
        EXPECT_TRUE(added || entry->second.isApprox(normal, 1e-6F)) << "point " << entry->first;
    }
}

TEST(ComputeNormalsTest, NeedsTheAdjacency) {
    SurfaceMesh mesh = fixtures::cube();

    auto computed = ComputeNormals(0.0F).run(mesh);

    ASSERT_FALSE(computed);
    EXPECT_NE(computed.unwrap_err().find("adjacency"), std::string::npos) << computed.unwrap_err();
}
