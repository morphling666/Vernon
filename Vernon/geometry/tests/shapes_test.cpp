#include "geometry/surface_mesh/shapes.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <functional>
#include <string>

namespace vernon::geometry {
namespace {

constexpr f64 pi = static_cast<f64>(EIGEN_PI);

f64 signedVolume(const SurfaceMesh &mesh) {
    f64 volume = 0.0;
    for (const FaceIndex face : mesh.faces()) {
        for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
            std::array<Eigen::Vector3d, 3> p;
            for (usize corner = 0; corner < 3; ++corner) {
                p[corner] = mesh.positions()[mesh.cornerPoint(triangle[corner]).value].cast<f64>();
            }
            volume += p[0].dot(p[1].cross(p[2])) / 6.0;
        }
    }
    return volume;
}

const std::vector<Eigen::Vector2f> &uv0(const SurfaceMesh &mesh) {
    return mesh.attributes().get(attributes::uv0).unwrap().get();
}

/// Twice the signed area of the face's polygon in uv0.
f64 uvArea(const SurfaceMesh &mesh, FaceIndex face) {
    const std::vector<Eigen::Vector2f> &uvs = uv0(mesh);
    const std::vector<CornerIndex> corners = mesh.faceCorners(face).collect();
    f64 area = 0.0;
    for (usize corner = 0; corner < corners.size(); ++corner) {
        const Eigen::Vector2d a = uvs[corners[corner].value].cast<f64>();
        const Eigen::Vector2d b = uvs[corners[(corner + 1) % corners.size()].value].cast<f64>();
        area += (a.x() * b.y()) - (b.x() * a.y());
    }
    return area;
}

/// A valid closed manifold of `euler` characteristic and positive volume, whose uv0 lies in the unit square and maps
/// every face with the same winding, so no face straddles a seam backwards.
void expectClosedShape(SurfaceMesh mesh, i64 euler) {
    auto valid = mesh.validate();
    ASSERT_TRUE(valid) << valid.unwrap_err();
    const RadialEdgeAdjacency adjacency = mesh.buildRadialEdgeAdjacency();
    EXPECT_TRUE(adjacency.isManifold());
    for (const EdgeIndex edge : mesh.edges()) {
        EXPECT_EQ(adjacency.edgeFaceCount(edge), 2U) << "edge " << edge.value << " is on a boundary";
    }
    EXPECT_EQ(static_cast<i64>(mesh.pointCount()) - static_cast<i64>(mesh.edgeCount()) +
                  static_cast<i64>(mesh.faceCount()),
              euler);
    EXPECT_GT(signedVolume(mesh), 0.0);
    for (const CornerIndex corner : mesh.corners()) {
        EXPECT_TRUE((uv0(mesh)[corner.value].array() >= 0.0F).all() && (uv0(mesh)[corner.value].array() <= 1.0F).all());
    }
    for (const FaceIndex face : mesh.faces()) {
        EXPECT_GT(uvArea(mesh, face), 0.0) << "face " << face.value;
    }
}

f64 polygonArea(u32 sides, f64 radius) { return 0.5 * sides * radius * radius * std::sin(2.0 * pi / sides); }

TEST(ShapesTest, BoxesAreExact) {
    const SurfaceMesh box = boxMesh({1.0F, 2.0F, 3.0F});
    expectClosedShape(box, 2);
    EXPECT_EQ(box.faceCount(), 6U);
    EXPECT_NEAR(signedVolume(box), 6.0, 1e-5);
}

TEST(ShapesTest, PrismsAndPyramidsHaveTheirPolygonalVolume) {
    const SurfaceMesh cylinder = cylinderMesh(2.0F, 0.5F, 8);
    expectClosedShape(cylinder, 2);
    EXPECT_NEAR(signedVolume(cylinder), polygonArea(8, 0.5) * 2.0, 1e-5);

    const SurfaceMesh cone = coneMesh(2.0F, 3.0F, 6);
    expectClosedShape(cone, 2);
    EXPECT_NEAR(signedVolume(cone), polygonArea(6, 2.0) * 3.0 / 3.0, 1e-4);

    const SurfaceMesh arrow = arrowMesh(0.6F, 0.01F, 0.2F, 0.04F, 8);
    expectClosedShape(arrow, 2);
    EXPECT_NEAR(signedVolume(arrow), (polygonArea(8, 0.01) * 0.6) + (polygonArea(8, 0.04) * 0.2 / 3.0), 1e-8);

    const SurfaceMesh double_arrow = doubleArrowMesh(0.6F, 0.01F, 0.2F, 0.04F, 8);
    expectClosedShape(double_arrow, 2);
    EXPECT_NEAR(signedVolume(double_arrow), (polygonArea(8, 0.01) * 0.6) + (2.0 * polygonArea(8, 0.04) * 0.2 / 3.0),
                1e-8);
}

TEST(ShapesTest, RoundShapesApproachTheirVolume) {
    const SurfaceMesh sphere = sphereMesh(0.5F, 48, 24);
    expectClosedShape(sphere, 2);
    EXPECT_NEAR(signedVolume(sphere), 4.0 / 3.0 * pi * 0.125, 0.01);

    const SurfaceMesh capsule = capsuleMesh(1.0F, 0.25F, 48, 12);
    expectClosedShape(capsule, 2);
    EXPECT_NEAR(signedVolume(capsule), (pi * 0.0625) + (4.0 / 3.0 * pi * 0.015625), 0.01);

    const SurfaceMesh torus = torusMesh(0.4F, 0.6F, 48, 24);
    expectClosedShape(torus, 0);
    EXPECT_NEAR(signedVolume(torus), 2.0 * pi * pi * 0.5 * 0.01, 0.002);
}

TEST(ShapesTest, PolesAreSinglePoints) {
    SurfaceMesh sphere = sphereMesh(1.0F, 8, 4);
    EXPECT_EQ(sphere.pointCount(), (8U * 3U) + 2U);
    const RadialEdgeAdjacency adjacency = sphere.buildRadialEdgeAdjacency();
    for (const PointIndex point : sphere.points()) {
        if (std::abs(std::abs(sphere.positions()[point.value].y()) - 1.0F) < 1e-6F) {
            EXPECT_EQ(adjacency.pointNeighbors(point).size(), 8U);
        }
    }
}

TEST(ShapesTest, PlanesFaceUpWithUvsAcrossThem) {
    const SurfaceMesh plane = planeMesh(4.0F, 2.0F, 4, 2);
    auto valid = plane.validate();
    ASSERT_TRUE(valid) << valid.unwrap_err();
    EXPECT_EQ(plane.faceCount(), 8U);
    const std::vector<Eigen::Vector2f> &uvs = uv0(plane);
    for (const FaceIndex face : plane.faces()) {
        EXPECT_GT(plane.faceNormal(face).y(), 0.0F);
        const std::vector<CornerIndex> corners = plane.faceCorners(face).collect();
        f32 uv_area = 0.0F;
        for (usize corner = 0; corner < corners.size(); ++corner) {
            const Eigen::Vector2f &from = uvs[corners[corner].value];
            const Eigen::Vector2f &to = uvs[corners[(corner + 1) % corners.size()].value];
            uv_area += (from.x() * to.y()) - (to.x() * from.y());
            const Eigen::Vector3f &point = plane.positions()[plane.cornerPoint(corners[corner]).value];
            EXPECT_NEAR(from.x(), (point.x() / 4.0F) + 0.5F, 1e-6F);
            EXPECT_NEAR(from.y(), 0.5F - (point.z() / 2.0F), 1e-6F);
        }
        EXPECT_GT(uv_area, 0.0F) << "the uvs wind against the face";
    }
}

} // namespace
} // namespace vernon::geometry
