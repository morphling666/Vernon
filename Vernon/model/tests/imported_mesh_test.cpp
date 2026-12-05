#include "model/import/imported_mesh.h"

#include <gtest/gtest.h>

#include <algorithm>

namespace vernon {
namespace {

using geometry::SurfaceMesh;
namespace attributes = geometry::attributes;

/// A unit square in the xy plane facing +z as two triangles that share no points, as a file splits a uv seam.
ImportedMesh splitSquare() {
    ImportedMesh mesh;
    mesh.points = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    mesh.addFace({{0}, {1}, {2}}, 0);
    mesh.addFace({{3}, {4}, {5}}, 0);
    return mesh;
}

SurfaceMesh describe(const ImportedMesh &mesh) {
    auto described = describeImportedMesh(mesh, "test mesh");
    EXPECT_TRUE(described) << described.unwrap_err();
    SurfaceMesh description = std::move(described).unwrap();
    auto valid = description.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
    return description;
}

TEST(ImportedMeshTest, CoincidentPointsBecomeOnePoint) {
    const SurfaceMesh description = describe(splitSquare());
    EXPECT_EQ(description.pointCount(), 4U);
    EXPECT_EQ(description.faceCount(), 2U);
    EXPECT_EQ(description.edgeCount(), 5U);
}

TEST(ImportedMeshTest, CoincidentPointsWithOtherJointInfluencesStaySplit) {
    ImportedMesh mesh = splitSquare();
    mesh.joints.assign(6, Eigen::Vector4i::Zero());
    mesh.weights.assign(6, Eigen::Vector4f(1, 0, 0, 0));
    mesh.joints[3] = Eigen::Vector4i(1, 0, 0, 0);
    EXPECT_EQ(describe(mesh).pointCount(), 5U);
}

TEST(ImportedMeshTest, CornersWithoutUvsTakeZeroAndMeshesWithoutNormalsHaveNone) {
    ImportedMesh mesh = splitSquare();
    mesh.corners[1].uv = Eigen::Vector2f(1, 0);
    const SurfaceMesh description = describe(mesh);
    EXPECT_FALSE(description.attributes().get(attributes::normal));
    const auto &uvs = description.attributes().get(attributes::uv0).unwrap().get();
    const usize zero = std::count_if(uvs.begin(), uvs.end(), [](const Eigen::Vector2f &uv) { return uv.isZero(); });
    EXPECT_EQ(uvs.size(), 6U);
    EXPECT_EQ(zero, 5U);
}

TEST(ImportedMeshTest, CornersWithoutANormalTakeTheirFaceNormal) {
    ImportedMesh mesh = splitSquare();
    mesh.corners[0].normal = Eigen::Vector3f(0, 0, 2);
    const Eigen::Vector3f tilted = Eigen::Vector3f(1, 0, 1).normalized();
    mesh.corners[1].normal = tilted;
    const SurfaceMesh description = describe(mesh);
    const auto &normals = description.attributes().get(attributes::normal).unwrap().get();
    usize tilted_corners = 0;
    for (const Eigen::Vector3f &normal : normals) {
        if (normal.isApprox(tilted)) {
            ++tilted_corners;
        } else {
            EXPECT_TRUE(normal.isApprox(Eigen::Vector3f::UnitZ())) << normal.transpose();
        }
    }
    EXPECT_EQ(normals.size(), 6U);
    EXPECT_EQ(tilted_corners, 1U);
}

TEST(ImportedMeshTest, FacesRepeatingAPointAreDropped) {
    ImportedMesh mesh = splitSquare();
    mesh.addFace({{0}, {1}, {0}}, 0);
    mesh.addFace({{0}, {1}}, 0);
    EXPECT_EQ(describe(mesh).faceCount(), 2U);
}

TEST(ImportedMeshTest, SlotsAndTheirNamesFollowTheFaces) {
    ImportedMesh mesh = splitSquare();
    mesh.face_slots[1] = 1;
    mesh.slot_names = {"wood", "glass"};
    const SurfaceMesh description = describe(mesh);
    EXPECT_EQ(geometry::materialSlotNames(description.attributes()), mesh.slot_names);
    std::vector<u32> drawn = description.attributes().get(attributes::material_slot).unwrap().get();
    std::sort(drawn.begin(), drawn.end());
    EXPECT_EQ(drawn, (std::vector<u32>{0, 1}));
}

TEST(ImportedMeshTest, RejectsCornersPastThePointsAndPartialJointInfluences) {
    ImportedMesh past = splitSquare();
    past.addFace({{0}, {1}, {6}}, 0);
    EXPECT_FALSE(describeImportedMesh(past, "past"));

    ImportedMesh partial = splitSquare();
    partial.joints.assign(5, Eigen::Vector4i::Zero());
    partial.weights.assign(5, Eigen::Vector4f(1, 0, 0, 0));
    EXPECT_FALSE(describeImportedMesh(partial, "partial"));
}

} // namespace
} // namespace vernon
