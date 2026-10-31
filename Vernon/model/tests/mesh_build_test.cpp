#include "geometry/algorithm/compute_normals.h"
#include "geometry/algorithm/generate_tangents.h"
#include "geometry/algorithm/unwrap_uvs.h"
#include "geometry/tests/mesh_fixtures.h"
#include "model/mesh_build.h"
#include "render/scene/mesh_geometry.h"

#include <gtest/gtest.h>

#include <algorithm>

namespace vernon {
namespace {

using geometry::CornerIndex;
using geometry::FaceIndex;
using geometry::MeshOperatorRegistry;
using geometry::SurfaceMesh;
using geometry::fixtures::grid;
namespace attributes = geometry::attributes;

MeshOperatorRegistry operators(bool with_uvs = true) {
    MeshOperatorRegistry registry;
    registry.add(std::make_shared<geometry::ComputeNormals>(0.5F)).expect("ComputeNormals has no rival");
    registry.add(std::make_shared<geometry::GenerateTangents>()).expect("GenerateTangents has no rival");
    if (with_uvs) {
        registry.add(std::make_shared<geometry::UnwrapUVs>()).expect("UnwrapUVs has no rival");
    }
    return registry;
}

/// Normal, uv0 and tangent on every corner, each a function of the corner's point alone.
void addPointwiseCorners(SurfaceMesh &mesh) {
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector2f> uvs;
    std::vector<Eigen::Vector4f> tangents;
    for (const CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f &position = mesh.positions()[mesh.cornerPoint(corner).value];
        normals.push_back(position.normalized());
        uvs.push_back(position.head<2>());
        tangents.emplace_back(position.z(), 1.0F, 0.0F, 1.0F);
    }
    mesh.attributes().writable(attributes::normal).expect("a fresh attribute").get() = std::move(normals);
    mesh.attributes().writable(attributes::uv0).expect("a fresh attribute").get() = std::move(uvs);
    mesh.attributes().writable(attributes::tangent).expect("a fresh attribute").get() = std::move(tangents);
}

void addSkin(SurfaceMesh &mesh, const Eigen::Vector4i &joints, const Eigen::Vector4f &weights) {
    mesh.attributes().add(attributes::joint_indices, joints).expect("a fresh attribute");
    mesh.attributes().add(attributes::joint_weights, weights).expect("a fresh attribute");
}

usize distinct(std::vector<u32> indices) {
    std::sort(indices.begin(), indices.end());
    return static_cast<usize>(std::unique(indices.begin(), indices.end()) - indices.begin());
}

render::Geometry geometryOf(const render::GeometryDesc &desc) {
    auto geometry = render::makeGeometry(desc);
    EXPECT_TRUE(geometry) << geometry.unwrap_err();
    return geometry ? std::move(geometry).unwrap() : render::Geometry{};
}

const render::MeshPayload &payloadOf(const render::Geometry &geometry) {
    return geometry.payloadAs<render::MeshPayload>().expect("a mesh kind derives a MeshPayload").get();
}

TEST(MeshBuildTest, CreasesSplitTheCornersOfACube) {
    SurfaceMesh cube = geometry::fixtures::cube();
    auto &uvs = cube.attributes().writable(attributes::uv0).expect("a fresh attribute").get();
    for (const FaceIndex face : cube.faces()) {
        const std::vector<CornerIndex> corners = cube.faceCorners(face).collect();
        for (usize corner = 0; corner < corners.size(); ++corner) {
            uvs[corners[corner].value] =
                Eigen::Vector2f(static_cast<f32>(corner == 1 || corner == 2), static_cast<f32>(corner >= 2));
        }
    }

    auto built = buildMesh(cube, operators(false));

    ASSERT_TRUE(built) << built.unwrap_err();
    EXPECT_EQ(built.unwrap().kind, render::staticMeshKind());
    const render::Geometry geometry = geometryOf(built.unwrap());
    EXPECT_EQ(distinct(payloadOf(geometry).indices), 24U);
    EXPECT_EQ(payloadOf(geometry).indices.size(), 36U);
    EXPECT_EQ(geometry.sections, (std::vector<render::GeometrySection>{{0, 36, 0}}));
    EXPECT_FALSE(cube.attributes().has(attributes::normal.name));
}

TEST(MeshBuildTest, EqualCornersShareOneVertexPerPoint) {
    SurfaceMesh face = geometry::fixtures::loadTestObj("nefertiti_face/Nefertiti_face.obj");
    addPointwiseCorners(face);
    usize triangles = 0;
    for (const FaceIndex polygon : face.faces()) {
        triangles += face.faceTriangles(polygon).size();
    }

    auto built = buildMesh(face, MeshOperatorRegistry());

    ASSERT_TRUE(built) << built.unwrap_err();
    const render::Geometry geometry = geometryOf(built.unwrap());
    EXPECT_EQ(distinct(payloadOf(geometry).indices), face.pointCount());
    EXPECT_EQ(payloadOf(geometry).indices.size(), 3 * triangles);
}

TEST(MeshBuildTest, MaterialSlotsBecomeAscendingSections) {
    SurfaceMesh mesh = grid(2);
    auto &slots = mesh.attributes().writable(attributes::material_slot).expect("a fresh attribute").get();
    for (const FaceIndex face : mesh.faces()) {
        slots[face.value] = face.value % 2 == 1 ? 2 : 5;
    }

    auto built = buildMesh(mesh, operators(), render::GeometryUsage::Dynamic);

    ASSERT_TRUE(built) << built.unwrap_err();
    const render::Geometry geometry = geometryOf(built.unwrap());
    EXPECT_EQ(geometry.sections, (std::vector<render::GeometrySection>{{0, 12, 2}, {12, 12, 5}}));
    EXPECT_EQ(geometry.usage, render::GeometryUsage::Dynamic);
}

TEST(MeshBuildTest, JointWeightsAreDividedByTheirSum) {
    SurfaceMesh mesh = grid(1);
    addSkin(mesh, Eigen::Vector4i(3, 1, 0, 0), Eigen::Vector4f(2.0F, 6.0F, 0.0F, 0.0F));

    auto built = buildMesh(mesh, operators());

    ASSERT_TRUE(built) << built.unwrap_err();
    ASSERT_EQ(built.unwrap().kind, render::skinnedMeshKind());
    const render::Geometry geometry = geometryOf(built.unwrap());
    const SurfaceMesh &skinned = *render::geometryMesh(geometry);
    for (const Eigen::Vector4i &joints : skinned.attributes().get(attributes::joint_indices)->get()) {
        EXPECT_EQ(joints, Eigen::Vector4i(3, 1, 0, 0));
    }
    for (const Eigen::Vector4f &weights : skinned.attributes().get(attributes::joint_weights)->get()) {
        EXPECT_FLOAT_EQ(weights[0], 0.25F);
        EXPECT_FLOAT_EQ(weights[1], 0.75F);
    }
    EXPECT_EQ(mesh.attributes().get(attributes::joint_weights)->get().front(), Eigen::Vector4f(2.0F, 6.0F, 0.0F, 0.0F));
    EXPECT_EQ(payloadOf(geometry).jointCount(), 4U);
}

TEST(MeshBuildTest, RejectsInvalidJointInfluences) {
    SurfaceMesh weights_only = grid(1);
    weights_only.attributes()
        .add(attributes::joint_weights, Eigen::Vector4f(1.0F, 0.0F, 0.0F, 0.0F))
        .expect("a fresh attribute");
    SurfaceMesh negative_weight = grid(1);
    addSkin(negative_weight, Eigen::Vector4i(0, 1, 0, 0), Eigen::Vector4f(1.5F, -0.5F, 0.0F, 0.0F));
    SurfaceMesh no_weight = grid(1);
    addSkin(no_weight, Eigen::Vector4i(0, 1, 0, 0), Eigen::Vector4f::Zero());
    for (const SurfaceMesh &mesh : {weights_only, negative_weight, no_weight}) {
        EXPECT_FALSE(buildMesh(mesh, operators()));
    }

    // Joint indices are checked where the geometry is made.
    SurfaceMesh negative_joint = grid(1);
    addSkin(negative_joint, Eigen::Vector4i(-1, 0, 0, 0), Eigen::Vector4f(1.0F, 0.0F, 0.0F, 0.0F));
    auto built = buildMesh(negative_joint, operators());
    ASSERT_TRUE(built) << built.unwrap_err();
    EXPECT_FALSE(render::makeGeometry(built.unwrap()));
}

TEST(MeshBuildTest, NamesTheAttributeNobodyProducesAndWhoNeedsIt) {
    auto built = buildMesh(grid(1), operators(false));

    ASSERT_FALSE(built);
    EXPECT_NE(built.unwrap_err().find("uv0"), std::string::npos) << built.unwrap_err();
    EXPECT_NE(built.unwrap_err().find("StaticMesh geometry"), std::string::npos) << built.unwrap_err();
}

TEST(MeshBuildTest, RejectsAttributesOfAnotherElementType) {
    SurfaceMesh mesh = grid(1);
    mesh.attributes()
        .add<Eigen::Vector3f>(attributes::uv0.name, geometry::AttributeDomain::Corner)
        .expect("a fresh attribute");

    auto built = buildMesh(mesh, operators(false));

    ASSERT_FALSE(built);
    EXPECT_NE(built.unwrap_err().find("uv0"), std::string::npos) << built.unwrap_err();
}

TEST(MeshBuildTest, AMeshWithoutFacesHasNoGeometry) {
    SurfaceMesh mesh;
    mesh.addPoint();
    addPointwiseCorners(mesh);

    auto built = buildMesh(mesh, MeshOperatorRegistry());

    ASSERT_TRUE(built) << built.unwrap_err();
    auto geometry = render::makeGeometry(built.unwrap());
    ASSERT_FALSE(geometry);
    EXPECT_NE(geometry.unwrap_err().find("with faces"), std::string::npos) << geometry.unwrap_err();
}

} // namespace
} // namespace vernon
