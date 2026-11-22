#include "physics/deformable_colliders.h"

#include "geometry/common/sdf_shape.h"
#include "geometry/surface_mesh/shapes.h"

#include <gtest/gtest.h>

#include <map>

using namespace vernon;
using namespace vernon::physics;

namespace {

/// Every edge joins two triangles that wind it opposite ways, and every triangle faces away from the centroid.
void expectClosedOutward(const ColliderMesh &mesh) {
    std::map<std::pair<u32, u32>, int> edges;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d &vertex : mesh.vertices) {
        centroid += vertex / static_cast<f64>(mesh.vertices.size());
    }
    for (const std::array<u32, 3> &t : mesh.triangles) {
        for (usize k = 0; k < 3; ++k) {
            ++edges[{t[k], t[(k + 1) % 3]}];
        }
        const Eigen::Vector3d &a = mesh.vertices[t[0]];
        const Eigen::Vector3d normal = (mesh.vertices[t[1]] - a).cross(mesh.vertices[t[2]] - a);
        EXPECT_GT(normal.dot(a - centroid), 0.0);
    }
    for (const auto &[edge, count] : edges) {
        EXPECT_EQ(count, 1);
        EXPECT_EQ(edges.count({edge.second, edge.first}), 1U);
    }
}

const ColliderCapacity spare{4, 400, 800, 1600, 4800, 3};

} // namespace

TEST(DeformableCollidersTest, ABoxIsItsTwelveOutwardTriangles) {
    const auto mesh = colliderMesh(geometry::Box3f(Eigen::Vector3f(0.2f, 0.4f, 0.6f)));
    ASSERT_TRUE(mesh);
    EXPECT_EQ(mesh.unwrap().vertices.size(), 8U);
    EXPECT_EQ(mesh.unwrap().triangles.size(), 12U);
    EXPECT_LT((mesh.unwrap().vertices[5] - Eigen::Vector3d(0.1, -0.2, 0.3)).norm(), 1e-6) << "corner 4 x + 2 y + z";
    expectClosedOutward(mesh.unwrap());
}

TEST(DeformableCollidersTest, ARoundedShapeLiesOnItsSurfaceWithinTheSag) {
    const f64 radius = 0.25;
    const auto sphere = colliderMesh(geometry::Sphere3f(static_cast<f32>(radius)));
    ASSERT_TRUE(sphere);
    expectClosedOutward(sphere.unwrap());
    for (const Eigen::Vector3d &vertex : sphere.unwrap().vertices) {
        EXPECT_NEAR(vertex.norm(), radius, 1e-6);
    }
    for (const std::array<u32, 3> &t : sphere.unwrap().triangles) {
        const Eigen::Vector3d center =
            (sphere.unwrap().vertices[t[0]] + sphere.unwrap().vertices[t[1]] + sphere.unwrap().vertices[t[2]]) / 3.0;
        EXPECT_GE(center.norm(), radius * (1.0 - rounded_sag) - 1e-9);
    }
    const auto capsule = colliderMesh(geometry::Capsule3f(0.4f, 0.1f));
    ASSERT_TRUE(capsule);
    expectClosedOutward(capsule.unwrap());
    f64 top = 0.0;
    for (const Eigen::Vector3d &vertex : capsule.unwrap().vertices) {
        top = std::max(top, vertex.z());
    }
    EXPECT_NEAR(top, 0.3, 1e-6) << "half the segment and the radius";
}

TEST(DeformableCollidersTest, APlaneIsTheGroundNotAMesh) {
    EXPECT_TRUE(colliderMesh(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ())).is_err());
}

TEST(DeformableCollidersTest, ASignedDistanceShapeIsItsClosedMeshNearTheRegion) {
    const geometry::SdfShape shape = geometry::SdfShape::cook(geometry::boxMesh(Eigen::Vector3f(0.4f, 0.2f, 0.2f)), 16)
                                         .expect("a box's signed distance shape");
    const auto whole = colliderMesh(shape);
    ASSERT_TRUE(whole);
    expectClosedOutward(whole.unwrap());
    const auto near = colliderMesh(
        shape, geometry::AxisAlignedBound3d(Eigen::Vector3d(0.15, -0.05, -0.05), Eigen::Vector3d(0.5, 0.05, 0.05)));
    ASSERT_TRUE(near);
    EXPECT_GT(near.unwrap().triangles.size(), 0U);
    EXPECT_LT(near.unwrap().triangles.size(), whole.unwrap().triangles.size());
    for (const Eigen::Vector3d &vertex : near.unwrap().vertices) {
        EXPECT_GT(vertex.x(), 0.0) << "only the +x end's triangles meet the region";
    }
}

TEST(DeformableCollidersTest, TablesFillTheirCapacityAndPadTheSlotsPastTheLiveOnes) {
    const ColliderMesh box = colliderMesh(geometry::Box3f(Eigen::Vector3f::Ones())).unwrap();
    const ColliderMesh ball = colliderMesh(geometry::Sphere3f(0.5f)).unwrap();
    const auto tables = colliderTables({&box, &ball}, {{1}}, spare);
    ASSERT_TRUE(tables);
    const ColliderTables &t = tables.unwrap();
    const auto valid = t.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
    EXPECT_EQ(t.colliders, 2U);
    EXPECT_EQ(t.bodies, 1U);
    EXPECT_EQ(t.roots[0], 0);
    EXPECT_EQ(t.roots[1], 23) << "a box's tree has 2 * 12 - 1 nodes";
    EXPECT_EQ(t.roots[2], 23);
    EXPECT_EQ(t.roots[4], t.roots[5]) << "an empty slot has an empty tree";
    EXPECT_EQ(t.neighbor_offsets.size(), spare.vertices + 1U);
    EXPECT_EQ(t.body_offsets, (std::vector<i32>{0, 1, 1, 1}));
    EXPECT_EQ(t.body_members[0], 1);

    const auto none = colliderTables({}, {}, spare);
    ASSERT_TRUE(none);
    EXPECT_TRUE(none.unwrap().validate());
}

TEST(DeformableCollidersTest, TablesRefuseWhatExceedsTheCapacityOrSharesACollider) {
    const ColliderMesh box = colliderMesh(geometry::Box3f(Eigen::Vector3f::Ones())).unwrap();
    const ColliderCapacity small{1, 8, 12, 24, 72, 1};
    EXPECT_TRUE(colliderTables({&box}, {}, small));
    EXPECT_TRUE(colliderTables({&box, &box}, {}, small).is_err());
    EXPECT_TRUE(colliderTables({&box}, {{0}, {0}}, spare).is_err());
    EXPECT_TRUE(colliderTables({&box}, {{1}}, spare).is_err());
}
