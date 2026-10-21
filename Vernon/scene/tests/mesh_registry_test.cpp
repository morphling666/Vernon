#include "mesh_registry_ops.h"

#include <gtest/gtest.h>

#include <random>

namespace vernon {
namespace {

using render::GeometryUsage;
using render::testing::triangleGeometry;

const MeshRegistry::Row &rowOf(const MeshRegistry &registry, const MeshHandle &mesh) {
    return registry.find(mesh).unwrap().get();
}

TEST(MeshRegistryTest, TheLastHandleReleasesTheResource) {
    MeshRegistry registry;
    MeshHandle first = registry.add(triangleGeometry(0.0F)).unwrap();
    EXPECT_EQ(registry.size(), 1U);
    {
        const MeshHandle copy = first;
        MeshHandle assigned;
        assigned = copy;
        first = MeshHandle();
        EXPECT_FALSE(first.valid());
        EXPECT_EQ(assigned, copy);
        EXPECT_EQ(rowOf(registry, assigned).value.bounds.min(), Eigen::Vector3f::Zero());
        ASSERT_TRUE(registry.validate());
    }
    EXPECT_EQ(registry.size(), 0U);
    ASSERT_TRUE(registry.validate());

    const MeshHandle reused = registry.add(triangleGeometry(1.0F)).unwrap();
    const MeshHandle other = registry.add(triangleGeometry(2.0F)).unwrap();
    EXPECT_NE(reused, other);
    EXPECT_EQ(registry.size(), 2U);
    EXPECT_TRUE(registry.validate());
}

TEST(MeshRegistryTest, MovesAndSelfAssignmentKeepOneReference) {
    MeshRegistry registry;
    MeshHandle handle = registry.add(triangleGeometry(0.0F)).unwrap();
    MeshHandle &alias = handle;
    handle = alias;
    handle = std::move(alias);
    ASSERT_TRUE(handle.valid());

    MeshHandle moved(std::move(handle));
    EXPECT_FALSE(handle.valid());
    EXPECT_FALSE(registry.find(handle));
    MeshHandle target = registry.add(triangleGeometry(1.0F)).unwrap();
    target = std::move(moved);
    EXPECT_FALSE(moved.valid());
    EXPECT_EQ(registry.size(), 1U);
    ASSERT_TRUE(registry.validate());

    target = MeshHandle();
    EXPECT_EQ(registry.size(), 0U);
    EXPECT_TRUE(registry.validate());
}

TEST(MeshRegistryTest, HandlesMayOutliveTheirRegistry) {
    MeshHandle survivor;
    {
        MeshRegistry registry;
        survivor = registry.add(triangleGeometry(0.0F)).unwrap();
    }
    EXPECT_TRUE(survivor.valid());
    MeshHandle copy = survivor;
    survivor = MeshHandle();
    copy = MeshHandle();
}

TEST(MeshRegistryTest, SetReplacesTheResourceUnderANewRevision) {
    MeshRegistry registry;
    const MeshHandle handle = registry.add(triangleGeometry(0.0F)).unwrap();
    const u64 added = rowOf(registry, handle).revision;

    // A second face on the far point, in another material slot.
    geometry::SurfaceMesh two_slots = render::testing::triangleMesh(2.0F);
    two_slots.addFace({geometry::PointIndex(1), geometry::PointIndex(3), geometry::PointIndex(2)})
        .expect("the points are distinct");
    two_slots.attributes().writable(geometry::attributes::material_slot).expect("a face column").get() = {1, 4};
    const render::GeometryDesc desc{
        render::GeometryKind::StaticMesh,
        std::make_shared<const geometry::SurfaceMesh>(render::testing::withCornerColumns(std::move(two_slots)))};
    ASSERT_TRUE(registry.set(handle, desc));
    const MeshRegistry::Row &row = rowOf(registry, handle);
    EXPECT_GT(row.revision, added);
    EXPECT_EQ(row.value.sections, (std::vector<render::GeometrySection>{{0, 3, 1}, {3, 3, 4}}));
    EXPECT_EQ(row.value.bounds.min(), Eigen::Vector3f(2.0F, 0.0F, 0.0F));

    const u64 replaced = row.revision;
    EXPECT_FALSE(registry.set(handle, triangleGeometry(0.0F, GeometryUsage::Dynamic)));
    EXPECT_EQ(rowOf(registry, handle).revision, replaced);
    EXPECT_TRUE(registry.validate());
}

TEST(MeshRegistryTest, WritesKeepTheRevisionOfADynamicResource) {
    MeshRegistry registry;
    const MeshHandle still = registry.add(triangleGeometry(0.0F)).unwrap();
    const MeshHandle dynamic = registry.add(triangleGeometry(0.0F, GeometryUsage::Dynamic)).unwrap();
    const u64 revision = rowOf(registry, dynamic).revision;

    EXPECT_FALSE(registry.write(still, triangleGeometry(3.0F).mesh));
    ASSERT_TRUE(registry.write(dynamic, triangleGeometry(3.0F).mesh));
    const MeshRegistry::Row &row = rowOf(registry, dynamic);
    EXPECT_EQ(row.revision, revision);
    EXPECT_EQ(row.value.writes, 1U);
    EXPECT_EQ(row.value.bounds.min(), Eigen::Vector3f(3.0F, 0.0F, 0.0F));

    EXPECT_FALSE(registry.write(dynamic, render::testing::regrownMesh(render::testing::triangleMesh(0.0F))));
    EXPECT_EQ(rowOf(registry, dynamic).value.writes, 1U);
    EXPECT_TRUE(registry.validate());
}

TEST(MeshRegistryTest, RejectsHandlesOfAnotherRegistry) {
    MeshRegistry registry;
    MeshRegistry other;
    const MeshHandle mine = registry.add(triangleGeometry(0.0F, GeometryUsage::Dynamic)).unwrap();
    const MeshHandle theirs = other.add(triangleGeometry(0.0F, GeometryUsage::Dynamic)).unwrap();
    ASSERT_EQ(mine.id(), theirs.id());

    EXPECT_FALSE(registry.find(theirs));
    EXPECT_FALSE(registry.set(theirs, triangleGeometry(1.0F, GeometryUsage::Dynamic)));
    EXPECT_FALSE(registry.write(theirs, triangleGeometry(1.0F).mesh));
    EXPECT_FALSE(registry.find(MeshHandle()));
    EXPECT_EQ(rowOf(registry, mine).value.bounds.min(), Eigen::Vector3f::Zero());
    EXPECT_TRUE(registry.validate());
}

TEST(MeshRegistryTest, ReplaysRandomOperationStreams) {
    for (u32 seed = 0; seed < 64; ++seed) {
        std::mt19937 random(seed);
        std::uniform_int_distribution<u32> byte(0, 255);
        std::vector<u8> bytes(16384 + seed * 256);
        for (u8 &value : bytes) {
            value = static_cast<u8>(byte(random));
        }
        testing::MeshRegistryOpRunner runner;
        auto result = runner.run(bytes.data(), bytes.size());
        ASSERT_TRUE(result) << "seed " << seed << ": " << result.unwrap_err();
    }
}

} // namespace
} // namespace vernon
