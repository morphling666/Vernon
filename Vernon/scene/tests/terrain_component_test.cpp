#include "scene/object.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

std::shared_ptr<const render::TerrainPatch> flatPatch(u32 resolution, f32 height) {
    render::TerrainPatch patch;
    patch.extent = 0.01;
    patch.radius = 1000.0;
    patch.resolution = resolution;
    patch.heights.assign(static_cast<usize>(resolution + 1) * (resolution + 1), height);
    patch.layer_weights.assign(static_cast<usize>(resolution) * resolution, {0, 0, 0, 0});
    return std::make_shared<const render::TerrainPatch>(std::move(patch));
}

TEST(TerrainComponentTest, PatchesAreRevisionsOfOneResourceAndAnInvalidOneKeepsTheCurrent) {
    TerrainComponent component;
    EXPECT_EQ(component.patch(), nullptr);
    const auto first = flatPatch(4, 0.0F);
    ASSERT_TRUE(component.setPatch(first));
    const MeshHandle resource = component.mesh();
    const u64 revision = resource.row().unwrap().get().revision;
    EXPECT_EQ(component.patch(), first);
    EXPECT_EQ(resource.row().unwrap().get().value.kind, render::GeometryKind::Terrain);

    EXPECT_FALSE(component.setPatch(flatPatch(0, 0.0F)));
    EXPECT_EQ(component.patch(), first);
    EXPECT_EQ(component.mesh().row().unwrap().get().revision, revision);

    const auto second = flatPatch(8, 2.0F);
    ASSERT_TRUE(component.setPatch(second));
    EXPECT_EQ(component.mesh(), resource);
    EXPECT_GT(component.mesh().row().unwrap().get().revision, revision);
    EXPECT_EQ(component.patch(), second);
}

TEST(TerrainComponentTest, ObjectsBoundTheirPatchesWhereTheirFramesPlaceThem) {
    Object object;
    auto *component = object.addGeometryComponent<TerrainComponent>("terrain");
    const auto patch = flatPatch(4, 3.0F);
    ASSERT_TRUE(component->setPatch(patch));
    object.translate({5.0F, 0.0F, 0.0F});

    const Eigen::AlignedBox3f local = render::terrainPatchBounds(*patch);
    const geometry::AxisAlignedBound3f bounds = object.getAxisAlignedBound();
    const Eigen::Vector3f offset(5.0F, 0.0F, 0.0F);
    EXPECT_TRUE(bounds.minVertex().isApprox(local.min() + offset)) << bounds.minVertex().transpose();
    EXPECT_TRUE(bounds.maxVertex().isApprox(local.max() + offset)) << bounds.maxVertex().transpose();
    EXPECT_TRUE(object.center().isApprox(local.center() + offset));
}

} // namespace
} // namespace vernon
