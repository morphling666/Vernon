#include "render_scene_ops.h"

#include <gtest/gtest.h>

#include <random>

namespace vernon::render {
namespace {

RenderProxyDesc unitProxy(u32 sections = 1) {
    RenderProxyDesc desc;
    desc.geometry = {0, 1};
    desc.section_materials.assign(sections, MaterialInstanceHandle{0, 1});
    desc.local_bounds = Eigen::AlignedBox3f(Eigen::Vector3f::Constant(-1.0F), Eigen::Vector3f::Constant(1.0F));
    return desc;
}

ProxyTransform translated(f64 x) {
    ProxyTransform transform;
    transform.translation = Eigen::Vector3d(x, 0.0, 0.0);
    return transform;
}

ProxyDirty dirtyOf(const RenderSceneDelta &delta, RenderProxyHandle handle) {
    for (const ProxyUpdate &update : delta.updated) {
        if (update.handle == handle) {
            return update.dirty;
        }
    }
    return ProxyDirty::None;
}

TEST(RenderSceneTest, ReplaysRandomOperationStreams) {
    for (u32 seed = 0; seed < 64; ++seed) {
        std::mt19937 random(seed);
        std::uniform_int_distribution<u32> byte(0, 255);
        std::vector<u8> bytes(16384 + seed * 256);
        for (u8 &value : bytes) {
            value = static_cast<u8>(byte(random));
        }
        testing::RenderSceneOpRunner runner;
        auto result = runner.run(bytes.data(), bytes.size());
        ASSERT_TRUE(result) << "seed " << seed << ": " << result.unwrap_err();
    }
}

TEST(RenderSceneTest, UnpublishedProxyRemovalIsNeverReported) {
    RenderScene scene;
    const RenderProxyHandle handle = scene.add(unitProxy()).unwrap();
    ASSERT_TRUE(scene.remove(handle));
    const RenderSceneDelta delta = scene.consumeDelta();
    EXPECT_TRUE(delta.removed_slots.empty());
    EXPECT_TRUE(delta.updated.empty());
    EXPECT_TRUE(scene.validate());
}

TEST(RenderSceneTest, ReusedSlotReportsRemovalBeforeAddition) {
    RenderScene scene;
    const RenderProxyHandle first = scene.add(unitProxy()).unwrap();
    (void)scene.consumeDelta();
    ASSERT_TRUE(scene.remove(first));
    const RenderProxyHandle second = scene.add(unitProxy()).unwrap();
    EXPECT_EQ(second.index, first.index);
    EXPECT_NE(second.generation, first.generation);
    EXPECT_FALSE(scene.contains(first));

    const RenderSceneDelta delta = scene.consumeDelta();
    ASSERT_EQ(delta.removed_slots, std::vector<u32>{first.index});
    EXPECT_EQ(dirtyOf(delta, second), ProxyDirty::Added);
}

TEST(RenderSceneTest, PreviousTransformSettlesOneFrameAfterMotionStops) {
    RenderScene scene;
    RenderProxyDesc desc = unitProxy();
    desc.transform = translated(1.0);
    const RenderProxyHandle handle = scene.add(desc).unwrap();
    ASSERT_TRUE(scene.setTransform(handle, translated(2.0)));
    EXPECT_EQ(scene.find(handle).unwrap().get().previous_transform, translated(2.0));
    (void)scene.consumeDelta();

    ASSERT_TRUE(scene.setTransform(handle, translated(3.0)));
    ASSERT_TRUE(scene.setTransform(handle, translated(4.0)));
    EXPECT_EQ(scene.find(handle).unwrap().get().previous_transform, translated(2.0));
    EXPECT_EQ(dirtyOf(scene.consumeDelta(), handle), ProxyDirty::Transform);

    const RenderSceneDelta settled = scene.consumeDelta();
    EXPECT_EQ(dirtyOf(settled, handle), ProxyDirty::Transform);
    EXPECT_EQ(scene.find(handle).unwrap().get().previous_transform, translated(4.0));
    EXPECT_TRUE(scene.consumeDelta().updated.empty());
}

TEST(RenderSceneTest, SectionCompactionRepublishesMovedSpans) {
    RenderScene scene;
    const RenderProxyHandle anchor = scene.add(unitProxy(2)).unwrap();
    std::vector<RenderProxyHandle> temporaries;
    for (u32 index = 0; index < 70; ++index) {
        temporaries.push_back(scene.add(unitProxy()).unwrap());
    }
    RenderProxyDesc tail_desc = unitProxy();
    tail_desc.section_materials = {{7, 1}};
    const RenderProxyHandle tail = scene.add(tail_desc).unwrap();
    const u32 tail_first = scene.find(tail).unwrap().get().sections.first;
    (void)scene.consumeDelta();

    for (RenderProxyHandle handle : temporaries) {
        ASSERT_TRUE(scene.remove(handle));
        ASSERT_TRUE(scene.validate());
    }
    EXPECT_LT(scene.find(tail).unwrap().get().sections.first, tail_first);
    const RenderSceneDelta delta = scene.consumeDelta();
    EXPECT_EQ(delta.removed_slots.size(), temporaries.size());
    EXPECT_EQ(dirtyOf(delta, tail), ProxyDirty::Materials);
    EXPECT_EQ(dirtyOf(delta, anchor), ProxyDirty::None);
    const auto material = scene.sectionMaterial(tail, 0);
    ASSERT_TRUE(material);
    EXPECT_EQ(*material, (MaterialInstanceHandle{7, 1}));
}

TEST(RenderSceneTest, WorldBoundsKeepPlanetScalePrecision) {
    ProxyTransform transform;
    transform.translation = Eigen::Vector3d(6378137.25, -6378137.5, 1.0);
    transform.rotation = Eigen::Quaternionf(Eigen::AngleAxisf(0.5F, Eigen::Vector3f::UnitZ()));
    transform.scale = Eigen::Vector3f(2.0F, 1.0F, 1.0F);
    const Eigen::AlignedBox3f local(Eigen::Vector3f(0.0F, 0.0F, 0.0F), Eigen::Vector3f(1.0F, 2.0F, 3.0F));
    const ProxyBounds bounds = computeWorldBounds(local, transform);
    const Eigen::Vector3d center =
        transform.translation +
        (transform.rotation.toRotationMatrix() * transform.scale.asDiagonal() * local.center()).cast<f64>();
    EXPECT_NEAR((bounds.center - center).norm(), 0.0, 1e-6);
    EXPECT_NEAR(bounds.extent.z(), 1.5F, 1e-6F);
}

} // namespace
} // namespace vernon::render
