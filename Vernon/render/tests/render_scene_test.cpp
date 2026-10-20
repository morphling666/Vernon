#include "render/scene/geometry_table.h"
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

GeometryDesc triangleGeometry(f32 x) {
    auto mesh = std::make_shared<StaticMeshData>();
    mesh->positions = {x, 0, 0, x + 1, 0, 0, x, 1, 0, 9, 9, 9};
    mesh->normals.assign(12, 0.0F);
    mesh->uvs.assign(8, 0.0F);
    mesh->indices = {0, 1, 2};
    GeometryDesc desc;
    desc.sections = {{0, 3, 0}};
    EXPECT_TRUE(generateTangents(*mesh, desc.sections));
    desc.mesh = std::move(mesh);
    return desc;
}

TEST(GeometryTableTest, RevisionsChangeWithContentAndSlotReuse) {
    GeometryTable table;
    auto first = table.add(triangleGeometry(0.0F));
    ASSERT_TRUE(first) << first.unwrap_err();
    const u64 added = table.find(first.unwrap()).unwrap().get().revision;
    ASSERT_TRUE(table.set(first.unwrap(), triangleGeometry(2.0F)));
    const u64 replaced = table.find(first.unwrap()).unwrap().get().revision;
    EXPECT_GT(replaced, added);

    ASSERT_TRUE(table.remove(first.unwrap()));
    auto reused = table.add(triangleGeometry(0.0F));
    ASSERT_TRUE(reused) << reused.unwrap_err();
    EXPECT_EQ(reused.unwrap().index, first.unwrap().index);
    EXPECT_NE(reused.unwrap(), first.unwrap());
    EXPECT_GT(table.find(reused.unwrap()).unwrap().get().revision, replaced);
    EXPECT_FALSE(table.find(first.unwrap()));
    EXPECT_TRUE(table.validate());
}

TEST(GeometryTableTest, BoundsCoverOnlyReferencedVertices) {
    GeometryTable table;
    auto handle = table.add(triangleGeometry(1.0F));
    ASSERT_TRUE(handle) << handle.unwrap_err();
    const Eigen::AlignedBox3f &bounds = table.find(handle.unwrap()).unwrap().get().value.bounds;
    EXPECT_EQ(bounds.min(), Eigen::Vector3f(1.0F, 0.0F, 0.0F));
    EXPECT_EQ(bounds.max(), Eigen::Vector3f(2.0F, 1.0F, 0.0F));
}

TEST(GeometryTableTest, RejectsSectionsOutsideTheStreams) {
    GeometryTable table;
    GeometryDesc past_indices = triangleGeometry(0.0F);
    past_indices.sections = {{3, 3, 0}};
    GeometryDesc past_vertices = triangleGeometry(0.0F);
    past_vertices.sections = {{0, 3, 2}};
    for (const GeometryDesc &desc : {past_indices, past_vertices}) {
        EXPECT_FALSE(table.add(desc));
    }
    EXPECT_EQ(table.size(), 0U);
}

TEST(GeometryTableTest, TangentsFollowTheUvFrameOfEachSection) {
    // The same triangle twice, the second section with u mirrored, plus a vertex no section draws.
    StaticMeshData mesh;
    mesh.positions = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 5, 5, 5};
    mesh.normals = {0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 0};
    mesh.uvs = {0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 1, 1, 0, 0};
    mesh.indices = {0, 1, 2, 0, 1, 2};
    const std::vector<GeometrySection> sections = {{0, 3, 0}, {3, 3, 3}};
    ASSERT_TRUE(generateTangents(mesh, sections));
    ASSERT_EQ(mesh.tangents.size(), 28U);
    const auto tangent = [&](usize vertex) {
        return Eigen::Vector4f(mesh.tangents[vertex * 4], mesh.tangents[(vertex * 4) + 1],
                               mesh.tangents[(vertex * 4) + 2], mesh.tangents[(vertex * 4) + 3]);
    };
    for (usize vertex = 0; vertex < 3; ++vertex) {
        EXPECT_TRUE(tangent(vertex).isApprox(Eigen::Vector4f(1, 0, 0, 1))) << tangent(vertex).transpose();
        EXPECT_TRUE(tangent(vertex + 3).isApprox(Eigen::Vector4f(-1, 0, 0, -1))) << tangent(vertex + 3).transpose();
    }
    const Eigen::Vector4f undrawn = tangent(6);
    EXPECT_NEAR(undrawn.head<3>().norm(), 1.0F, 1e-6F);
    EXPECT_NEAR(undrawn.y(), 0.0F, 1e-6F);
    EXPECT_EQ(std::abs(undrawn.w()), 1.0F);

    GeometryTable table;
    EXPECT_TRUE(table.add({GeometryKind::StaticMesh, std::make_shared<StaticMeshData>(mesh), sections}));
    auto missing = std::make_shared<StaticMeshData>(mesh);
    missing->tangents.clear();
    auto unsigned_frame = std::make_shared<StaticMeshData>(mesh);
    unsigned_frame->tangents[3] = 0.5F;
    for (const auto &broken : {missing, unsigned_frame}) {
        EXPECT_FALSE(table.add({GeometryKind::StaticMesh, broken, sections}));
    }
}

/// The triangle of `triangleGeometry(0)` weighted to joints 2, {0, 2} and 0; the undrawn fourth vertex to joint 5.
/// Unused influences name joint 1 with weight zero.
GeometryDesc skinnedTriangle() {
    GeometryDesc desc = triangleGeometry(0.0F);
    desc.kind = GeometryKind::SkinnedMesh;
    auto skin = std::make_shared<SkinStreams>();
    skin->joints = {2, 1, 1, 1, 0, 2, 1, 1, 0, 1, 1, 1, 5, 1, 1, 1};
    skin->weights = {1, 0, 0, 0, 0.5F, 0.5F, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};
    desc.skin = std::move(skin);
    return desc;
}

std::shared_ptr<const SkinPose> translatedJoints(const std::vector<Eigen::Vector3f> &offsets) {
    auto pose = std::make_shared<SkinPose>();
    for (const Eigen::Vector3f &offset : offsets) {
        const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> bone = Eigen::Affine3f(Eigen::Translation3f(offset)).matrix();
        pose->bones.insert(pose->bones.end(), bone.data(), bone.data() + 16);
    }
    return pose;
}

TEST(GeometryTableTest, SkinnedRowsBoundTheDrawnVerticesOfEachJoint) {
    GeometryTable table;
    auto handle = table.add(skinnedTriangle());
    ASSERT_TRUE(handle) << handle.unwrap_err();
    const Geometry &geometry = table.find(handle.unwrap()).unwrap().get().value;
    ASSERT_EQ(geometry.jointCount(), 3U);
    EXPECT_EQ(geometry.joint_bounds[0].min(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(geometry.joint_bounds[0].max(), Eigen::Vector3f(1.0F, 1.0F, 0.0F));
    EXPECT_TRUE(geometry.joint_bounds[1].isEmpty());
    EXPECT_EQ(geometry.joint_bounds[2].min(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(geometry.joint_bounds[2].max(), Eigen::Vector3f(1.0F, 0.0F, 0.0F));
    EXPECT_TRUE(table.validate());

    // Joint 1 weights nothing, so its far-away matrix must not widen the bounds.
    auto posed = posedBounds(geometry, *translatedJoints({{10, 0, 0}, {0, 100, 0}, {0, 0, 0}}));
    ASSERT_TRUE(posed) << posed.unwrap_err();
    EXPECT_EQ(posed.unwrap().min(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(posed.unwrap().max(), Eigen::Vector3f(11.0F, 1.0F, 0.0F));
    EXPECT_FALSE(posedBounds(geometry, *translatedJoints({{0, 0, 0}, {0, 0, 0}})));
    auto still = table.add(triangleGeometry(0.0F));
    ASSERT_TRUE(still) << still.unwrap_err();
    EXPECT_FALSE(posedBounds(table.find(still.unwrap()).unwrap().get().value, *translatedJoints({{0, 0, 0}})));
}

TEST(GeometryTableTest, SkinStreamsNeedTheSkinnedKindAndConvexWeights) {
    GeometryTable table;
    GeometryDesc unskinned = skinnedTriangle();
    unskinned.skin = nullptr;
    GeometryDesc static_with_skin = skinnedTriangle();
    static_with_skin.kind = GeometryKind::StaticMesh;
    GeometryDesc heavy = skinnedTriangle();
    auto heavy_skin = std::make_shared<SkinStreams>(*heavy.skin);
    heavy_skin->weights[1] = 0.25F;
    heavy.skin = heavy_skin;
    GeometryDesc negative = skinnedTriangle();
    auto negative_skin = std::make_shared<SkinStreams>(*negative.skin);
    negative_skin->weights[4] = 1.5F;
    negative_skin->weights[5] = -0.5F;
    negative.skin = negative_skin;
    GeometryDesc short_rows = skinnedTriangle();
    auto short_skin = std::make_shared<SkinStreams>(*short_rows.skin);
    short_skin->joints.resize(12);
    short_rows.skin = short_skin;
    for (const GeometryDesc &desc : {unskinned, static_with_skin, heavy, negative, short_rows}) {
        EXPECT_FALSE(table.add(desc));
    }
    EXPECT_EQ(table.size(), 0U);
}

TEST(RenderSceneTest, PosesMoveTheBoundsAndPublishOnlyThePose) {
    RenderScene scene;
    RenderProxyDesc desc = unitProxy();
    desc.pose = translatedJoints({{0, 0, 0}});
    desc.transform = translated(5.0);
    const RenderProxyHandle handle = scene.add(desc).unwrap();
    (void)scene.consumeDelta();

    const std::shared_ptr<const SkinPose> next = translatedJoints({{2, 0, 0}});
    const Eigen::AlignedBox3f posed(Eigen::Vector3f(1, -1, -1), Eigen::Vector3f(3, 1, 1));
    ASSERT_TRUE(scene.setPose(handle, next, posed));
    const RenderProxy &proxy = scene.find(handle).unwrap().get();
    EXPECT_EQ(proxy.pose, next);
    EXPECT_EQ(proxy.world_bounds.center, Eigen::Vector3d(7.0, 0.0, 0.0));
    EXPECT_EQ(dirtyOf(scene.consumeDelta(), handle), ProxyDirty::Pose);
    EXPECT_TRUE(scene.validate());

    auto partial = std::make_shared<SkinPose>(*next);
    partial->bones.pop_back();
    EXPECT_FALSE(scene.setPose(handle, partial, posed));
    EXPECT_FALSE(scene.setPose(handle, next, Eigen::AlignedBox3f()));
    EXPECT_EQ(scene.find(handle).unwrap().get().pose, next);
}

} // namespace
} // namespace vernon::render
