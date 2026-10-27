#include "probe_geometry_kind.h"
#include "render/scene/geometry_table.h"
#include "render_scene_ops.h"

#include <gtest/gtest.h>

#include <limits>
#include <random>

namespace vernon::render {
namespace {

using testing::probeGeometry;
using testing::ProbeInput;
using testing::ProbeKind;
using testing::ProbePayload;
using testing::triangleGeometry;

RenderProxyDesc unitProxy(u32 sections = 1) {
    RenderProxyDesc desc;
    desc.geometry = {0, 1};
    desc.section_materials.assign(sections, MaterialInstanceHandle{0, 1});
    desc.local_bounds = geometry::AxisAlignedBound3f(Eigen::Vector3f::Constant(-1.0F), Eigen::Vector3f::Constant(1.0F));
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

TEST(RenderSceneTest, RejectsZeroScalesButNotMirrors) {
    RenderScene scene;
    RenderProxyDesc desc = unitProxy();
    desc.transform.scale = Eigen::Vector3f(-1.0F, 1.0F, 1.0F);
    const RenderProxyHandle handle = scene.add(desc).unwrap();
    ProxyTransform squashed;
    squashed.scale = Eigen::Vector3f(1.0F, 0.0F, 1.0F);
    EXPECT_FALSE(scene.setTransform(handle, squashed));
    desc.transform = squashed;
    EXPECT_FALSE(scene.add(desc));
    EXPECT_TRUE(scene.validate());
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
    const geometry::AxisAlignedBound3f local(Eigen::Vector3f(0.0F, 0.0F, 0.0F), Eigen::Vector3f(1.0F, 2.0F, 3.0F));
    const geometry::AxisAlignedBound3d bounds = computeWorldBounds(local, transform);
    const Eigen::Vector3d center =
        transform.translation +
        (transform.rotation.toRotationMatrix() * transform.scale.asDiagonal() * local.center()).cast<f64>();
    EXPECT_NEAR((bounds.center() - center).norm(), 0.0, 1e-6);
    EXPECT_NEAR(bounds.halfExtent().z(), 1.5, 1e-6);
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

TEST(GeometryTableTest, BoundsCoverOnlyReferencedPoints) {
    GeometryTable table;
    auto handle = table.add(triangleGeometry(1.0F));
    ASSERT_TRUE(handle) << handle.unwrap_err();
    const geometry::AxisAlignedBound3f &bounds = table.find(handle.unwrap()).unwrap().get().value.bounds;
    EXPECT_EQ(bounds.minVertex(), Eigen::Vector3f(1.0F, 0.0F, 0.0F));
    EXPECT_EQ(bounds.maxVertex(), Eigen::Vector3f(2.0F, 1.0F, 0.0F));
}

std::shared_ptr<const geometry::SurfaceMesh> shared(geometry::SurfaceMesh mesh) {
    return std::make_shared<const geometry::SurfaceMesh>(std::move(mesh));
}

/// A quad in material slot 1 and a triangle in slot 0 sharing its edge 1-2, over five points.
geometry::SurfaceMesh twoSlotMesh() {
    using geometry::PointIndex;
    geometry::SurfaceMesh mesh = testing::withCornerColumns(
        geometry::SurfaceMesh::fromPolygons(
            {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {2, 0, 0}}, {4, 3},
            {PointIndex(0), PointIndex(1), PointIndex(2), PointIndex(3), PointIndex(1), PointIndex(4), PointIndex(2)})
            .expect("a quad and a triangle"));
    mesh.attributes().writable(geometry::attributes::material_slot).expect("material slots are a face column").get() = {
        1, 0};
    return mesh;
}

usize distinct(std::vector<u32> indices) {
    std::sort(indices.begin(), indices.end());
    return static_cast<usize>(std::unique(indices.begin(), indices.end()) - indices.begin());
}

const MeshPayload &meshPayload(const Geometry &geometry) {
    return geometry.payloadAs<MeshPayload>().expect("a mesh kind derives a MeshPayload").get();
}

TEST(GeometryTableTest, SectionsAscendBySlotAndCornersOfAPointShareAVertex) {
    geometry::SurfaceMesh mesh = twoSlotMesh();
    auto made = makeGeometry(meshGeometry(shared(mesh)));
    ASSERT_TRUE(made) << made.unwrap_err();
    const Geometry &geometry = made.unwrap();
    const std::vector<u32> &indices = meshPayload(geometry).indices;
    EXPECT_EQ(geometry.sections, (std::vector<GeometrySection>{{0, 3, 0}, {3, 6, 1}}));
    std::vector<geometry::CornerIndex> drawn;
    for (const geometry::FaceIndex face : {geometry::FaceIndex(1), geometry::FaceIndex(0)}) {
        for (const std::array<geometry::CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
            drawn.insert(drawn.end(), triangle.begin(), triangle.end());
        }
    }
    ASSERT_EQ(indices.size(), drawn.size());
    for (usize index = 0; index < drawn.size(); ++index) {
        EXPECT_EQ(mesh.cornerPoint(geometry::CornerIndex(indices[index])), mesh.cornerPoint(drawn[index]));
    }
    EXPECT_EQ(distinct(indices), 5U);

    // The quad's corner at point 1 takes its own uv, so it no longer shares the triangle's vertex there.
    ASSERT_TRUE(mesh.attributes().set(geometry::attributes::uv0, 1, Eigen::Vector2f(1.0F, 0.0F)));
    auto split = makeGeometry(meshGeometry(shared(mesh)));
    ASSERT_TRUE(split) << split.unwrap_err();
    EXPECT_EQ(distinct(meshPayload(split.unwrap()).indices), 6U);
}

TEST(GeometryTableTest, CornersOfAPointWithOtherColorsTakeTheirOwnVertex) {
    geometry::SurfaceMesh mesh = twoSlotMesh();
    auto &colors = mesh.attributes().writable(geometry::attributes::color0).expect("colors are a corner column").get();
    colors.assign(mesh.cornerCount(), Eigen::Vector4f::Ones());
    auto white = makeGeometry(meshGeometry(shared(mesh)));
    ASSERT_TRUE(white) << white.unwrap_err();
    EXPECT_EQ(distinct(meshPayload(white.unwrap()).indices), 5U);

    ASSERT_TRUE(mesh.attributes().set(geometry::attributes::color0, 1, Eigen::Vector4f(1.0F, 0.0F, 0.0F, 1.0F)));
    auto split = makeGeometry(meshGeometry(shared(mesh)));
    ASSERT_TRUE(split) << split.unwrap_err();
    EXPECT_EQ(distinct(meshPayload(split.unwrap()).indices), 6U);

    ASSERT_TRUE(mesh.attributes().set(geometry::attributes::color0, 1,
                                      Eigen::Vector4f(std::numeric_limits<f32>::quiet_NaN(), 0.0F, 0.0F, 1.0F)));
    auto broken = makeGeometry(meshGeometry(shared(mesh)));
    ASSERT_FALSE(broken);
    EXPECT_NE(broken.unwrap_err().find("colors must be finite"), std::string::npos) << broken.unwrap_err();
}

constexpr const char *probe_name = "tests.render_scene:Probe";

GeometryKindId probeKind() {
    static const GeometryKindId kind =
        registerGeometryKind(std::make_unique<ProbeKind>(probe_name)).expect("the probe name is free");
    return kind;
}

TEST(GeometryKindTest, BuiltInsAreRegisteredUnderTheirVertexGroupsAndUnknownNamesAreErrors) {
    for (const GeometryKindId kind : {staticMeshKind(), skinnedMeshKind(), terrainKind()}) {
        auto found = geometryKind(kind->name());
        ASSERT_TRUE(found) << found.unwrap_err();
        EXPECT_EQ(found.unwrap(), kind);
    }
    EXPECT_EQ(staticMeshKind()->name(), "frontend.python.engine.render.shader.geometry:StaticMesh");
    EXPECT_EQ(terrainKind()->surfaceData(), "frontend.python.engine.render.shader.geometry:TerrainSurfaceData");
    auto unknown = geometryKind("content.missing:Geometry");
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.unwrap_err().find("content.missing:Geometry"), std::string::npos) << unknown.unwrap_err();
}

TEST(GeometryKindTest, RegisteredKindsMakeRowsAndEachNameIsTakenOnce) {
    const GeometryKindId probe = probeKind();
    EXPECT_EQ(geometryKind(probe_name).unwrap(), probe);
    const std::vector<GeometryKindId> kinds = geometryKinds();
    EXPECT_NE(std::find(kinds.begin(), kinds.end(), probe), kinds.end());
    EXPECT_FALSE(registerGeometryKind(std::make_unique<ProbeKind>(probe_name)));
    EXPECT_FALSE(registerGeometryKind(nullptr));
    EXPECT_EQ(geometryKind(probe_name).unwrap(), probe) << "a refused registration keeps the registered kind";

    GeometryTable table;
    auto handle = table.add(probeGeometry(probe));
    ASSERT_TRUE(handle) << handle.unwrap_err();
    EXPECT_EQ(table.find(handle.unwrap()).unwrap().get().value.sections, (std::vector<GeometrySection>{{0, 3, 0}}));
    EXPECT_TRUE(table.validate());
    GeometryDesc dynamic = probeGeometry(probe);
    dynamic.usage = GeometryUsage::Dynamic;
    EXPECT_FALSE(table.add(dynamic)) << "a kind that writes nothing in place has no Dynamic rows";
}

TEST(GeometryKindTest, OnlyTheRegisteredKindOfANameMakesRows) {
    const ProbeKind stray("tests.render_scene:Stray");
    auto made = makeGeometry(probeGeometry(&stray));
    ASSERT_FALSE(made);
    EXPECT_NE(made.unwrap_err().find("tests.render_scene:Stray"), std::string::npos) << made.unwrap_err();
    const ProbeKind impostor(staticMeshKind()->name());
    EXPECT_FALSE(makeGeometry(probeGeometry(&impostor)));
    EXPECT_FALSE(makeGeometry(probeGeometry(nullptr)));
}

TEST(GeometryKindTest, KindsTakeOnlyTheirInputAndRowsHandOutOnlyTheirPayloadType) {
    const GeometryDesc mesh = triangleGeometry(0.0F);
    for (const GeometryDesc &mismatched :
         {GeometryDesc{terrainKind(), mesh.input}, GeometryDesc{staticMeshKind(), std::make_shared<const ProbeInput>()},
          GeometryDesc{probeKind(), mesh.input}}) {
        auto made = makeGeometry(mismatched);
        ASSERT_FALSE(made);
        EXPECT_NE(made.unwrap_err().find(mismatched.kind->name()), std::string::npos) << made.unwrap_err();
    }

    const Geometry row = makeGeometry(mesh).unwrap();
    EXPECT_TRUE(row.inputAs<MeshInput>());
    EXPECT_FALSE(row.inputAs<TerrainInput>());
    EXPECT_TRUE(row.payloadAs<MeshPayload>());
    EXPECT_FALSE(row.payloadAs<ProbePayload>());
    EXPECT_NE(geometryMesh(row), nullptr);
    EXPECT_EQ(geometryPatch(row), nullptr);
    const Geometry probe = makeGeometry(probeGeometry(probeKind())).unwrap();
    EXPECT_FALSE(probe.payloadAs<MeshPayload>()) << "a kind deriving nothing has no payload";
    EXPECT_EQ(geometryMesh(probe), nullptr);
}

TEST(GeometryKindTest, ValidationRebuildsThePayload) {
    Geometry row = makeGeometry(triangleGeometry(0.0F)).unwrap();
    ASSERT_TRUE(validateGeometry(row));
    auto stale = std::make_shared<MeshPayload>(meshPayload(row));
    std::reverse(stale->indices.begin(), stale->indices.end());
    row.payload = stale;
    auto valid = validateGeometry(row);
    ASSERT_FALSE(valid);
    EXPECT_NE(valid.unwrap_err().find("payload"), std::string::npos) << valid.unwrap_err();
    row.payload = nullptr;
    EXPECT_FALSE(validateGeometry(row));

    Geometry probe = makeGeometry(probeGeometry(probeKind())).unwrap();
    ASSERT_TRUE(validateGeometry(probe));
    probe.payload = std::make_shared<ProbePayload>();
    EXPECT_FALSE(validateGeometry(probe)) << "a kind deriving nothing has no payload to keep";
}

TEST(GeometryTableTest, RejectsMissingOrNonFiniteColumnsAndUnsignedTangents) {
    namespace attributes = geometry::attributes;
    const geometry::SurfaceMesh valid = testing::triangleMesh(0.0F);
    GeometryTable table;
    EXPECT_TRUE(table.add(meshGeometry(shared(valid))));
    std::vector<geometry::SurfaceMesh> broken(5, valid);
    ASSERT_TRUE(broken[0].attributes().remove(attributes::tangent.name));
    ASSERT_TRUE(broken[1].attributes().set(attributes::tangent, 2, Eigen::Vector4f(1.0F, 0.0F, 0.0F, 0.5F)));
    ASSERT_TRUE(broken[2].attributes().remove(attributes::uv0.name));
    ASSERT_TRUE(broken[3].attributes().set(attributes::normal, 0,
                                           Eigen::Vector3f(0.0F, std::numeric_limits<f32>::quiet_NaN(), 1.0F)));
    ASSERT_TRUE(broken[4].removeFaces({1}, geometry::SurfaceMesh::Dangling::Keep));
    for (geometry::SurfaceMesh &mesh : broken) {
        EXPECT_FALSE(table.add(meshGeometry(shared(std::move(mesh)))));
    }
    EXPECT_FALSE(table.add(meshGeometry(nullptr)));
    EXPECT_EQ(table.size(), 1U);
}

/// The triangle of `triangleMesh(0)` weighted to joints 2, {0, 2} and 0; the undrawn fourth point to joint 5 with
/// weights that sum to nothing. Unused influences name joint 1 with weight zero.
geometry::SurfaceMesh skinnedTriangleMesh() {
    namespace attributes = geometry::attributes;
    geometry::SurfaceMesh mesh = testing::triangleMesh(0.0F);
    mesh.attributes().writable(attributes::joint_indices).expect("joints are a point column").get() = {
        {2, 1, 1, 1}, {0, 2, 1, 1}, {0, 1, 1, 1}, {5, 1, 1, 1}};
    mesh.attributes().writable(attributes::joint_weights).expect("weights are a point column").get() = {
        {1, 0, 0, 0}, {0.5F, 0.5F, 0, 0}, {1, 0, 0, 0}, {0, 0, 0, 0}};
    return mesh;
}

GeometryDesc skinnedTriangle() { return skinnedMeshGeometry(shared(skinnedTriangleMesh())); }

std::shared_ptr<const SkinPose> translatedJoints(const std::vector<Eigen::Vector3f> &offsets) {
    std::vector<f32> bones;
    for (const Eigen::Vector3f &offset : offsets) {
        const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> bone = Eigen::Affine3f(Eigen::Translation3f(offset)).matrix();
        bones.insert(bones.end(), bone.data(), bone.data() + 16);
    }
    return std::make_shared<const SkinPose>(std::move(bones));
}

TEST(GeometryTableTest, SkinnedRowsBoundTheDrawnPointsOfEachJoint) {
    GeometryTable table;
    auto handle = table.add(skinnedTriangle());
    ASSERT_TRUE(handle) << handle.unwrap_err();
    const Geometry &geometry = table.find(handle.unwrap()).unwrap().get().value;
    const std::vector<geometry::AxisAlignedBound3f> &joint_bounds = meshPayload(geometry).joint_bounds;
    ASSERT_EQ(joint_bounds.size(), 3U);
    EXPECT_EQ(joint_bounds[0].minVertex(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(joint_bounds[0].maxVertex(), Eigen::Vector3f(1.0F, 1.0F, 0.0F));
    EXPECT_FALSE(joint_bounds[1].valid());
    EXPECT_EQ(joint_bounds[2].minVertex(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(joint_bounds[2].maxVertex(), Eigen::Vector3f(1.0F, 0.0F, 0.0F));
    EXPECT_TRUE(table.validate());

    // Joint 1 weights nothing, so its far-away matrix must not widen the bounds.
    const GeometryKind &skinned = *geometry.kind;
    auto posed = skinned.kindDataBounds(geometry, translatedJoints({{10, 0, 0}, {0, 100, 0}, {0, 0, 0}}).get());
    ASSERT_TRUE(posed) << posed.unwrap_err();
    EXPECT_EQ(posed.unwrap().minVertex(), Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    EXPECT_EQ(posed.unwrap().maxVertex(), Eigen::Vector3f(11.0F, 1.0F, 0.0F));
    EXPECT_FALSE(skinned.kindDataBounds(geometry, translatedJoints({{0, 0, 0}, {0, 0, 0}}).get()));
    EXPECT_FALSE(skinned.kindDataBounds(geometry, nullptr)) << "a skinned mesh is drawn with a pose";
}

TEST(GeometryTableTest, KindsWithoutKindDataDrawTheirBindBoundsAndRefuseAny) {
    GeometryTable table;
    auto still = table.add(triangleGeometry(0.0F));
    ASSERT_TRUE(still) << still.unwrap_err();
    const Geometry &geometry = table.find(still.unwrap()).unwrap().get().value;
    auto bounds = geometry.kind->kindDataBounds(geometry, nullptr);
    ASSERT_TRUE(bounds) << bounds.unwrap_err();
    EXPECT_EQ(bounds.unwrap().minVertex(), geometry.bounds.minVertex());
    EXPECT_EQ(bounds.unwrap().maxVertex(), geometry.bounds.maxVertex());
    EXPECT_FALSE(geometry.kind->kindDataBounds(geometry, translatedJoints({{0, 0, 0}}).get()));
}

TEST(GeometryTableTest, SkinnedRowsNeedJointColumnsAndConvexWeightsOfTheirDrawnPoints) {
    namespace attributes = geometry::attributes;
    GeometryTable table;
    std::vector<geometry::SurfaceMesh> broken(4, skinnedTriangleMesh());
    ASSERT_TRUE(broken[0].attributes().remove(attributes::joint_weights.name));
    ASSERT_TRUE(broken[1].attributes().set(attributes::joint_weights, 0, Eigen::Vector4f(1, 0.25F, 0, 0)));
    ASSERT_TRUE(broken[2].attributes().set(attributes::joint_weights, 1, Eigen::Vector4f(1.5F, -0.5F, 0, 0)));
    ASSERT_TRUE(broken[3].attributes().set(attributes::joint_indices, 2, Eigen::Vector4i(0, -1, 1, 1)));
    for (geometry::SurfaceMesh &mesh : broken) {
        EXPECT_FALSE(table.add(skinnedMeshGeometry(shared(std::move(mesh)))));
    }
    EXPECT_EQ(table.size(), 0U);
}

TEST(GeometryTableTest, DynamicWritesKeepTheRevisionAndMoveTheBounds) {
    GeometryTable table;
    const GeometryDesc desc = triangleGeometry(0.0F, GeometryUsage::Dynamic);
    const GeometryHandle handle = table.add(desc).unwrap();
    const u64 revision = table.find(handle).unwrap().get().revision;

    ASSERT_TRUE(table.write(handle, triangleGeometry(3.0F).input));
    const GeometryTable::Row &row = table.find(handle).unwrap().get();
    EXPECT_EQ(row.revision, revision);
    EXPECT_EQ(row.value.writes, 1U);
    EXPECT_EQ(row.value.bounds.minVertex(), Eigen::Vector3f(3.0F, 0.0F, 0.0F));
    EXPECT_EQ(row.value.bounds.maxVertex(), Eigen::Vector3f(4.0F, 1.0F, 0.0F));
    EXPECT_TRUE(table.validate());

    ASSERT_TRUE(table.set(handle, desc));
    EXPECT_GT(table.find(handle).unwrap().get().revision, revision);
    EXPECT_EQ(table.find(handle).unwrap().get().value.writes, 0U);
}

TEST(GeometryTableTest, WritesNeedADynamicRowOfTheSameCornersAndSections) {
    GeometryTable table;
    const GeometryHandle still = table.add(triangleGeometry(0.0F)).unwrap();
    const GeometryHandle dynamic = table.add(triangleGeometry(0.0F, GeometryUsage::Dynamic)).unwrap();
    geometry::SurfaceMesh reslotted = testing::triangleMesh(0.0F);
    reslotted.attributes().writable(geometry::attributes::material_slot).expect("a face column").get().front() = 1;

    EXPECT_FALSE(table.write(still, triangleGeometry(1.0F).input));
    EXPECT_FALSE(table.write(dynamic, meshInput(testing::regrownMesh(testing::triangleMesh(0.0F)))));
    EXPECT_FALSE(table.write(dynamic, meshInput(shared(std::move(reslotted)))));
    EXPECT_FALSE(table.write(dynamic, meshInput(nullptr)));
    EXPECT_FALSE(table.write(dynamic, nullptr));
    EXPECT_EQ(table.find(dynamic).unwrap().get().value.writes, 0U);

    GeometryDesc skinned = skinnedTriangle();
    skinned.usage = GeometryUsage::Dynamic;
    EXPECT_FALSE(table.add(skinned));
    EXPECT_TRUE(table.validate());
}

TEST(RenderSceneTest, KindDataMovesTheBoundsAndPublishesOnlyTheKindData) {
    RenderScene scene;
    RenderProxyDesc desc = unitProxy();
    desc.kind_data = translatedJoints({{0, 0, 0}});
    desc.transform = translated(5.0);
    const RenderProxyHandle handle = scene.add(desc).unwrap();
    (void)scene.consumeDelta();

    const std::shared_ptr<const SkinPose> next = translatedJoints({{2, 0, 0}});
    const geometry::AxisAlignedBound3f posed(Eigen::Vector3f(1, -1, -1), Eigen::Vector3f(3, 1, 1));
    ASSERT_TRUE(scene.setKindData(handle, next, posed));
    const RenderProxy &proxy = scene.find(handle).unwrap().get();
    EXPECT_EQ(proxy.kind_data, next);
    EXPECT_EQ(proxy.world_bounds.center(), Eigen::Vector3d(7.0, 0.0, 0.0));
    EXPECT_EQ(dirtyOf(scene.consumeDelta(), handle), ProxyDirty::KindData);
    EXPECT_TRUE(scene.validate());

    std::vector<f32> partial = next->bones;
    partial.pop_back();
    EXPECT_FALSE(scene.setKindData(handle, std::make_shared<const SkinPose>(std::move(partial)), posed))
        << "kind data validates itself";
    EXPECT_FALSE(scene.setKindData(handle, next, geometry::AxisAlignedBound3f()));
    EXPECT_EQ(scene.find(handle).unwrap().get().kind_data, next);
}

TEST(RenderSceneTest, InstancesBoundTheProxyAndEachHoldsAPickId) {
    RenderScene scene;
    RenderProxyDesc desc = unitProxy();
    desc.transform = translated(5.0);
    desc.instances = {translated(-2.0), translated(2.0)};
    const RenderProxyHandle handle = scene.add(desc).unwrap();
    const RenderProxyHandle single = scene.add(unitProxy()).unwrap();
    (void)scene.consumeDelta();
    const auto proxy = [&]() -> const RenderProxy & { return scene.find(handle).unwrap().get(); };
    const auto resolved = [&](u32 pick_id) {
        return scene.resolvePick(pick_id).value_or(std::make_pair(RenderProxyHandle{}, ~0U));
    };
    EXPECT_EQ(proxy().world_bounds.center(), Eigen::Vector3d(5.0, 0.0, 0.0));
    EXPECT_EQ(proxy().world_bounds.halfExtent(), Eigen::Vector3d(3.0, 1.0, 1.0));
    const std::vector<u32> ids = proxy().pick_ids;
    ASSERT_EQ(ids.size(), 2U);
    ASSERT_EQ(scene.find(single).unwrap().get().pick_ids.size(), 1U);
    for (u32 instance = 0; instance < 2; ++instance) {
        EXPECT_EQ(resolved(ids[instance]), std::make_pair(handle, instance));
    }

    // Moving instances keeps their ids and publishes only them.
    ASSERT_TRUE(scene.setInstances(handle, {translated(-4.0), translated(2.0)}));
    EXPECT_EQ(proxy().pick_ids, ids);
    EXPECT_EQ(proxy().world_bounds.center(), Eigen::Vector3d(4.0, 0.0, 0.0));
    EXPECT_EQ(dirtyOf(scene.consumeDelta(), handle), ProxyDirty::Instances);

    ASSERT_TRUE(scene.setInstances(handle, {translated(-4.0), translated(2.0), translated(8.0)}));
    ASSERT_EQ(proxy().pick_ids.size(), 3U);
    EXPECT_EQ(proxy().pick_ids[0], ids[0]);
    EXPECT_EQ(proxy().pick_ids[1], ids[1]);
    EXPECT_EQ(resolved(proxy().pick_ids[2]), std::make_pair(handle, 2U));
    EXPECT_TRUE(scene.validate());

    // Without instances the proxy draws once, at its transform, under its first id.
    const u32 freed = proxy().pick_ids[1];
    ASSERT_TRUE(scene.setInstances(handle, {}));
    EXPECT_EQ(proxy().pick_ids, std::vector<u32>{ids[0]});
    EXPECT_EQ(proxy().world_bounds.center(), Eigen::Vector3d(5.0, 0.0, 0.0));
    EXPECT_EQ(proxy().world_bounds.halfExtent(), Eigen::Vector3d(1.0, 1.0, 1.0));
    EXPECT_FALSE(scene.resolvePick(freed));
    EXPECT_TRUE(scene.validate());

    ProxyTransform flat;
    flat.scale.y() = 0.0F;
    EXPECT_FALSE(scene.setInstances(handle, {translated(1.0), flat}));
    EXPECT_TRUE(proxy().instances.empty());

    const RenderProxyHandle reused = scene.add(unitProxy()).unwrap();
    const std::vector<u32> &reused_ids = scene.find(reused).unwrap().get().pick_ids;
    ASSERT_EQ(reused_ids.size(), 1U);
    EXPECT_LT(reused_ids[0], 4U) << "freed pick ids are handed out again";
    ASSERT_TRUE(scene.remove(handle));
    EXPECT_FALSE(scene.resolvePick(ids[0]));
    EXPECT_TRUE(scene.validate());
}

} // namespace
} // namespace vernon::render
