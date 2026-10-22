#include "geometry/surface_mesh/shapes.h"
#include "render_tables_fixture.h"
#include "scene/imported_scene.h"
#include "scene/mesh_build.h"
#include "scene/world_render_bridge.h"
#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <array>

namespace vernon {
namespace {

using render::material::MaterialBlend;
using world::Entity;

class WorldRenderBridgeTest : public render::testing::RenderTablesTest {
protected:
    void SetUp() override {
        RenderTablesTest::SetUp();
        world_.addView<TransformHierarchy>();
        camera_ = spawnPart(
            world_, "camera", {},
            cameraLookAt(Eigen::Vector3d(0.0, 10.0, 0.0), Eigen::Vector3d::Zero(), -Eigen::Vector3d::UnitZ()).unwrap());
        ASSERT_TRUE(world_.set(camera_, CameraLens{}));
        bridge_ = std::make_unique<WorldRenderBridge>(world_, tables_);
    }

    void collect() override {
        if (bridge_ != nullptr) {
            bridge_->collect();
        }
    }
    Result<Unit, std::string> validateSource() const override { return world_.validate(); }
    Result<render::FrameView, std::string> view() const override { return frameView(world_, camera_, 1.0); }

    static MeshHandle meshOf(geometry::SurfaceMesh mesh, render::GeometryUsage usage = render::GeometryUsage::Static) {
        auto built = buildMesh(std::move(mesh), defaultMeshOperators(), usage);
        EXPECT_TRUE(built) << built.unwrap_err();
        auto added = MeshRegistry::global().add(built.unwrap());
        EXPECT_TRUE(added) << added.unwrap_err();
        return added.unwrap();
    }

    static MeshHandle plane(render::GeometryUsage usage = render::GeometryUsage::Static) {
        return meshOf(geometry::planeMesh(2.0F, 2.0F), usage);
    }

    static ParentFromLocal at(const Eigen::Vector3d &position, Entity parent = {}) {
        return {parent, utils::RigidTransform<f64, 3>::from({}, position).unwrap()};
    }

    /// An entity at `position` drawing `mesh`; a null material leaves its slots without one.
    Entity addRenderer(const Eigen::Vector3d &position, MeshHandle mesh, const MaterialRef &material,
                       Entity parent = {}) {
        const Entity entity = world_.create();
        EXPECT_TRUE(world_.emplace(entity, at(position, parent)));
        SlotMaterials materials;
        if (material != nullptr) {
            materials[0] = material;
        }
        EXPECT_TRUE(world_.emplace(entity, MeshRenderer{std::move(mesh), std::move(materials)}));
        return entity;
    }

    const render::RenderProxy &proxyOf(Entity entity) {
        return tables_.renderScene().find(*bridge_->proxy(entity)).unwrap().get();
    }

    world::World world_{world::WorldOptions{1}};
    Entity camera_;
    std::unique_ptr<WorldRenderBridge> bridge_;
};

const Eigen::Vector4f red{0.75F, 0.25F, 0.5F, 1.0F};
const Eigen::Vector4f blue{0.25F, 0.5F, 0.75F, 1.0F};

TEST_F(WorldRenderBridgeTest, RenderersDrawTheirMaterialsWhereTheirEntitiesAre) {
    addRenderer({-2.0, 0.0, 0.0}, plane(), unlitMaterial(red));
    const Entity right = addRenderer({2.0, 0.0, 0.0}, plane(), litMaterial(blue));
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center + offset, blue.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    ASSERT_TRUE(world_.set(right, at({2.0, 0.0, 2.0})));
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center + offset, blue.head<3>());
    expectColor(hdr, center, center - offset, red.head<3>());
}

TEST_F(WorldRenderBridgeTest, UnplacedRenderersDrawNothingUntilPlaced) {
    const Entity parent = world_.create();
    const Entity entity = addRenderer({0.0, 0.0, 0.0}, plane(), unlitMaterial(red), parent);
    synchronize();
    EXPECT_FALSE(bridge_->proxy(entity));
    EXPECT_EQ(tables_.renderScene().size(), 0U);

    ASSERT_TRUE(world_.emplace(parent, at({-2.0, 0.0, 0.0})));
    expectColor(render(), center, center - offset, red.head<3>());

    ASSERT_TRUE(world_.remove<ParentFromLocal>(entity));
    synchronize();
    EXPECT_FALSE(bridge_->proxy(entity));
    EXPECT_EQ(tables_.geometry().size(), 0U);
}

TEST_F(WorldRenderBridgeTest, MirroredEntitiesKeepTheirSignInTheirProxy) {
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), plane(), unlitMaterial(blue));
    const auto mirrored = utils::VectorScaleTransform<f64, 3>::from({}, {1.0, -1.0, 1.0}, {2.0, 0.0, 0.0}).unwrap();
    ASSERT_TRUE(world_.set(entity, ParentFromLocal{{}, mirrored}));
    synchronize();
    // The culled pipelines do not draw mirrored proxies yet (render/design.md, "RenderScene proxies").
    const render::ProxyTransform &transform = proxyOf(entity).transform;
    EXPECT_LT(transform.scale.prod(), 0.0F);
    EXPECT_TRUE(transform.translation.isApprox(Eigen::Vector3d(2.0, 0.0, 0.0)));
}

TEST_F(WorldRenderBridgeTest, SharedMeshesAndMaterialsHoldOneRowUntilTheirLastUserLeaves) {
    const MeshHandle shared_mesh = plane();
    const MaterialRef shared_material = litMaterial(blue);
    const Entity first = addRenderer({-2.0, 0.0, 0.0}, shared_mesh, shared_material);
    const Entity second = addRenderer({2.0, 0.0, 0.0}, shared_mesh, shared_material);
    addRenderer({0.0, 0.0, 2.0}, plane(), unlitMaterial(red));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 3U);
    EXPECT_EQ(tables_.geometry().size(), 2U);
    EXPECT_EQ(tables_.materials().size(), 2U);

    ASSERT_TRUE(world_.destroy(first));
    synchronize();
    EXPECT_FALSE(bridge_->proxy(first));
    EXPECT_EQ(tables_.renderScene().size(), 2U);
    EXPECT_EQ(tables_.geometry().size(), 2U);
    EXPECT_EQ(tables_.materials().size(), 2U);

    ASSERT_TRUE(world_.remove<MeshRenderer>(second));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 1U);
    EXPECT_EQ(tables_.geometry().size(), 1U);
    EXPECT_EQ(tables_.materials().size(), 1U);

    bridge_.reset();
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 0U);
    EXPECT_EQ(tables_.geometry().size(), 0U);
    EXPECT_EQ(tables_.materials().size(), 0U);
}

TEST_F(WorldRenderBridgeTest, WrittenMaterialsShowWithoutReuploadingGeometry) {
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), plane(), unlitMaterial(red));
    expectColor(render(), center, center, red.head<3>());
    const render::RenderProxyHandle proxy = *bridge_->proxy(entity);
    const render::GeometryHandle geometry = proxyOf(entity).geometry;
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    world_.write<MeshRenderer>(entity)->get().materials[0] = unlitMaterial(blue);
    expectColor(render(), center, center, blue.head<3>());
    EXPECT_EQ(*bridge_->proxy(entity), proxy);
    EXPECT_EQ(proxyOf(entity).geometry, geometry);
    EXPECT_EQ(tables_.materials().size(), 1U);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads);

    // Equal contents share a row, whichever instance holds them.
    world_.write<MeshRenderer>(entity)->get().materials[0] = unlitMaterial(blue);
    synchronize();
    EXPECT_EQ(tables_.materials().size(), 1U);
}

TEST_F(WorldRenderBridgeTest, SlotsWithoutAMaterialDrawTheDefaultLitMaterial) {
    addRenderer(Eigen::Vector3d::Zero(), plane(), nullptr);
    expectColor(render(), center, center, Eigen::Vector3f::Ones());
    ASSERT_EQ(tables_.materials().size(), 1U);
    EXPECT_EQ(tables_.materials().rows().begin()->value->id().string(), "materials/default_lit");
}

TEST_F(WorldRenderBridgeTest, DynamicWritesUpdateTheGeometryInPlace) {
    const MeshHandle mesh = plane(render::GeometryUsage::Dynamic);
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), mesh, litMaterial(blue));
    expectColor(render(), center, center, blue.head<3>());
    const render::GeometryHandle geometry = proxyOf(entity).geometry;
    const render::SceneTelemetry before = frame_->telemetry().scene;

    auto written = MeshRegistry::global().write(mesh, translated(mesh, {0.0F, 0.0F, 2.0F}));
    ASSERT_TRUE(written) << written.unwrap_err();
    const cv::Mat hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_EQ(proxyOf(entity).geometry, geometry);
    EXPECT_NEAR(tables_.geometry().find(geometry).unwrap().get().value.bounds.center().z(), 2.0F, 1.0e-5F);
    EXPECT_EQ(frame_->telemetry().scene.geometry_writes, before.geometry_writes + 1);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, before.geometry_uploads);
}

TEST_F(WorldRenderBridgeTest, NewRevisionsDrawInTheirRow) {
    const MeshHandle mesh = plane();
    addRenderer(Eigen::Vector3d::Zero(), mesh, litMaterial(blue));
    expectColor(render(), center, center, blue.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    auto built = buildMesh(*translated(mesh, {0.0F, 0.0F, 2.0F}), defaultMeshOperators());
    ASSERT_TRUE(built) << built.unwrap_err();
    auto set = MeshRegistry::global().set(mesh, built.unwrap());
    ASSERT_TRUE(set) << set.unwrap_err();
    const cv::Mat hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_GT(frame_->telemetry().scene.geometry_uploads, uploads);
    EXPECT_EQ(tables_.geometry().size(), 1U);
}

TEST_F(WorldRenderBridgeTest, TerrainRenderersDrawTheirPatch) {
    render::GeometryDesc desc;
    desc.kind = render::GeometryKind::Terrain;
    desc.terrain = facingPatch(2.0);
    auto added = MeshRegistry::global().add(desc);
    ASSERT_TRUE(added) << added.unwrap_err();
    const MeshHandle terrain = added.unwrap();
    addRenderer({-2.0, 0.0, 0.0}, terrain, unlitMaterial(red));
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    desc.terrain = facingPatch(8.0);
    ASSERT_TRUE(MeshRegistry::global().set(terrain, desc));
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    EXPECT_EQ(tables_.geometry().size(), 1U);
}

TEST_F(WorldRenderBridgeTest, SelectedEntitiesAndWhatTheyOwnAreSelectedAndPick) {
    const Entity owner = addRenderer({-2.0, 0.0, 0.0}, plane(), unlitMaterial(red));
    const Entity part = addRenderer({0.0, 0.0, 2.0}, plane(), unlitMaterial(red), owner);
    ASSERT_TRUE(world_.emplace(part, world::OwnedBy{owner}));
    const Entity other = addRenderer({2.0, 0.0, 0.0}, plane(), unlitMaterial(blue));
    const std::array<std::array<int, 2>, 4> pixels{
        {{center, center - offset}, {center + offset, center - offset}, {center, center + offset}, {center, center}}};

    const std::array<u32, 4> drawn = objectIds(pixels);
    EXPECT_EQ(bridge_->entityAt(drawn[0]).value_or(Entity{}), owner);
    EXPECT_EQ(bridge_->entityAt(drawn[1]).value_or(Entity{}), part);
    EXPECT_EQ(bridge_->entityAt(drawn[2]).value_or(Entity{}), other);
    EXPECT_EQ(drawn[3], 0U);
    EXPECT_FALSE(bridge_->entityAt(drawn[3]));
    for (const u32 id : drawn) {
        EXPECT_EQ(id & render::selected_object_bit, 0U);
    }

    ASSERT_TRUE(world_.emplace(owner, Selected{}));
    const std::array<u32, 4> selected = objectIds(pixels);
    EXPECT_EQ(selected[0], drawn[0] | render::selected_object_bit);
    EXPECT_EQ(selected[1], drawn[1] | render::selected_object_bit);
    EXPECT_EQ(selected[2], drawn[2]);
    EXPECT_EQ(bridge_->entityAt(selected[1]).value_or(Entity{}), part);

    ASSERT_TRUE(world_.remove<Selected>(owner));
    EXPECT_EQ(objectIds(pixels), drawn);

    // Destroying the owner takes its part's proxy with it.
    ASSERT_TRUE(world_.destroy(owner));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 1U);
}

TEST_F(WorldRenderBridgeTest, SkinnedRenderersDrawWhereTheirJointsPlaceThem) {
    const Entity entity = addRenderer({-2.0, 0.0, 0.0}, meshOf(skinnedQuad()), unlitMaterial(red));
    const std::array<Entity, 2> joints{world_.create(), world_.create()};
    ASSERT_TRUE(world_.emplace(joints[0], at({0.0, 0.0, 50.0})));
    ASSERT_TRUE(world_.emplace(joints[1], at({2.0, 0.0, 0.0})));
    ASSERT_TRUE(world_.emplace(entity, Skin{{joints[0], joints[1]}, {}}));
    cv::Mat hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    expectColor(hdr, center, center - offset, Eigen::Vector3f::Zero());
    // Joint 0 weights nothing, so it must not widen the bounds.
    EXPECT_TRUE(proxyOf(entity).local_bounds.center().isApprox(Eigen::Vector3f(4.0F, 0.0F, 0.0F)));
    EXPECT_FLOAT_EQ(proxyOf(entity).local_bounds.sizes().z(), 2.0F);

    const u64 uploads = frame_->telemetry().scene.pose_uploads;
    hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    EXPECT_EQ(frame_->telemetry().scene.pose_uploads, uploads);

    ASSERT_TRUE(world_.set(joints[1], at({0.0, 0.0, 2.0})));
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, red.head<3>());
    EXPECT_GT(frame_->telemetry().scene.pose_uploads, uploads);

    // The inverse bind takes the joint's placement out, so the quad draws at the world origin.
    world_.write<Skin>(entity)->get().inverse_binds = {
        Eigen::Matrix4d::Identity(), utils::RigidTransform<f64, 3>::from({}, {0.0, 0.0, -2.0}).unwrap().matrix()};
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    expectColor(hdr, center + offset, center, Eigen::Vector3f::Zero());

    ASSERT_TRUE(world_.destroy(joints[1]));
    collect();
    EXPECT_FALSE(tables_.synchronize());
}

TEST_F(WorldRenderBridgeTest, SkinnedMeshesWithoutASkinDrawInTheirBindPose) {
    const Entity entity = addRenderer({-2.0, 0.0, 0.0}, meshOf(skinnedQuad()), litMaterial(blue));
    const cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, blue.head<3>());
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    EXPECT_EQ(tables_.geometry().find(proxyOf(entity).geometry).unwrap().get().value.kind,
              render::GeometryKind::SkinnedMesh);
    ASSERT_NE(proxyOf(entity).pose, nullptr);
    EXPECT_EQ(proxyOf(entity).pose->jointCount(), 2U);
}

TEST_F(WorldRenderBridgeTest, ImportedMapsAndBlendModesDraw) {
    render::material::LitMaterialDesc masked = render::material::phongLitMaterial();
    masked.base_color_map = importHalfMask();
    masked.blend = MaterialBlend::Masked;
    addRenderer({-2.0, 0.0, 0.0}, plane(), share(render::material::makeLitMaterial(masked)));
    const Eigen::Vector4f glass(blue.x(), blue.y(), blue.z(), 0.5F);
    addRenderer({2.0, 0.0, 0.0}, plane(),
                share(render::material::makeLitMaterial(render::material::phongLitMaterial(glass))));
    const cv::Mat hdr = render();

    // The mask's left texel is transparent, so only the right half of the masked plane draws.
    expectColor(hdr, center, center - offset - 4, Eigen::Vector3f::Zero());
    expectColor(hdr, center, center - offset + 4, Eigen::Vector3f::Ones());
    expectColor(hdr, center, center + offset, blue.head<3>() * 0.5F);
    EXPECT_EQ(tables_.materials().size(), 2U);
}

utils::Rotation<f64, 3> about(const Eigen::Vector3d &axis, f64 radians) {
    return utils::Rotation<f64, 3>::nearest(Eigen::AngleAxisd(radians, axis).toRotationMatrix()).unwrap();
}

TEST_F(WorldRenderBridgeTest, CamerasLookDownTheirLocalMinusZWhateverTheirScale) {
    const Entity rig = world_.create();
    ASSERT_TRUE(world_.emplace(rig, ParentFromLocal{{},
                                                    utils::VectorScaleTransform<f64, 3>::from(
                                                        about(Eigen::Vector3d::UnitY(), EIGEN_PI / 2),
                                                        Eigen::Vector3d::Constant(3.0), Eigen::Vector3d(1.0, 0.0, 0.0))
                                                        .unwrap()}));
    const Entity camera = world_.create();
    EXPECT_FALSE(frameView(world_, camera, 2.0));
    ASSERT_TRUE(world_.emplace(camera, CameraLens{EIGEN_PI / 2, 1.0, 100.0}));
    EXPECT_FALSE(frameView(world_, camera, 2.0)) << "an unplaced camera has no view";
    ASSERT_TRUE(world_.emplace(camera, at({0.0, 0.0, 2.0}, rig)));

    const auto view = frameView(world_, camera, 2.0);
    ASSERT_TRUE(view) << view.unwrap_err();
    EXPECT_TRUE(view.unwrap().position.isApprox(Eigen::Vector3d(7.0, 0.0, 0.0), 1e-12)) << view.unwrap().position;
    const Eigen::Vector4f forward = view.unwrap().view * Eigen::Vector4f(-1.0F, 0.0F, 0.0F, 0.0F);
    EXPECT_TRUE(forward.isApprox(Eigen::Vector4f(0.0F, 0.0F, -1.0F, 0.0F), 1e-6F)) << forward.transpose();
    EXPECT_TRUE(view.unwrap().view.col(3).isApprox(Eigen::Vector4f::UnitW())) << "the view is camera-relative";
    EXPECT_FLOAT_EQ(view.unwrap().projection(0, 0), 0.5F);
    EXPECT_FLOAT_EQ(view.unwrap().projection(1, 1), 1.0F);
}

TEST_F(WorldRenderBridgeTest, TheSunLightsAlongItsLocalMinusZAndIsTheOnlyOne) {
    const auto dark = frameLighting(world_);
    ASSERT_TRUE(dark);
    EXPECT_EQ(dark.unwrap().radiance, Eigen::Vector3f::Zero());

    const Entity unplaced = world_.create();
    ASSERT_TRUE(world_.emplace(unplaced, Sunlight{Eigen::Vector3f::Constant(5.0F)}));
    const Entity sun = world_.create();
    ASSERT_TRUE(world_.emplace(sun, Sunlight{Eigen::Vector3f::Constant(2.0F)}));
    ASSERT_TRUE(
        world_.emplace(sun, ParentFromLocal{{},
                                            utils::RigidTransform<f64, 3>::from(
                                                about(Eigen::Vector3d::UnitX(), -EIGEN_PI / 2), Eigen::Vector3d::Zero())
                                                .unwrap()}));
    const auto lit = frameLighting(world_);
    ASSERT_TRUE(lit) << lit.unwrap_err();
    EXPECT_TRUE(lit.unwrap().direction.isApprox(Eigen::Vector3f::UnitY(), 1e-6F)) << lit.unwrap().direction;
    EXPECT_EQ(lit.unwrap().radiance, Eigen::Vector3f::Constant(2.0F));

    ASSERT_TRUE(world_.emplace(unplaced, at(Eigen::Vector3d::Zero())));
    EXPECT_FALSE(frameLighting(world_));
}

} // namespace
} // namespace vernon
