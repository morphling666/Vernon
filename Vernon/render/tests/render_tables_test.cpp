#include "asset/asset_service.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/import/imported_mesh.h"
#include "model/import/imported_scene.h"
#include "model/mesh_build.h"
#include "render/frame/frame_graph.h"
#include "render/image.h"
#include "render/material/asset/surface_material.h"
#include "render/readback.h"
#include "render/scene/mesh_geometry.h"
#include "render/scene/terrain_patch.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "render/texture/texture_storage.h"
#include "scene/camera.h"
#include "scene/render_records.h"
#include "scene/render_tables.h"
#include "testing/common.h"
#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <utility>

namespace vernon {
namespace {

using render::material::MaterialBlend;
using world::Entity;

/// Planes 2 m wide in the xz plane under a camera 10 m up the y axis looking down, with +x to the right and -z up on
/// screen. Lighting is ambient only, so a lit surface shows its base color and an unlit one its color.
class RenderTablesTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;
    static constexpr int center = 32;
    // Where a plane centered 2 m off the axis lands on screen.
    static constexpr int offset = 15;

    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        world_.addDerivation<RenderProxies>();
        camera_ = spawnPart(
            world_, "camera", {},
            Camera::lookAt(Eigen::Vector3d(0.0, 10.0, 0.0), Eigen::Vector3d::Zero(), -Eigen::Vector3d::UnitZ())
                .unwrap());
        ASSERT_TRUE(world_.set(camera_, CameraLens{}));
        render::Texture2DDescriptor descriptor;
        descriptor.size = {size, size};
        descriptor.format = render::TextureFormat::RGBA8UNorm;
        descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
        ASSERT_TRUE(display_.createTexture(render::defaultResidentStorage(), descriptor, {}));
    }

    void TearDown() override {
        frame_.reset();
        if (!scratch_.empty()) {
            std::filesystem::remove_all(scratch_);
        }
    }

    void synchronize() {
        auto synchronized = tables_.synchronize(world_);
        ASSERT_TRUE(synchronized) << synchronized.unwrap_err();
        for (auto valid : {tables_.validate(world_), world_.validate()}) {
            ASSERT_TRUE(valid) << valid.unwrap_err();
        }
    }

    /// Synchronizes, renders and returns the HDR color, RGBA32F with row 0 at the top.
    render::Image render() {
        synchronize();
        if (frame_ == nullptr) {
            auto compiled = render::FrameGraph::compile({{size, size}}, tables_.renderScene(), tables_.geometry(),
                                                        tables_.materials());
            EXPECT_TRUE(compiled) << compiled.unwrap_err();
            if (!compiled) {
                return {};
            }
            frame_ = std::move(compiled).unwrap();
        }
        render::FrameLighting lighting;
        lighting.ambient = Eigen::Vector3f::Ones();
        auto rendered = frame_->render(Camera::cast(world_, camera_).unwrap().frameView(1.0), lighting, {}, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        auto valid = frame_->validate();
        EXPECT_TRUE(valid) << valid.unwrap_err();
        auto captured = render::captureFloatTexels(frame_->hdrColor());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : render::Image::createF32(size, size, 4);
    }

    /// The object motion of the last rendered frame, RG32F with row 0 at the top.
    render::Image objectMotion() const {
        auto captured = render::captureFloatTexels(frame_->objectMotion());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : render::Image::createF32(size, size, 2);
    }

    /// The object ids the frame wrote at `pixels`, rows and columns.
    template <usize N> std::array<u32, N> objectIds(const std::array<std::array<int, 2>, N> &pixels) {
        render();
        std::array<u32, N> texels{};
        for (usize at = 0; at < N; ++at) {
            auto texel = render::captureUIntTexel(frame_->objectIds(), pixels[at][1], pixels[at][0]);
            EXPECT_TRUE(texel) << texel.unwrap_err();
            texels[at] = texel ? texel.unwrap() : 0;
        }
        return texels;
    }

    Entity pickedEntity(u32 object_id) const {
        const auto picked = tables_.pick(object_id);
        return picked ? picked->entity : Entity{};
    }

    static void expectColor(const render::Image &hdr, int row, int column, const Eigen::Vector3f &color) {
        ASSERT_FALSE(hdr.empty());
        const auto texel = hdr.atF32<4>(static_cast<u32>(row), static_cast<u32>(column));
        for (int channel = 0; channel < 3; ++channel) {
            EXPECT_NEAR(texel[channel], color[channel], 2.0F / 255.0F) << row << "," << column << " " << channel;
        }
    }

    static MaterialRef share(Result<render::material::MaterialInstance, std::string> built) {
        EXPECT_TRUE(built) << built.unwrap_err();
        return built ? std::make_shared<const render::material::MaterialInstance>(std::move(built).unwrap()) : nullptr;
    }

    static MaterialRef unlit(const Eigen::Vector4f &color) {
        render::material::UnlitMaterialDesc desc;
        desc.color = color;
        return share(render::material::makeUnlitMaterial(desc));
    }

    static MaterialRef lit(const Eigen::Vector4f &base_color) {
        render::material::LitMaterialDesc desc;
        desc.base_color = base_color;
        desc.metallic = 0.0F;
        desc.roughness = 0.5F;
        return share(render::material::makeLitMaterial(desc));
    }

    /// A record of `instance`, owned by `owner` when one is given.
    Entity materialOf(const MaterialRef &instance, Entity owner = {}) {
        return Material::spawn(world_, "material", owner, instance).unwrap().entity();
    }

    Entity meshOf(geometry::SurfaceMesh mesh, render::GeometryUsage usage = render::GeometryUsage::Static,
                  Entity owner = {}) {
        auto built = buildGeometry(std::move(mesh), usage);
        EXPECT_TRUE(built) << built.unwrap_err();
        return Mesh::spawn(world_, "mesh", owner, std::move(built).unwrap()).unwrap().entity();
    }

    Entity plane(render::GeometryUsage usage = render::GeometryUsage::Static, Entity owner = {}) {
        return meshOf(geometry::planeMesh(2.0F, 2.0F), usage, owner);
    }

    static ParentFromLocal at(const Eigen::Vector3d &position, Entity parent = {}) {
        return {parent, utils::RigidTransform<f64, 3>::from({}, position).unwrap()};
    }

    /// An entity at `position` drawing `mesh`; a null material leaves its slots without one.
    Entity addRenderer(const Eigen::Vector3d &position, Entity mesh, Entity material, Entity parent = {}) {
        const Entity entity = world_.create();
        EXPECT_TRUE(world_.emplace(entity, at(position, parent)));
        MeshRenderer renderer{mesh, {}};
        if (material.valid()) {
            renderer.materials[0] = material;
        }
        EXPECT_TRUE(world_.emplace(entity, std::move(renderer)));
        return entity;
    }

    const render::RenderProxy &proxyOf(Entity entity) {
        return tables_.renderScene().find(*tables_.proxy(entity)).unwrap().get();
    }

    /// The mesh of mesh record `mesh` moved by `offset`.
    std::shared_ptr<const render::MeshInput> translated(Entity mesh, const Eigen::Vector3f &offset) {
        geometry::SurfaceMesh moved = *render::geometryMesh(Mesh::cast(world_, mesh).unwrap().geometry());
        for (Eigen::Vector3f &position : moved.attributes().writable(geometry::attributes::position).unwrap().get()) {
            position += offset;
        }
        return render::meshInput(std::make_shared<const geometry::SurfaceMesh>(std::move(moved)));
    }

    /// The 2 m plane of `planeMesh(2, 2)` with every point weighted fully to joint 1, so its skin needs two joints.
    static geometry::SurfaceMesh skinnedQuad() {
        ImportedMesh quad;
        quad.points = {{-1, 0, -1}, {-1, 0, 1}, {1, 0, 1}, {1, 0, -1}};
        quad.joints.assign(4, Eigen::Vector4i(1, 0, 0, 0));
        quad.weights.assign(4, Eigen::Vector4f(1, 0, 0, 0));
        quad.addFace({{0}, {1}, {2}, {3}}, 0);
        auto described = describeImportedMesh(quad, "skinned quad");
        EXPECT_TRUE(described) << described.unwrap_err();
        return std::move(described).unwrap();
    }

    /// The 2 m plane of `planeMesh(2, 2)` as one quad whose corners start at point `first`: quads of different `first`
    /// draw alike but differ in topology.
    static geometry::SurfaceMesh quad(u32 first) {
        ImportedMesh imported;
        imported.points = {{-1, 0, -1}, {-1, 0, 1}, {1, 0, 1}, {1, 0, -1}};
        std::vector<ImportedMesh::Corner> corners;
        for (u32 corner = 0; corner < 4; ++corner) {
            corners.push_back({(first + corner) % 4});
        }
        imported.addFace(corners, 0);
        auto described = describeImportedMesh(imported, "quad");
        EXPECT_TRUE(described) << described.unwrap_err();
        return std::move(described).unwrap();
    }

    /// A flat patch `side` meters across facing the camera on a planet large enough not to bend it visibly.
    static render::Geometry facingPatch(f64 side) {
        constexpr f64 planet_radius = 6.4e6;
        constexpr u32 resolution = 4;
        render::TerrainPatch patch;
        patch.face.col(0) = Eigen::Vector3d::UnitX();
        patch.face.col(1) = -Eigen::Vector3d::UnitZ();
        patch.face.col(2) = Eigen::Vector3d::UnitY();
        patch.extent = side / planet_radius;
        patch.radius = planet_radius;
        patch.resolution = resolution;
        patch.heights.assign(static_cast<usize>(resolution + 1) * (resolution + 1), 0.0F);
        patch.layer_weights.assign(static_cast<usize>(resolution) * resolution, {0, 0, 0, 0});
        return render::makeGeometry(
                   render::terrainGeometry(std::make_shared<const render::TerrainPatch>(std::move(patch))))
            .unwrap();
    }

    /// A 2x1 image imported with nearest sampling: alpha 0 on the left texel and 255 on the right one.
    render::material::MaterialTexture importHalfMask() {
        render::Image image = render::Image::createU8(2, 1, std::array<u8, 4>{255, 255, 255, 0});
        image.setU8<4>(0, 1, {255, 255, 255, 255});
        const std::filesystem::path path = scratch() / "half.png";
        EXPECT_TRUE(render::writePng(path, image));
        render::SamplerDescriptor2D nearest;
        nearest.min_filter = render::SamplerFilter::Nearest;
        nearest.mag_filter = render::SamplerFilter::Nearest;
        nearest.mipmap_mode = render::SamplerMipmapMode::Nearest;
        auto provider = asset::AssetService::provider<render::Texture2DProvider>();
        EXPECT_TRUE(provider) << provider.unwrap_err();
        auto imported = provider.unwrap().get().import(path, nearest, {render::TextureContent::Color, false, false});
        EXPECT_TRUE(imported) << imported.unwrap_err();
        return {imported.unwrap().id(), nearest};
    }

    world::World world_{world::WorldOptions{1}};
    Entity camera_;
    RenderTables tables_{world_};
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;

private:
    const std::filesystem::path &scratch() {
        if (scratch_.empty()) {
            scratch_ =
                std::filesystem::temp_directory_path() /
                ("vernon_render_tables_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::filesystem::create_directories(scratch_);
        }
        return scratch_;
    }

    std::filesystem::path scratch_;
};

const Eigen::Vector4f red{0.75F, 0.25F, 0.5F, 1.0F};
const Eigen::Vector4f blue{0.25F, 0.5F, 0.75F, 1.0F};

TEST_F(RenderTablesTest, RenderersDrawTheirMaterialsWhereTheirEntitiesAre) {
    addRenderer({-2.0, 0.0, 0.0}, plane(), materialOf(unlit(red)));
    const Entity right = addRenderer({2.0, 0.0, 0.0}, plane(), materialOf(lit(blue)));
    render::Image hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center + offset, blue.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    ASSERT_TRUE(world_.set(right, at({2.0, 0.0, 2.0})));
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center + offset, blue.head<3>());
    expectColor(hdr, center, center - offset, red.head<3>());
}

TEST_F(RenderTablesTest, UnplacedRenderersDrawNothingUntilPlaced) {
    const Entity parent = world_.create();
    const Entity entity = addRenderer({0.0, 0.0, 0.0}, plane(), materialOf(unlit(red)), parent);
    synchronize();
    EXPECT_FALSE(tables_.proxy(entity));
    EXPECT_EQ(tables_.renderScene().size(), 0U);

    ASSERT_TRUE(world_.emplace(parent, at({-2.0, 0.0, 0.0})));
    expectColor(render(), center, center - offset, red.head<3>());

    ASSERT_TRUE(world_.remove<ParentFromLocal>(entity));
    synchronize();
    EXPECT_FALSE(tables_.proxy(entity));
    EXPECT_EQ(tables_.geometry().size(), 1U) << "a record is mirrored whether drawn or not";
}

TEST_F(RenderTablesTest, MirroredEntitiesKeepTheirSignInTheirProxy) {
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), plane(), materialOf(unlit(blue)));
    const auto mirrored = utils::VectorScaleTransform<f64, 3>::from({}, {1.0, -1.0, 1.0}, {2.0, 0.0, 0.0}).unwrap();
    ASSERT_TRUE(world_.set(entity, ParentFromLocal{{}, mirrored}));
    synchronize();
    // The culled pipelines do not draw mirrored proxies yet (render/design.md, "RenderScene proxies").
    const render::ProxyTransform &transform = proxyOf(entity).transform;
    EXPECT_LT(transform.scale.prod(), 0.0F);
    EXPECT_TRUE(transform.translation.isApprox(Eigen::Vector3d(2.0, 0.0, 0.0)));
}

TEST_F(RenderTablesTest, EveryRecordHasOneRowWhoeverDrawsIt) {
    const Entity shared_mesh = plane();
    const Entity shared_material = materialOf(lit(blue));
    const Entity first = addRenderer({-2.0, 0.0, 0.0}, shared_mesh, shared_material);
    const Entity second = addRenderer({2.0, 0.0, 0.0}, shared_mesh, shared_material);
    addRenderer({0.0, 0.0, 2.0}, plane(), materialOf(unlit(red)));
    // Equal contents are distinct records with distinct rows.
    materialOf(lit(blue));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 3U);
    EXPECT_EQ(tables_.geometry().size(), 2U);
    EXPECT_EQ(tables_.materials().size(), 3U);

    ASSERT_TRUE(world_.destroy(first));
    ASSERT_TRUE(world_.remove<MeshRenderer>(second));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 1U);
    EXPECT_EQ(tables_.geometry().size(), 2U);
    EXPECT_EQ(tables_.materials().size(), 3U);

    ASSERT_TRUE(world_.destroy(shared_mesh));
    ASSERT_TRUE(world_.destroy(shared_material));
    synchronize();
    EXPECT_EQ(tables_.geometry().size(), 1U);
    EXPECT_EQ(tables_.materials().size(), 2U);
}

TEST_F(RenderTablesTest, RecordsLiveAsLongAsTheirOwnerAndRenderersOfDeadOnesDrawNothing) {
    const Entity asset = world_.create();
    const Entity mesh = plane(render::GeometryUsage::Static, asset);
    const Entity material = materialOf(unlit(red), asset);
    const Entity entity = addRenderer({-2.0, 0.0, 0.0}, mesh, material);
    expectColor(render(), center, center - offset, red.head<3>());

    ASSERT_TRUE(world_.destroy(asset));
    EXPECT_FALSE(world_.alive(mesh));
    EXPECT_FALSE(world_.alive(material));
    expectColor(render(), center, center - offset, Eigen::Vector3f::Zero());
    EXPECT_TRUE(world_.has<MeshRenderer>(entity));
    EXPECT_FALSE(tables_.proxy(entity));
    EXPECT_EQ(tables_.geometry().size(), 0U);
    EXPECT_EQ(tables_.materials().size(), 0U);

    // A renderer naming its mesh before the record exists draws once it does.
    const Entity late = world_.create();
    ASSERT_TRUE(world_.set(entity, MeshRenderer{late, {}}));
    synchronize();
    EXPECT_FALSE(tables_.proxy(entity));
    ASSERT_TRUE(world_.set(late, MeshResource{buildGeometry(geometry::planeMesh(2.0F, 2.0F)).unwrap()}));
    expectColor(render(), center, center - offset, Eigen::Vector3f::Ones());
}

TEST_F(RenderTablesTest, SetMaterialsShowWithoutReuploadingGeometry) {
    const Entity material = materialOf(unlit(red));
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), plane(), material);
    expectColor(render(), center, center, red.head<3>());
    const render::RenderProxyHandle proxy = *tables_.proxy(entity);
    const render::GeometryHandle geometry = proxyOf(entity).geometry;
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    ASSERT_TRUE(Material::cast(world_, material).unwrap().set(unlit(blue)));
    expectColor(render(), center, center, blue.head<3>());
    EXPECT_EQ(*tables_.proxy(entity), proxy);
    EXPECT_EQ(proxyOf(entity).geometry, geometry);
    EXPECT_EQ(tables_.materials().size(), 1U);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads);

    world_.write<MeshRenderer>(entity)->get().materials[0] = materialOf(unlit(red));
    expectColor(render(), center, center, red.head<3>());
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads);
}

TEST_F(RenderTablesTest, SlotsWithoutAMaterialRecordDrawTheDefaultLitMaterial) {
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), plane(), {});
    expectColor(render(), center, center, Eigen::Vector3f::Ones());
    ASSERT_EQ(tables_.materials().size(), 1U);
    EXPECT_EQ(tables_.materials().rows().begin()->value->id().string(), "materials/default_lit");

    const Entity material = materialOf(unlit(red));
    world_.write<MeshRenderer>(entity)->get().materials[0] = material;
    expectColor(render(), center, center, red.head<3>());
    ASSERT_TRUE(world_.destroy(material));
    expectColor(render(), center, center, Eigen::Vector3f::Ones());
}

TEST_F(RenderTablesTest, DynamicWritesUpdateTheGeometryInPlace) {
    const Entity mesh = plane(render::GeometryUsage::Dynamic);
    const Entity entity = addRenderer(Eigen::Vector3d::Zero(), mesh, materialOf(lit(blue)));
    expectColor(render(), center, center, blue.head<3>());
    const render::GeometryHandle geometry = proxyOf(entity).geometry;
    const render::SceneTelemetry before = frame_->telemetry().scene;

    auto written = Mesh::cast(world_, mesh).unwrap().write(translated(mesh, {0.0F, 0.0F, 2.0F}));
    ASSERT_TRUE(written) << written.unwrap_err();
    const render::Image hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_EQ(proxyOf(entity).geometry, geometry);
    EXPECT_NEAR(tables_.geometry().find(geometry).unwrap().get().value.bounds.center().z(), 2.0F, 1.0e-5F);
    EXPECT_EQ(frame_->telemetry().scene.geometry_writes, before.geometry_writes + 1);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, before.geometry_uploads);
}

TEST_F(RenderTablesTest, ReplacementsSetTheirRowEvenWhenWritesFollowThem) {
    const Entity mesh = meshOf(quad(0), render::GeometryUsage::Dynamic);
    addRenderer(Eigen::Vector3d::Zero(), mesh, materialOf(lit(blue)));
    expectColor(render(), center, center, blue.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    // Between two synchronizations the record takes a new topology with the same sections, and then writes of it,
    // which the row cannot take in place.
    const Mesh record = Mesh::cast(world_, mesh).unwrap();
    ASSERT_TRUE(record.set(buildGeometry(quad(1), render::GeometryUsage::Dynamic).unwrap()));
    ASSERT_EQ(record.geometry().sections, (tables_.geometry().rows().begin()->value.sections));
    ASSERT_TRUE(record.write(translated(mesh, {0.0F, 0.0F, 2.0F})));
    ASSERT_TRUE(record.write(translated(mesh, {2.0F, 0.0F, 0.0F})));
    const render::Image hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center + offset, blue.head<3>());
    EXPECT_GT(frame_->telemetry().scene.geometry_uploads, uploads);
}

TEST_F(RenderTablesTest, NewGeometryDrawsInItsRow) {
    const Entity mesh = plane();
    addRenderer(Eigen::Vector3d::Zero(), mesh, materialOf(lit(blue)));
    expectColor(render(), center, center, blue.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    auto built = buildGeometry(*translated(mesh, {0.0F, 0.0F, 2.0F})->mesh);
    ASSERT_TRUE(built) << built.unwrap_err();
    auto set = Mesh::cast(world_, mesh).unwrap().set(std::move(built).unwrap());
    ASSERT_TRUE(set) << set.unwrap_err();
    const render::Image hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_GT(frame_->telemetry().scene.geometry_uploads, uploads);
    EXPECT_EQ(tables_.geometry().size(), 1U);
}

TEST_F(RenderTablesTest, MeshInstancesDrawAndPickEachInstance) {
    const Entity entity = addRenderer({0.0, 0.0, 2.0}, plane(), materialOf(unlit(red)));
    const auto placedAt = [](const Eigen::Vector3d &position) {
        return SpaceTransform(utils::RigidTransform<f64, 3>::from({}, position).unwrap());
    };
    ASSERT_TRUE(world_.emplace(
        entity, MeshInstances{{placedAt({-2.0, 0.0, -2.0}), placedAt({2.0, 0.0, -2.0}), placedAt({0.0, 0.0, 0.0})}}));
    const std::array<std::array<int, 2>, 4> pixels{
        {{center, center - offset}, {center, center + offset}, {center + offset, center}, {center, center}}};
    const std::array<u32, 4> drawn = objectIds(pixels);
    for (u32 instance = 0; instance < 3; ++instance) {
        const auto picked = tables_.pick(drawn[instance]);
        ASSERT_TRUE(picked) << instance;
        EXPECT_EQ(picked->entity, entity);
        EXPECT_EQ(picked->instance, instance);
    }
    EXPECT_EQ(drawn[3], 0U);

    // Moving instances keeps their ids.
    ASSERT_TRUE(world_.set(
        entity, MeshInstances{{placedAt({-2.0, 0.0, -2.0}), placedAt({2.0, 0.0, -2.0}), placedAt({0.0, 0.0, -2.0})}}));
    const std::array<u32, 4> moved = objectIds(pixels);
    EXPECT_EQ(moved[0], drawn[0]);
    EXPECT_EQ(moved[1], drawn[1]);
    EXPECT_EQ(moved[2], 0U);
    EXPECT_EQ(moved[3], drawn[2]);

    ASSERT_TRUE(world_.set(entity, MeshInstances{}));
    EXPECT_EQ(objectIds(pixels), (std::array<u32, 4>{}));
    EXPECT_FALSE(tables_.proxy(entity));
    EXPECT_FALSE(tables_.pick(drawn[0]));
}

TEST_F(RenderTablesTest, TerrainRenderersDrawTheirPatch) {
    const Mesh terrain = Mesh::spawn(world_, "terrain", {}, facingPatch(2.0)).unwrap();
    addRenderer({-2.0, 0.0, 0.0}, terrain.entity(), materialOf(unlit(red)));
    render::Image hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    ASSERT_TRUE(terrain.set(facingPatch(8.0)));
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    EXPECT_EQ(tables_.geometry().size(), 1U);
}

TEST_F(RenderTablesTest, SelectedEntitiesAndWhatTheyOwnAreSelectedAndPick) {
    const Entity material = materialOf(unlit(red));
    const Entity owner = addRenderer({-2.0, 0.0, 0.0}, plane(), material);
    const Entity part = addRenderer({0.0, 0.0, 2.0}, plane(), material, owner);
    ASSERT_TRUE(world_.emplace(part, world::OwnedBy{owner}));
    const Entity other = addRenderer({2.0, 0.0, 0.0}, plane(), materialOf(unlit(blue)));
    const std::array<std::array<int, 2>, 4> pixels{
        {{center, center - offset}, {center + offset, center - offset}, {center, center + offset}, {center, center}}};

    const std::array<u32, 4> drawn = objectIds(pixels);
    EXPECT_EQ(pickedEntity(drawn[0]), owner);
    EXPECT_EQ(pickedEntity(drawn[1]), part);
    EXPECT_EQ(pickedEntity(drawn[2]), other);
    EXPECT_EQ(drawn[3], 0U);
    EXPECT_FALSE(tables_.pick(drawn[3]));
    for (const u32 id : drawn) {
        EXPECT_EQ(id & render::selected_object_bit, 0U);
    }

    ASSERT_TRUE(world_.emplace(owner, Selected{}));
    const std::array<u32, 4> selected = objectIds(pixels);
    EXPECT_EQ(selected[0], drawn[0] | render::selected_object_bit);
    EXPECT_EQ(selected[1], drawn[1] | render::selected_object_bit);
    EXPECT_EQ(selected[2], drawn[2]);
    EXPECT_EQ(pickedEntity(selected[1]), part);

    // A part leaving its owner leaves its selection; joining a selected owner takes it.
    ASSERT_TRUE(world_.remove<world::OwnedBy>(part));
    EXPECT_EQ(objectIds(pixels)[1], drawn[1]);
    ASSERT_TRUE(world_.emplace(part, world::OwnedBy{owner}));
    EXPECT_EQ(objectIds(pixels)[1], selected[1]);

    ASSERT_TRUE(world_.remove<Selected>(owner));
    EXPECT_EQ(objectIds(pixels), drawn);

    // Destroying the owner takes its part's proxy with it.
    ASSERT_TRUE(world_.destroy(owner));
    synchronize();
    EXPECT_EQ(tables_.renderScene().size(), 1U);
}

TEST_F(RenderTablesTest, SkinnedRenderersDrawWhereTheirJointsPlaceThem) {
    const Entity entity = addRenderer({-2.0, 0.0, 0.0}, meshOf(skinnedQuad()), materialOf(unlit(red)));
    const std::array<Entity, 2> joints{world_.create(), world_.create()};
    ASSERT_TRUE(world_.emplace(joints[0], at({0.0, 0.0, 50.0})));
    ASSERT_TRUE(world_.emplace(joints[1], at({2.0, 0.0, 0.0})));
    ASSERT_TRUE(world_.emplace(entity, Skin{{joints[0], joints[1]}, {}}));
    render::Image hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    expectColor(hdr, center, center - offset, Eigen::Vector3f::Zero());
    // Joint 0 weights nothing, so it must not widen the bounds.
    EXPECT_TRUE(proxyOf(entity).local_bounds.center().isApprox(Eigen::Vector3f(4.0F, 0.0F, 0.0F)));
    EXPECT_FLOAT_EQ(proxyOf(entity).local_bounds.sizes().z(), 2.0F);

    // Moving an entity no skin names keeps the pose, which uploads nothing.
    const u64 uploads = frame_->telemetry().scene.kind_data_uploads;
    ASSERT_TRUE(world_.set(camera_, ParentFromLocal{world_.get<ParentFromLocal>(camera_)->get()}));
    hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    EXPECT_EQ(frame_->telemetry().scene.kind_data_uploads, uploads);

    // A new pose writes the bones its batches already bind, so posing every frame rebuilds no batches.
    const u64 batch_builds = frame_->telemetry().scene.batch_builds;
    ASSERT_TRUE(world_.set(joints[1], at({0.0, 0.0, 2.0})));
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, red.head<3>());
    EXPECT_GT(frame_->telemetry().scene.kind_data_uploads, uploads);
    EXPECT_EQ(frame_->telemetry().scene.batch_builds, batch_builds);
    // The skinned surface moved with its joint, and the frame after the pose stands still.
    const auto moved_motion = objectMotion().atF32<2>(static_cast<u32>(center + offset), static_cast<u32>(center));
    EXPECT_GT(std::hypot(moved_motion[0], moved_motion[1]), 0.01F);
    hdr = render();
    const render::Image settled_motion = objectMotion();
    usize nonzero_motion = 0;
    for (usize i = 0; i < settled_motion.valueCount(); ++i) {
        if (settled_motion.dataF32()[i] != 0.0F) {
            ++nonzero_motion;
        }
    }
    EXPECT_EQ(nonzero_motion, 0U);
    EXPECT_EQ(frame_->telemetry().scene.batch_builds, batch_builds);

    // The inverse bind takes the joint's placement out, so the quad draws at the world origin.
    world_.write<Skin>(entity)->get().inverse_binds = {
        Eigen::Matrix4d::Identity(), utils::RigidTransform<f64, 3>::from({}, {0.0, 0.0, -2.0}).unwrap().matrix()};
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    expectColor(hdr, center + offset, center, Eigen::Vector3f::Zero());

    ASSERT_TRUE(world_.destroy(joints[1]));
    auto synchronized = tables_.synchronize(world_);
    ASSERT_FALSE(synchronized);
    EXPECT_NE(synchronized.unwrap_err().find("is not placed"), std::string::npos) << synchronized.unwrap_err();
    EXPECT_FALSE(tables_.proxy(entity));
    auto valid = tables_.validate(world_);
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

TEST_F(RenderTablesTest, SkinnedMeshesWithoutASkinDrawInTheirBindPose) {
    const Entity mesh = meshOf(skinnedQuad());
    const Entity entity = addRenderer({-2.0, 0.0, 0.0}, mesh, materialOf(lit(blue)));
    render::Image hdr = render();
    expectColor(hdr, center, center - offset, blue.head<3>());
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    EXPECT_EQ(tables_.geometry().find(proxyOf(entity).geometry).unwrap().get().value.kind, render::skinnedMeshKind());
    const std::shared_ptr<const render::GeometryKindData> kind_data = proxyOf(entity).kind_data;
    const auto *pose = dynamic_cast<const render::SkinPose *>(kind_data.get());
    ASSERT_NE(pose, nullptr);
    EXPECT_EQ(pose->jointCount(), 2U);

    // A new mesh under the same pose draws the new mesh.
    auto moved = buildGeometry(*translated(mesh, {4.0F, 0.0F, 0.0F})->mesh);
    ASSERT_TRUE(moved) << moved.unwrap_err();
    ASSERT_TRUE(Mesh::cast(world_, mesh).unwrap().set(std::move(moved).unwrap()));
    hdr = render();
    EXPECT_EQ(proxyOf(entity).kind_data, kind_data);
    expectColor(hdr, center, center + offset, blue.head<3>());
    expectColor(hdr, center, center - offset, Eigen::Vector3f::Zero());
}

TEST_F(RenderTablesTest, ImportedMapsAndBlendModesDraw) {
    render::material::LitMaterialDesc masked = render::material::phongLitMaterial();
    masked.base_color_map = importHalfMask();
    masked.blend = MaterialBlend::Masked;
    addRenderer({-2.0, 0.0, 0.0}, plane(), materialOf(share(render::material::makeLitMaterial(masked))));
    const Eigen::Vector4f glass(blue.x(), blue.y(), blue.z(), 0.5F);
    addRenderer({2.0, 0.0, 0.0}, plane(),
                materialOf(share(render::material::makeLitMaterial(render::material::phongLitMaterial(glass)))));
    const render::Image hdr = render();

    // The mask's left texel is transparent, so only the right half of the masked plane draws.
    expectColor(hdr, center, center - offset - 4, Eigen::Vector3f::Zero());
    expectColor(hdr, center, center - offset + 4, Eigen::Vector3f::Ones());
    expectColor(hdr, center, center + offset, blue.head<3>() * 0.5F);
    EXPECT_EQ(tables_.materials().size(), 2U);
}

TEST_F(RenderTablesTest, TablesOfAWorldDerivingNoProxiesRefuseToSynchronize) {
    world::World bare;
    RenderTables tables(bare);
    auto synchronized = tables.synchronize(bare);
    ASSERT_FALSE(synchronized);
    EXPECT_NE(synchronized.unwrap_err().find("RenderProxies"), std::string::npos) << synchronized.unwrap_err();
}

utils::Rotation<f64, 3> about(const Eigen::Vector3d &axis, f64 radians) {
    return utils::Rotation<f64, 3>::nearest(Eigen::AngleAxisd(radians, axis).toRotationMatrix()).unwrap();
}

TEST_F(RenderTablesTest, CamerasLookDownTheirLocalMinusZWhateverTheirScale) {
    const Entity rig = world_.create();
    ASSERT_TRUE(world_.emplace(rig, ParentFromLocal{{},
                                                    utils::VectorScaleTransform<f64, 3>::from(
                                                        about(Eigen::Vector3d::UnitY(), EIGEN_PI / 2),
                                                        Eigen::Vector3d::Constant(3.0), Eigen::Vector3d(1.0, 0.0, 0.0))
                                                        .unwrap()}));
    const Entity camera = world_.create();
    EXPECT_FALSE(Camera::cast(world_, camera));
    ASSERT_TRUE(world_.emplace(camera, CameraLens{EIGEN_PI / 2, 1.0, 100.0}));
    EXPECT_FALSE(Camera::cast(world_, camera)) << "an unplaced camera has no view";
    ASSERT_TRUE(world_.emplace(camera, at({0.0, 0.0, 2.0}, rig)));

    const auto placed = Camera::cast(world_, camera);
    ASSERT_TRUE(placed) << placed.unwrap_err();
    const render::FrameView view = placed.unwrap().frameView(2.0);
    EXPECT_TRUE(view.position.isApprox(Eigen::Vector3d(7.0, 0.0, 0.0), 1e-12)) << view.position;
    const Eigen::Vector4f forward = view.view * Eigen::Vector4f(-1.0F, 0.0F, 0.0F, 0.0F);
    EXPECT_TRUE(forward.isApprox(Eigen::Vector4f(0.0F, 0.0F, -1.0F, 0.0F), 1e-6F)) << forward.transpose();
    EXPECT_TRUE(view.view.col(3).isApprox(Eigen::Vector4f::UnitW())) << "the view is camera-relative";
    EXPECT_FLOAT_EQ(view.projection(0, 0), 0.5F);
    EXPECT_FLOAT_EQ(view.projection(1, 1), 1.0F);
}

TEST_F(RenderTablesTest, TheSunLightsAlongItsLocalMinusZAndIsTheOnlyOne) {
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
    const auto lit_world = frameLighting(world_);
    ASSERT_TRUE(lit_world) << lit_world.unwrap_err();
    EXPECT_TRUE(lit_world.unwrap().direction.isApprox(Eigen::Vector3f::UnitY(), 1e-6F)) << lit_world.unwrap().direction;
    EXPECT_EQ(lit_world.unwrap().radiance, Eigen::Vector3f::Constant(2.0F));

    ASSERT_TRUE(world_.emplace(unplaced, at(Eigen::Vector3d::Zero())));
    EXPECT_FALSE(frameLighting(world_));
}

} // namespace
} // namespace vernon
