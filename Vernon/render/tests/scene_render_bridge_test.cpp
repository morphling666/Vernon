#include "asset/asset_service.h"
#include "geometry/surface_mesh/shapes.h"
#include "geometry/surface_mesh/skin.h"
#include "render/frame/frame_graph.h"
#include "render/light/light.h"
#include "render/material/asset/surface_material.h"
#include "render/readback.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "render/texture/texture_storage.h"
#include "scene/imported_mesh.h"
#include "scene/scene_render_bridge.h"
#include "tests/common.h"
#include "utils/transform.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include <array>
#include <chrono>
#include <filesystem>
#include <utility>
#include <vector>

namespace vernon {
namespace {

using render::material::MaterialBlend;

/// Planes 2 m wide in the xz plane under a camera 10 m up the y axis looking down, with +x to the right and -z up on
/// screen. Lighting is ambient only, so a lit surface shows its base color and an unlit one its color.
class SceneRenderBridgeTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;
    static constexpr int center = 32;
    // Where a plane centered 2 m off the axis lands on screen.
    static constexpr int offset = 15;

    void SetUp() override {
        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0F, 10.0F, 0.0F);
        param.focus = Eigen::Vector3f::Zero();
        param.width = static_cast<f32>(size);
        param.height = static_cast<f32>(size);
        camera_ = std::make_shared<PerspectiveCamera>(param, -Eigen::Vector3f::UnitZ());
        scene_.addCamera(camera_);
        bridge_ = std::make_unique<SceneRenderBridge>(scene_);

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

    /// An object with a component built from `mesh`; a null material leaves its slots without one.
    static std::pair<std::shared_ptr<Object>, MeshComponent *>
    meshObject(const Eigen::Vector3f &position, const MaterialRef &material,
               geometry::SurfaceMesh mesh = geometry::planeMesh(2.0F, 2.0F), MeshDocument document = MeshDocument::Drop,
               render::GeometryUsage usage = render::GeometryUsage::Static) {
        auto object = std::make_shared<Object>();
        auto *component = object->addGeometryComponent<MeshComponent>();
        auto built = component->build(std::move(mesh), document, usage);
        EXPECT_TRUE(built) << built.unwrap_err();
        if (material != nullptr) {
            component->setMaterial(material);
        }
        object->translate(position);
        return {object, component};
    }

    MeshComponent *addPlane(const Eigen::Vector3f &position, const MaterialRef &material,
                            geometry::SurfaceMesh mesh = geometry::planeMesh(2.0F, 2.0F),
                            MeshDocument document = MeshDocument::Drop,
                            render::GeometryUsage usage = render::GeometryUsage::Static) {
        auto [object, component] = meshObject(position, material, std::move(mesh), document, usage);
        scene_.addObject(object, false);
        objects_.push_back(object);
        return component;
    }

    static MaterialRef share(Result<render::material::MaterialInstance, std::string> built) {
        EXPECT_TRUE(built) << built.unwrap_err();
        return built ? std::make_shared<const render::material::MaterialInstance>(std::move(built).unwrap()) : nullptr;
    }

    static MaterialRef unlitMaterial(const Eigen::Vector4f &color) {
        render::material::UnlitMaterialDesc desc;
        desc.color = color;
        return share(render::material::makeUnlitMaterial(desc));
    }

    static MaterialRef litMaterial(const Eigen::Vector4f &base_color) {
        render::material::LitMaterialDesc desc;
        desc.base_color = base_color;
        desc.metallic = 0.0F;
        desc.roughness = 0.5F;
        return share(render::material::makeLitMaterial(desc));
    }

    const std::filesystem::path &scratch() {
        if (scratch_.empty()) {
            scratch_ =
                std::filesystem::temp_directory_path() /
                ("vernon_scene_bridge_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::filesystem::create_directories(scratch_);
        }
        return scratch_;
    }

    /// A 2x1 image imported with nearest sampling: alpha 0 on the left texel and 255 on the right one.
    render::material::MaterialTexture importHalfMask() {
        cv::Mat image(1, 2, CV_8UC4, cv::Scalar(255, 255, 255, 0));
        image.at<cv::Vec4b>(0, 1) = cv::Vec4b(255, 255, 255, 255);
        const std::filesystem::path path = scratch() / "half.png";
        EXPECT_TRUE(cv::imwrite(path.string(), image));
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

    void synchronize() {
        auto synchronized = bridge_->synchronize();
        ASSERT_TRUE(synchronized) << synchronized.unwrap_err();
        auto valid = bridge_->validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
    }

    /// Synchronizes, renders and returns the HDR color, RGBA32F with row 0 at the top.
    cv::Mat render() {
        synchronize();
        if (frame_ == nullptr) {
            auto compiled = render::FrameGraph::compile({{size, size}}, bridge_->renderScene(), bridge_->geometry(),
                                                        bridge_->materials());
            EXPECT_TRUE(compiled) << compiled.unwrap_err();
            if (!compiled) {
                return {};
            }
            frame_ = std::move(compiled).unwrap();
        }
        render::FrameLighting lighting = frameLighting(scene_);
        lighting.ambient = Eigen::Vector3f::Ones();
        auto rendered = frame_->render(frameView(*camera_), lighting, {}, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        for (auto valid : {frame_->validate(), bridge_->validate()}) {
            EXPECT_TRUE(valid) << valid.unwrap_err();
        }
        auto captured = render::captureFloatTexels(frame_->hdrColor());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : cv::Mat(size, size, CV_32FC4, cv::Scalar::all(0.0));
    }

    static void expectColor(const cv::Mat &hdr, int row, int column, const Eigen::Vector3f &color) {
        ASSERT_FALSE(hdr.empty());
        const auto texel = hdr.at<cv::Vec4f>(row, column);
        for (int channel = 0; channel < 3; ++channel) {
            EXPECT_NEAR(texel[channel], color[channel], 2.0F / 255.0F) << row << "," << column << " " << channel;
        }
    }

    Scene scene_;
    std::shared_ptr<PerspectiveCamera> camera_;
    std::unique_ptr<SceneRenderBridge> bridge_;
    std::vector<std::shared_ptr<Object>> objects_;
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;
    std::filesystem::path scratch_;
};

const Eigen::Vector4f red{0.75F, 0.25F, 0.5F, 1.0F};
const Eigen::Vector4f blue{0.25F, 0.5F, 0.75F, 1.0F};

/// The 2 m plane of `planeMesh(2, 2)` with every point weighted fully to joint 1, so its skin needs two joints.
geometry::SurfaceMesh skinnedQuad() {
    ImportedMesh quad;
    quad.points = {{-1, 0, -1}, {-1, 0, 1}, {1, 0, 1}, {1, 0, -1}};
    quad.joints.assign(4, Eigen::Vector4i(1, 0, 0, 0));
    quad.weights.assign(4, Eigen::Vector4f(1, 0, 0, 0));
    quad.addFace({{0}, {1}, {2}, {3}}, 0);
    auto described = describeImportedMesh(quad, "skinned quad");
    EXPECT_TRUE(described) << described.unwrap_err();
    return std::move(described).unwrap();
}

/// `mesh`'s mesh moved by `offset`.
std::shared_ptr<const geometry::SurfaceMesh> translated(const MeshHandle &mesh, const Eigen::Vector3f &offset) {
    geometry::SurfaceMesh moved = *mesh.row().unwrap().get().value.mesh;
    for (Eigen::Vector3f &position : moved.attributes().writable(geometry::attributes::position).unwrap().get()) {
        position += offset;
    }
    return std::make_shared<const geometry::SurfaceMesh>(std::move(moved));
}

/// A flat patch `side` meters across facing the camera on a planet large enough not to bend it visibly.
std::shared_ptr<const render::TerrainPatch> facingPatch(f64 side) {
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
    return std::make_shared<const render::TerrainPatch>(std::move(patch));
}

TEST_F(SceneRenderBridgeTest, TerrainComponentsDrawTheirPatchWhereTheirObjectsAre) {
    auto object = std::make_shared<Object>();
    auto *terrain = object->addGeometryComponent<TerrainComponent>("terrain");
    auto set = terrain->setPatch(facingPatch(2.0));
    ASSERT_TRUE(set) << set.unwrap_err();
    terrain->setMaterial(unlitMaterial(red));
    object->translate({-2.0F, 0.0F, 0.0F});
    scene_.addObject(object, false);
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    const MeshHandle resource = terrain->mesh();
    set = terrain->setPatch(facingPatch(8.0));
    ASSERT_TRUE(set) << set.unwrap_err();
    EXPECT_EQ(terrain->mesh(), resource);
    hdr = render();
    expectColor(hdr, center, center, red.head<3>());
    EXPECT_EQ(bridge_->geometry().size(), 1U);

    scene_.removeObject(object.get(), false);
    synchronize();
    EXPECT_EQ(bridge_->renderScene().size(), 0U);
    EXPECT_EQ(bridge_->geometry().size(), 0U);
    EXPECT_EQ(bridge_->materials().size(), 0U);
}

TEST_F(SceneRenderBridgeTest, ComponentsDrawTheirMaterialsWhereTheirObjectsAre) {
    addPlane({-2.0F, 0.0F, 0.0F}, unlitMaterial(red));
    addPlane({2.0F, 0.0F, 0.0F}, litMaterial(blue));
    cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, red.head<3>());
    expectColor(hdr, center, center + offset, blue.head<3>());
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());

    objects_[1]->translate({0.0F, 0.0F, 2.0F});
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center + offset, blue.head<3>());
    expectColor(hdr, center, center - offset, red.head<3>());
}

TEST_F(SceneRenderBridgeTest, SharedMeshesAndMaterialsHoldOneRowUntilTheirLastUserLeaves) {
    const MaterialRef shared = litMaterial(blue);
    auto *first = addPlane({-2.0F, 0.0F, 0.0F}, shared);
    addPlane({2.0F, 0.0F, 0.0F}, shared)->setMesh(first->mesh());
    addPlane({0.0F, 0.0F, 2.0F}, unlitMaterial(red));
    synchronize();
    EXPECT_EQ(bridge_->renderScene().size(), 3U);
    EXPECT_EQ(bridge_->geometry().size(), 2U);
    EXPECT_EQ(bridge_->materials().size(), 2U);

    scene_.removeObject(objects_[0].get(), false);
    EXPECT_FALSE(bridge_->proxy(first));
    synchronize();
    EXPECT_EQ(bridge_->renderScene().size(), 2U);
    EXPECT_EQ(bridge_->geometry().size(), 2U);
    EXPECT_EQ(bridge_->materials().size(), 2U);

    scene_.removeObject(objects_[1].get(), false);
    synchronize();
    EXPECT_EQ(bridge_->renderScene().size(), 1U);
    EXPECT_EQ(bridge_->geometry().size(), 1U);
    EXPECT_EQ(bridge_->materials().size(), 1U);
}

TEST_F(SceneRenderBridgeTest, SetMaterialsShowOnTheNextSynchronizeWithoutReuploadingGeometry) {
    auto *component = addPlane(Eigen::Vector3f::Zero(), unlitMaterial(red));
    expectColor(render(), center, center, red.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    component->setMaterial(unlitMaterial(blue));
    expectColor(render(), center, center, blue.head<3>());
    EXPECT_EQ(bridge_->materials().size(), 1U);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads);

    // Equal contents share a row, whichever instance holds them.
    component->setMaterial(unlitMaterial(blue));
    synchronize();
    EXPECT_EQ(bridge_->materials().size(), 1U);
}

TEST_F(SceneRenderBridgeTest, GroupsWithoutAMaterialDrawTheDefaultLitMaterial) {
    addPlane(Eigen::Vector3f::Zero(), nullptr);
    expectColor(render(), center, center, Eigen::Vector3f::Ones());
    ASSERT_EQ(bridge_->materials().size(), 1U);
    EXPECT_EQ(bridge_->materials().rows().begin()->value->id().string(), "materials/default_lit");
}

TEST_F(SceneRenderBridgeTest, DynamicWritesUpdateTheGeometryInPlace) {
    auto *component = addPlane(Eigen::Vector3f::Zero(), litMaterial(blue), geometry::planeMesh(2.0F, 2.0F),
                               MeshDocument::Drop, render::GeometryUsage::Dynamic);
    expectColor(render(), center, center, blue.head<3>());
    const render::GeometryHandle geometry =
        bridge_->renderScene().find(*bridge_->proxy(component)).unwrap().get().geometry;
    const render::SceneTelemetry before = frame_->telemetry().scene;

    auto written = MeshRegistry::global().write(component->mesh(), translated(component->mesh(), {0.0F, 0.0F, 2.0F}));
    ASSERT_TRUE(written) << written.unwrap_err();
    const cv::Mat hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_EQ(bridge_->renderScene().find(*bridge_->proxy(component)).unwrap().get().geometry, geometry);
    EXPECT_NEAR(bridge_->geometry().find(geometry).unwrap().get().value.bounds.center().z(), 2.0F, 1.0e-5F);
    EXPECT_EQ(frame_->telemetry().scene.geometry_writes, before.geometry_writes + 1);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, before.geometry_uploads);
}

TEST_F(SceneRenderBridgeTest, EditedDocumentsDrawTheirNewRevision) {
    auto *component =
        addPlane(Eigen::Vector3f::Zero(), litMaterial(blue), geometry::planeMesh(2.0F, 2.0F), MeshDocument::Keep);
    expectColor(render(), center, center, blue.head<3>());
    const u64 uploads = frame_->telemetry().scene.geometry_uploads;

    auto edited = component->edit([](geometry::SurfaceMesh &mesh) -> Result<Unit, std::string> {
        auto positions = mesh.attributes().writable(geometry::attributes::position);
        if (!positions) {
            return Err(std::move(positions).unwrap_err());
        }
        for (Eigen::Vector3f &position : positions.unwrap().get()) {
            position.z() += 2.0F;
        }
        return Ok(unit);
    });
    ASSERT_TRUE(edited) << edited.unwrap_err();
    const cv::Mat hdr = render();
    expectColor(hdr, center, center, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, blue.head<3>());
    EXPECT_GT(frame_->telemetry().scene.geometry_uploads, uploads);
    EXPECT_EQ(bridge_->geometry().size(), 1U);
}

TEST_F(SceneRenderBridgeTest, SelectedObjectsAndTheirDescendantsAreSelectedAndPickByOwner) {
    const std::shared_ptr<Object> parent = meshObject({-2.0F, 0.0F, 0.0F}, unlitMaterial(red)).first;
    const std::shared_ptr<Object> child = meshObject({0.0F, 0.0F, 2.0F}, unlitMaterial(red)).first;
    parent->packIntoGroup(child.get());
    scene_.addObject(parent, false);
    objects_.push_back(child);
    addPlane({2.0F, 0.0F, 0.0F}, unlitMaterial(blue));
    Object *other = objects_.back().get();

    const auto ids = [&]() {
        render();
        std::array<u32, 4> texels{};
        const std::array<std::array<int, 2>, 4> pixels{{{center, center - offset},
                                                        {center + offset, center - offset},
                                                        {center, center + offset},
                                                        {center, center}}};
        for (usize at = 0; at < pixels.size(); ++at) {
            auto texel = render::captureUIntTexel(frame_->objectIds(), pixels[at][1], pixels[at][0]);
            EXPECT_TRUE(texel) << texel.unwrap_err();
            texels[at] = texel ? texel.unwrap() : 0;
        }
        return texels;
    };
    std::array<u32, 4> drawn = ids();
    EXPECT_EQ(bridge_->objectAt(drawn[0]).value_or(nullptr), parent.get());
    EXPECT_EQ(bridge_->objectAt(drawn[1]).value_or(nullptr), child.get());
    EXPECT_EQ(bridge_->objectAt(drawn[2]).value_or(nullptr), other);
    EXPECT_EQ(drawn[3], 0U);
    EXPECT_FALSE(bridge_->objectAt(drawn[3]));
    for (const u32 id : drawn) {
        EXPECT_EQ(id & render::selected_object_bit, 0U);
    }

    bridge_->setSelection({parent.get()});
    const std::array<u32, 4> selected = ids();
    EXPECT_EQ(selected[0], drawn[0] | render::selected_object_bit);
    EXPECT_EQ(selected[1], drawn[1] | render::selected_object_bit);
    EXPECT_EQ(selected[2], drawn[2]);
    EXPECT_EQ(bridge_->objectAt(selected[1]).value_or(nullptr), child.get());

    bridge_->setSelection({});
    EXPECT_EQ(ids(), drawn);
}

TEST_F(SceneRenderBridgeTest, SkinnedComponentsDrawWhereTheirJointsPlaceThem) {
    auto *component = addPlane({-2.0F, 0.0F, 0.0F}, unlitMaterial(red), skinnedQuad());
    std::array<utils::Transform3f, 2> joints;
    joints[0].translate({0.0F, 0.0F, 50.0F});
    joints[1].translate({2.0F, 0.0F, 0.0F});
    component->setSkin(std::make_shared<SkinComponent>(std::vector<utils::Transform3f *>{&joints[0], &joints[1]},
                                                       std::vector<Eigen::Matrix4f>(2, Eigen::Matrix4f::Identity())));
    cv::Mat hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    expectColor(hdr, center, center - offset, Eigen::Vector3f::Zero());
    const render::RenderProxy &proxy = bridge_->renderScene().find(*bridge_->proxy(component)).unwrap().get();
    // Joint 0 weights nothing, so it must not widen the bounds.
    EXPECT_TRUE(proxy.local_bounds.center().isApprox(Eigen::Vector3f(4.0F, 0.0F, 0.0F)));
    EXPECT_FLOAT_EQ(proxy.local_bounds.sizes().z(), 2.0F);

    const u64 uploads = frame_->telemetry().scene.pose_uploads;
    hdr = render();
    expectColor(hdr, center, center + offset, red.head<3>());
    EXPECT_EQ(frame_->telemetry().scene.pose_uploads, uploads);

    joints[1].translate({-2.0F, 0.0F, 2.0F});
    hdr = render();
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    expectColor(hdr, center + offset, center, red.head<3>());
    EXPECT_GT(frame_->telemetry().scene.pose_uploads, uploads);
}

TEST_F(SceneRenderBridgeTest, SkinnedMeshesWithoutASkinDrawInTheirBindPose) {
    auto *component = addPlane({-2.0F, 0.0F, 0.0F}, litMaterial(blue), skinnedQuad());
    const cv::Mat hdr = render();
    expectColor(hdr, center, center - offset, blue.head<3>());
    expectColor(hdr, center, center + offset, Eigen::Vector3f::Zero());
    const render::RenderProxy &proxy = bridge_->renderScene().find(*bridge_->proxy(component)).unwrap().get();
    EXPECT_EQ(bridge_->geometry().find(proxy.geometry).unwrap().get().value.kind, render::GeometryKind::SkinnedMesh);
    ASSERT_NE(proxy.pose, nullptr);
    EXPECT_EQ(proxy.pose->jointCount(), 2U);
}

TEST_F(SceneRenderBridgeTest, ImportedMapsAndBlendModesDraw) {
    render::material::LitMaterialDesc masked = render::material::phongLitMaterial();
    masked.base_color_map = importHalfMask();
    masked.blend = MaterialBlend::Masked;
    addPlane({-2.0F, 0.0F, 0.0F}, share(render::material::makeLitMaterial(masked)));
    const Eigen::Vector4f glass(blue.x(), blue.y(), blue.z(), 0.5F);
    addPlane({2.0F, 0.0F, 0.0F}, share(render::material::makeLitMaterial(render::material::phongLitMaterial(glass))));
    const cv::Mat hdr = render();

    // The mask's left texel is transparent, so only the right half of the masked plane draws.
    expectColor(hdr, center, center - offset - 4, Eigen::Vector3f::Zero());
    expectColor(hdr, center, center - offset + 4, Eigen::Vector3f::Ones());
    expectColor(hdr, center, center + offset, blue.head<3>() * 0.5F);
    EXPECT_EQ(bridge_->materials().size(), 2U);
}

TEST_F(SceneRenderBridgeTest, FrameInputsComeFromTheActiveCameraAndTheFirstSun) {
    scene_.addLight(
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0.0F, -1.0F, -1.0F), Eigen::Vector3f(1.0F, 2.0F, 3.0F)));
    const render::FrameLighting lighting = frameLighting(scene_);
    EXPECT_TRUE(lighting.direction.isApprox(Eigen::Vector3f(0.0F, 1.0F, 1.0F).normalized()));
    EXPECT_EQ(lighting.radiance, Eigen::Vector3f(1.0F, 2.0F, 3.0F));

    camera_->translate({1.0F, 2.0F, 3.0F});
    const render::FrameView view = frameView(*camera_);
    EXPECT_FALSE(camera_->position().isApprox(Eigen::Vector3f(0.0F, 10.0F, 0.0F)));
    EXPECT_EQ(view.position, camera_->position().cast<f64>());
    const Eigen::Vector4f world(4.0F, -5.0F, 6.0F, 1.0F);
    Eigen::Vector4f relative = world;
    relative.head<3>() -= view.position.cast<f32>();
    EXPECT_TRUE((view.view * relative).isApprox(camera_->view() * world, 1.0e-5F));
    EXPECT_EQ(view.projection, camera_->projection());
}

} // namespace
} // namespace vernon
