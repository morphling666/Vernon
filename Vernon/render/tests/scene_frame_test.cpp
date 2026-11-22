#include "env.h"
#include "gltf_scene.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "render/frame/frame_graph.h"
#include "render/frame/selection_outline.h"
#include "render/readback.h"
#include "render/texture/texture_storage.h"
#include "scene/camera.h"
#include "scene/render_records.h"
#include "scene/render_tables.h"
#include "testing/common.h"

#include <gtest/gtest.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon {
namespace {

using render::testing::loadAnimationOnly;
using render::testing::loadGLTF;

/// The scenes of the legacy forward, shadow and outline pass tests, spawned into a world and drawn by the frame graph
/// through the world's render tables from the legacy tests' camera.
class SceneFrameTest : public AppTestEnvironment {
protected:
    static constexpr std::array<u32, 2> extent{512, 384};

    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        world_.addDerivation<RenderProxies>();
        const Eigen::Vector3d eye(0.0, 2.0, 6.0);
        camera_ = place(lookingAlong(eye, Eigen::Vector3d(0.0, 1.0, 0.0) - eye));
        ASSERT_TRUE(world_.set(camera_, CameraLens{}));
        auto animation = test_app.schedule().add<SkinAnimationSystem>(world_);
        ASSERT_TRUE(animation) << animation.unwrap_err();
        animation_ = &animation.unwrap().get();

        render::Texture2DDescriptor descriptor;
        descriptor.size = extent;
        descriptor.format = render::TextureFormat::RGBA8UNorm;
        descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
        ASSERT_TRUE(display_.createTexture(render::defaultResidentStorage(), descriptor, {}));
    }

    void TearDown() override { frame_.reset(); }

    void addSun(f32 radiance) {
        const world::Entity sun = place(lookingAlong(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, -1.0, -1.0)));
        world_.set(sun, Sunlight{Eigen::Vector3f::Constant(radiance)}).expect("a new sun is alive");
    }

    /// Marry standing on the floor; returns Marry.
    world::Entity loadMarryOnTheFloor() {
        const std::string models = vernon_base_dir + "assets/builtin/models/obj/";
        const world::Entity marry = loadModel(models + "marry/Marry.obj");
        loadModel(models + "floor/floor.obj");
        return marry;
    }

    void loadMannequin() {
        const std::string models = vernon_base_dir + "assets/third_party/models/gltf/";
        loadGLTF(world_, *animation_, models + "mannequin/mannequin.gltf");
        loadAnimationOnly(*animation_, models + "idle/idle.gltf");
        loadAnimationOnly(*animation_, models + "walk_forward/walk_forward.gltf");
    }

    void select(world::Entity entity) { world_.set(entity, Selected{}).expect("a loaded model is alive"); }

    /// Advances five frames, as the legacy tests did, and draws what they leave; BGRA8 with row 0 at the top.
    cv::Mat render(render::FrameSettings settings, const Eigen::Vector3f &ambient = Eigen::Vector3f::Zero()) {
        for (int frame = 0; frame < 5; ++frame) {
            auto updated = test_app.update();
            EXPECT_TRUE(updated) << updated.unwrap_err();
        }
        auto synchronized = tables_.synchronize(world_);
        EXPECT_TRUE(synchronized) << synchronized.unwrap_err();
        settings.extent = extent;
        auto compiled =
            render::FrameGraph::compile(settings, tables_.renderScene(), tables_.geometry(), tables_.materials());
        EXPECT_TRUE(compiled) << compiled.unwrap_err();
        if (!compiled) {
            return {};
        }
        frame_ = std::move(compiled).unwrap();
        // The legacy look: a fixed exposure saturating near luminance 1 and no bloom. Auto exposure would meter the
        // black background that fills most of the frame.
        render::FramePost post;
        post.exposure.mode = render::ExposureMode::Fixed;
        post.bloom_intensity = 0.0F;
        auto lighting = frameLighting(world_);
        auto view = Camera::cast(world_, camera_);
        EXPECT_TRUE(lighting) << lighting.unwrap_err();
        EXPECT_TRUE(view) << view.unwrap_err();
        if (!lighting || !view) {
            return {};
        }
        lighting.unwrap().ambient = ambient;
        auto rendered = frame_->render(view.unwrap().frameView(static_cast<f64>(extent[0]) / extent[1]),
                                       lighting.unwrap(), post, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        for (auto valid : {frame_->validate(), tables_.validate(world_), world_.validate()}) {
            EXPECT_TRUE(valid) << valid.unwrap_err();
        }
        auto captured = render::captureTexture(display_);
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : cv::Mat();
    }

    void expectGolden(const cv::Mat &captured, const std::string &name) {
        ASSERT_FALSE(captured.empty());
        goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/" + name);
    }

    world::World world_{world::WorldOptions{1}};
    world::Entity camera_;
    RenderTables tables_{world_};
    SkinAnimationSystem *animation_{nullptr};
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;

private:
    /// At `position` with local -Z along `forward` and local +Y as near world +Y as it can be.
    static SpaceTransform lookingAlong(const Eigen::Vector3d &position, const Eigen::Vector3d &forward) {
        const Eigen::Vector3d back = -forward.normalized();
        const Eigen::Vector3d right = Eigen::Vector3d::UnitY().cross(back).normalized();
        Eigen::Matrix3d axes;
        axes << right, back.cross(right), back;
        return utils::RigidTransform<f64, 3>::from(utils::Rotation<f64, 3>::nearest(axes).unwrap(), position).unwrap();
    }

    world::Entity place(SpaceTransform world_from_local) {
        const world::Entity entity = world_.create();
        world_.set(entity, ParentFromLocal{{}, std::move(world_from_local)}).expect("a new entity is alive");
        return entity;
    }

    /// The first node of the model file.
    world::Entity loadModel(const std::string &path) {
        auto prefab = importModel(path);
        EXPECT_TRUE(prefab) << prefab.unwrap_err();
        if (!prefab) {
            return {};
        }
        auto spawned = spawn(world_, *prefab.unwrap());
        EXPECT_TRUE(spawned) << spawned.unwrap_err();
        return spawned ? spawned.unwrap().nodes.front() : world::Entity{};
    }
};

render::FrameSettings shadowSettings(u32 cascades, u32 resolution) {
    render::FrameSettings settings;
    settings.shadows.cascades = cascades;
    settings.shadows.resolution = resolution;
    return settings;
}

TEST_F(SceneFrameTest, MarryCastsHerShadowOnTheFloor) {
    addSun(1.0F);
    loadMarryOnTheFloor();
    expectGolden(render(shadowSettings(render::max_shadow_cascades, 2048)), "frame_shadow.png");
}

TEST_F(SceneFrameTest, MarryWithoutShadows) {
    addSun(1.0F);
    loadMarryOnTheFloor();
    expectGolden(render(shadowSettings(0, 2048)), "frame_noshadow.png");
}

TEST_F(SceneFrameTest, OneShadowCascade) {
    addSun(0.5F);
    loadMarryOnTheFloor();
    expectGolden(render(shadowSettings(1, 1024)), "frame_shadow_1cascade.png");
}

TEST_F(SceneFrameTest, ThreeShadowCascades) {
    addSun(0.5F);
    loadMarryOnTheFloor();
    expectGolden(render(shadowSettings(3, 1024)), "frame_shadow_3cascades.png");
}

render::FrameSettings outlineSettings(std::array<f32, 4> color) {
    render::OutlineStyle style;
    style.color = color;
    style.width = 3;
    render::FrameSettings settings;
    settings.extensions.push_back(std::make_shared<render::SelectionOutline>(style));
    return settings;
}

TEST_F(SceneFrameTest, OutlinesTheSelectedObject) {
    addSun(0.5F);
    select(loadMarryOnTheFloor());
    expectGolden(render(outlineSettings({1.0F, 0.4F, 0.1F, 1.0F})), "frame_outline.png");
}

TEST_F(SceneFrameTest, OutlinesInTheStyleColor) {
    addSun(0.5F);
    select(loadMarryOnTheFloor());
    expectGolden(render(outlineSettings({1.0F, 0.0F, 0.0F, 1.0F})), "frame_outline_red.png");
}

TEST_F(SceneFrameTest, AnimatedDragonWithTranslucentWings) {
    addSun(1.0F);
    loadGLTF(world_, *animation_, vernon_base_dir + "assets/third_party/models/gltf/black_dragon/scene.gltf");
    // The floor is mostly metallic, so without ambient light it reflects the sun away from the camera and shows black.
    const cv::Mat captured = render(shadowSettings(render::max_shadow_cascades, 2048), Eigen::Vector3f::Constant(0.5F));
    expectGolden(captured, "frame_animation.png");
    EXPECT_GT(frame_->telemetry().scene.kind_data_uploads, 0U);
    std::vector<cv::Mat> channels;
    cv::split(captured, channels);
    EXPECT_EQ(cv::countNonZero(channels[3] != 255), 0) << "the display must stay opaque behind translucent wings";
}

TEST_F(SceneFrameTest, WalkClipPosesTheMannequin) {
    addSun(1.0F);
    loadMannequin();
    animation_->setActiveClip(3);
    const cv::Mat captured = render({});
    expectGolden(captured, "frame_multi_animation.png");
    EXPECT_GT(frame_->telemetry().scene.kind_data_uploads, 0U);
}

TEST_F(SceneFrameTest, IkHoldsTheRightHandOnTheWalkCycle) {
    addSun(1.0F);
    loadMannequin();
    animation_->setActiveClip("www.characters3d.com | Walk Forward");
    auto *skeleton = animation_->getSkeleton(0);
    ASSERT_NE(skeleton, nullptr);
    auto ik = test_app.schedule().add<render::testing::IKSystem>(world_, skeleton);
    ASSERT_TRUE(ik) << ik.unwrap_err();
    expectGolden(render({}), "frame_ik.png");
}

TEST_F(SceneFrameTest, VertexColorsTintAMeshWithoutTextureCoordinates) {
    using geometry::PointIndex;
    // Facing the camera around the point it looks at: red corners on the left, blue on the right.
    auto mesh = geometry::SurfaceMesh::fromPolygons({{-1, 0, 0}, {1, 0, 0}, {1, 2, 0}, {-1, 2, 0}}, {4},
                                                    {PointIndex(0), PointIndex(1), PointIndex(2), PointIndex(3)});
    ASSERT_TRUE(mesh) << mesh.unwrap_err();
    const Eigen::Vector4f red(1, 0, 0, 1);
    const Eigen::Vector4f blue(0, 0, 1, 1);
    mesh.unwrap().attributes().writable(geometry::attributes::color0).expect("colors are a corner column").get() = {
        red, blue, blue, red};
    auto geometry = buildGeometry(std::move(mesh).unwrap());
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    ImportedScene scene;
    scene.meshes.push_back({"quad", std::move(geometry).unwrap()});
    scene.materials.push_back({"white", {}, {}});
    ImportedNode &node = scene.nodes.emplace_back();
    node.name = "quad";
    node.renderers.push_back({"quad", 0, {{0, 0}}, none});
    auto prefab = insertModel(scene, asset::AssetId("transient/model/tests/vertex_colored_quad"));
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    ASSERT_TRUE(spawn(world_, *prefab.unwrap()));

    const cv::Mat captured = render({}, Eigen::Vector3f::Ones());
    ASSERT_FALSE(captured.empty());
    const int row = static_cast<int>(extent[1] / 2);
    const int center = static_cast<int>(extent[0] / 2);
    const cv::Vec4b left = captured.at<cv::Vec4b>(row, center - 30);
    const cv::Vec4b right = captured.at<cv::Vec4b>(row, center + 30);
    // BGRA, after a tonemap that desaturates: the side nearer the red corners leans red, the other mirrors it in blue.
    EXPECT_GT(left[2] - left[0], 30) << left;
    EXPECT_GT(right[0] - right[2], 30) << right;
    EXPECT_NEAR(left[2], right[0], 4) << left << right;
    EXPECT_NEAR(left[1], right[1], 12) << left << right;
}

TEST_F(SceneFrameTest, ADeformedMeshDrawsWhereItsParticlesCarryIt) {
    using geometry::PointIndex;
    // At rest the quad faces the camera across the point it looks at; each point is its own particle.
    auto mesh = geometry::SurfaceMesh::fromPolygons(
        {{-1, 0, 0}, {1, 0, 0}, {1, 2, 0}, {-1, 2, 0}}, {3, 3},
        {PointIndex(0), PointIndex(1), PointIndex(2), PointIndex(0), PointIndex(2), PointIndex(3)});
    ASSERT_TRUE(mesh) << mesh.unwrap_err();
    geometry::MeshEmbedding embedding;
    embedding.particles = 4;
    for (i32 point = 0; point < 4; ++point) {
        embedding.corners.emplace_back(point, point, point, point);
        embedding.weights.emplace_back(1.0F, 0.0F, 0.0F, 0.0F);
        embedding.offsets.emplace_back(Eigen::Vector3f::Zero());
        embedding.axes.emplace_back(Eigen::Vector3f::Zero());
    }
    embedding.rings = {{1, 3, 0, 0}, {1, 2, 0, 1}, {2, 2, 3, 1}, {2, 3, 3, 0}};
    auto geometry = buildDeformedGeometry(std::move(mesh).unwrap(), std::move(embedding));
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const world::Entity sheet = world_.create();
    ASSERT_TRUE(world_.set(sheet, ParentFromLocal{}));
    auto record = Mesh::spawn(world_, "deformed quad", sheet, std::move(geometry).unwrap());
    ASSERT_TRUE(record) << record.unwrap_err();
    ASSERT_TRUE(world_.set(sheet, MeshRenderer{record.unwrap().entity(), {}}));
    // The particles carry the quad 2.5 m to the right of where it rests.
    const Eigen::Vector3f shift(2.5F, 0.0F, 0.0F);
    ASSERT_TRUE(world_.set(sheet, Deformation{std::make_shared<const render::DeformedPose>(std::vector<Eigen::Vector3f>{
                                      Eigen::Vector3f(-1, 0, 0) + shift, Eigen::Vector3f(1, 0, 0) + shift,
                                      Eigen::Vector3f(1, 2, 0) + shift, Eigen::Vector3f(-1, 2, 0) + shift})}));

    const cv::Mat captured = render({}, Eigen::Vector3f::Ones());
    ASSERT_FALSE(captured.empty());
    EXPECT_GT(frame_->telemetry().scene.kind_data_uploads, 0U);
    const int row = static_cast<int>(extent[1] / 2);
    const int center = static_cast<int>(extent[0] / 2);
    const cv::Vec4b rest = captured.at<cv::Vec4b>(row, center);
    const cv::Vec4b carried = captured.at<cv::Vec4b>(row, center + 170);
    EXPECT_LT(rest[1], 10) << "nothing draws where the quad rests: " << rest;
    EXPECT_GT(carried[1], 100) << "the quad draws where its particles are: " << carried;
}

TEST_F(SceneFrameTest, AParticleMeshDrawsEachPointOffsetFromItsParticle) {
    using geometry::PointIndex;
    // The quad's points are its offsets from particle 0; particle 1 owns none of them.
    auto mesh = geometry::SurfaceMesh::fromPolygons(
        {{-1, 0, 0}, {1, 0, 0}, {1, 2, 0}, {-1, 2, 0}}, {3, 3},
        {PointIndex(0), PointIndex(1), PointIndex(2), PointIndex(0), PointIndex(2), PointIndex(3)});
    ASSERT_TRUE(mesh) << mesh.unwrap_err();
    auto geometry = buildParticleGeometry(std::move(mesh).unwrap(), {0, 0, 0, 0}, 2);
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const world::Entity cloud = world_.create();
    ASSERT_TRUE(world_.set(cloud, ParentFromLocal{}));
    auto record = Mesh::spawn(world_, "particle quad", cloud, std::move(geometry).unwrap());
    ASSERT_TRUE(record) << record.unwrap_err();
    ASSERT_TRUE(world_.set(cloud, MeshRenderer{record.unwrap().entity(), {}}));
    ASSERT_TRUE(world_.set(cloud, Deformation{std::make_shared<const render::DeformedPose>(std::vector<Eigen::Vector3f>{
                                      Eigen::Vector3f(2.5F, 0.0F, 0.0F), Eigen::Vector3f(-40.0F, 0.0F, 0.0F)})}));

    const cv::Mat captured = render({}, Eigen::Vector3f::Ones());
    ASSERT_FALSE(captured.empty());
    const int row = static_cast<int>(extent[1] / 2);
    const int center = static_cast<int>(extent[0] / 2);
    const cv::Vec4b rest = captured.at<cv::Vec4b>(row, center);
    const cv::Vec4b carried = captured.at<cv::Vec4b>(row, center + 170);
    EXPECT_LT(rest[1], 10) << "nothing draws where the quad rests: " << rest;
    EXPECT_GT(carried[1], 100) << "the quad draws about its particle: " << carried;
}

} // namespace
} // namespace vernon
