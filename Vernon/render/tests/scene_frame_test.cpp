#include "env.h"
#include "gltf_scene.h"
#include "render/frame/frame_graph.h"
#include "render/frame/selection_outline.h"
#include "render/light/light.h"
#include "render/readback.h"
#include "render/texture/texture_storage.h"
#include "scene/importer.h"
#include "scene/render_components.h"
#include "scene/scene_render_bridge.h"
#include "scene/world_render_bridge.h"
#include "tests/common.h"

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
/// through the world bridge from the legacy tests' camera.
class SceneFrameTest : public AppTestEnvironment {
protected:
    static constexpr std::array<u32, 2> extent{512, 384};

    void SetUp() override {
        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0F, 2.0F, 6.0F);
        param.focus = Eigen::Vector3f(0.0F, 1.0F, 0.0F);
        param.width = static_cast<f32>(extent[0]);
        param.height = static_cast<f32>(extent[1]);
        camera_ = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f::UnitY());
        world_.addView<TransformHierarchy>();
        bridge_ = std::make_unique<WorldRenderBridge>(world_, tables_);
        animation_ = test_app.addSystem<SkinAnimationSystem>(world_);

        render::Texture2DDescriptor descriptor;
        descriptor.size = extent;
        descriptor.format = render::TextureFormat::RGBA8UNorm;
        descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
        ASSERT_TRUE(display_.createTexture(render::defaultResidentStorage(), descriptor, {}));
    }

    void TearDown() override { frame_.reset(); }

    void addSun(f32 radiance) {
        scene_.addLight(std::make_shared<DirectionalLight>(Eigen::Vector3f(0.0F, -1.0F, -1.0F),
                                                           Eigen::Vector3f::Constant(radiance)));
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
            test_app.update();
        }
        bridge_->collect();
        auto synchronized = tables_.synchronize();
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
        render::FrameLighting lighting = frameLighting(scene_);
        lighting.ambient = ambient;
        auto rendered = frame_->render(frameView(*camera_), lighting, post, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        for (auto valid : {frame_->validate(), tables_.validate(), world_.validate()}) {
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

    // Holds the sun.
    Scene scene_;
    std::shared_ptr<PerspectiveCamera> camera_;
    world::World world_{world::WorldOptions{1}};
    RenderTables tables_;
    std::unique_ptr<WorldRenderBridge> bridge_;
    SkinAnimationSystem *animation_{nullptr};
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;

private:
    /// The first node of the model file.
    world::Entity loadModel(const std::string &path) {
        auto imported = importFile(path);
        EXPECT_TRUE(imported) << imported.unwrap_err();
        if (!imported) {
            return {};
        }
        auto spawned = spawn(world_, imported.unwrap());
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
    EXPECT_GT(frame_->telemetry().scene.pose_uploads, 0U);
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
    EXPECT_GT(frame_->telemetry().scene.pose_uploads, 0U);
}

TEST_F(SceneFrameTest, IkHoldsTheRightHandOnTheWalkCycle) {
    addSun(1.0F);
    loadMannequin();
    animation_->setActiveClip("www.characters3d.com | Walk Forward");
    auto *skeleton = animation_->getSkeleton(0);
    ASSERT_NE(skeleton, nullptr);
    auto *ik = test_app.addSystem<render::testing::IKSystem>(world_, skeleton);
    test_app.addDependency(animation_, ik);
    expectGolden(render({}), "frame_ik.png");
}

} // namespace
} // namespace vernon
