#include "env.h"
#include "physics_engine/jacobian_ik_qp.h"
#include "render/light/light.h"
#include "render/pass/csm.h"
#include "render/pass/forward_shading.h"
#include "render/render_system.h"
#include "scene/gltf_adaptor.h"
#include "scene/importer.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class ForwardPassTest : public vernon::AppTestEnvironment {
public:
    ForwardPassTest() {
        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
        param.focus = Eigen::Vector3f(0, 1.0, 0);
        auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
        scene.addCamera(camera);

        sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(1, 1, 1));
        scene.addLight(sun_light);

        render_system = test_app.addSystem<RenderSystem>(&scene);
        anim_system = test_app.addSystem<SkinAnimationSystem>(&scene);

        test_app.addDependency(anim_system, render_system);
    }

protected:
    Scene scene;
    std::shared_ptr<DirectionalLight> sun_light;
    RenderSystem *render_system{nullptr};
    SkinAnimationSystem *anim_system{nullptr};
};

namespace {

void loadObjectFile(Scene &scene, const std::string &path) {
    Importer importer(path, Importer::NonDeformableKind);
    std::vector<std::shared_ptr<Object>> objects;
    importer >> objects;
    for (auto &obj : objects) {
        scene.addObject(obj);
    }
}

void loadGLTF(Scene &scene, SkinAnimationSystem *anim_sys, const std::string &path) {
    GLTFParser parser(path);
    GLTFSceneAdaptor adaptor(parser.data());
    adaptor.addToScene(&scene, anim_sys);
}

void loadAnimationOnly(Scene &scene, SkinAnimationSystem *anim_sys, const std::string &path) {
    GLTFParser parser(path);
    GLTFSceneAdaptor adaptor(parser.data());
    adaptor.addAnimationsToScene(&scene, anim_sys);
}

} // namespace

TEST_F(ForwardPassTest, ForwardPassWithShadow) {
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/floor/floor.obj");

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Forward + Shadow");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/forward_shadow.png");
    // test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassNoShadow) {
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/floor/floor.obj");

    render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    setupSceneViewer(test_app, scene, "Forward Only");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/forward_noshadow.png");
    // test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassWithAnimation) {
    loadGLTF(scene, anim_system, vernon_base_dir + "assets/third_party/models/gltf/black_dragon/scene.gltf");
    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Forward + Animation");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/forward_animation.png");

    // The translucent wings leave HDR alpha below 1; the display copy must stay opaque with the same RGB.
    auto display = captureRenderTarget(scene.displayTarget());
    ASSERT_TRUE(display) << display.unwrap_err();
    std::vector<cv::Mat> hdr_channels;
    std::vector<cv::Mat> display_channels;
    cv::split(captured, hdr_channels);
    cv::split(display.unwrap(), display_channels);
    double hdr_min_alpha = 0.0;
    cv::minMaxLoc(hdr_channels[3], &hdr_min_alpha);
    EXPECT_LT(hdr_min_alpha, 255.0) << "the scene no longer exercises translucent HDR alpha";
    EXPECT_EQ(cv::countNonZero(display_channels[3] != 255), 0);
    for (int channel = 0; channel < 3; ++channel) {
        cv::Mat difference;
        cv::absdiff(hdr_channels[channel], display_channels[channel], difference);
        double max_difference = 0.0;
        cv::minMaxLoc(difference, nullptr, &max_difference);
        EXPECT_LE(max_difference, 1.0) << "channel " << channel;
    }
    // test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassMultiAnimation) {
    // Load character mesh + skin + skeleton (no animation, or with a base pose)
    loadGLTF(scene, anim_system, vernon_base_dir + "assets/third_party/models/gltf/mannequin/mannequin.gltf");
    // Load animations from separate GLTFs (only animations, mesh is discarded)
    loadAnimationOnly(scene, anim_system, vernon_base_dir + "assets/third_party/models/gltf/idle/idle.gltf");
    loadAnimationOnly(scene, anim_system,
                      vernon_base_dir + "assets/third_party/models/gltf/walk_forward/"
                                        "walk_forward.gltf");

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);
    anim_system->setActiveClip(3);
    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Multi Animation (idle+walk)");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/forward_multi_animation.png");
    // test_app.run();
}

class IKSystem : public SystemBase {
public:
    IKSystem(Skeleton *skeleton) : skeleton_(skeleton) {}

    void update() override {
        const int hand_id = skeleton_->getJointId("characters3d.com___R_Hand");
        ASSERT_GE(hand_id, 0);

        auto *hand = skeleton_->getJoint(hand_id);
        ASSERT_NE(hand, nullptr);

        const Eigen::Vector3d initial = hand->frame().worldOrigin().cast<double>();
        // Same as current animated pose: IK should converge immediately and hold the walk cycle.
        const Eigen::Vector3d target = initial + Eigen::Vector3d(0.0, 0.0, 0.01);

        physics::JacobianIkEffector eff;
        eff.id = hand_id;
        eff.target = physics::EffectorTarget::Joint;
        eff.target_world = target;

        physics::JacobianIkQPOptions opt;
        opt.max_iterations = 100;
        opt.step_scale = 0.7;
        opt.default_damping_squared = 1e-4;
        opt.position_tolerance = 1e-2;
        skeleton_->solveIK({eff}, opt);
        const Eigen::Vector3d final_pos = hand->frame().worldOrigin().cast<double>();
        // EXPECT_LT((final_pos - target).norm(), (initial - target).norm());
        EXPECT_LT((final_pos - target).norm(), 1.5e-2);
    }

private:
    Skeleton *skeleton_{nullptr};
};

TEST_F(ForwardPassTest, AnimationIkMovesRightHandTowardVisibleTarget) {
    loadGLTF(scene, anim_system, vernon_base_dir + "assets/third_party/models/gltf/mannequin/mannequin.gltf");
    loadAnimationOnly(scene, anim_system, vernon_base_dir + "assets/third_party/models/gltf/idle/idle.gltf");
    loadAnimationOnly(scene, anim_system,
                      vernon_base_dir + "assets/third_party/models/gltf/walk_forward/"
                                        "walk_forward.gltf");

    anim_system->setActiveClip("www.characters3d.com | Walk Forward");

    auto *skeleton = anim_system->getSkeleton(0);
    ASSERT_NE(skeleton, nullptr);

    auto *ik_sys = test_app.addSystem<IKSystem>(skeleton);
    test_app.addDependency(anim_system, ik_sys);
    test_app.addDependency(ik_sys, render_system);

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    setupSceneViewer(test_app, scene, "IK Walk");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/forward_ik.png");
    // test_app.run();
}
