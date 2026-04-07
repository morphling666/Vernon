#include "env.h"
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

        sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(10, 10, 10));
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
    loadObjectFile(scene, vernon_base_dir + "assets/models/mary/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/models/floor/floor.obj");

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);

    shadow_pass->epilog = [this]() {
        const FrameBuffer &fb = scene.framebuffer();
        glViewport(0, 0, fb.width(), fb.height());
        fb.bind();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Forward + Shadow");
    auto captured = runAndCapture(test_app, scene.framebuffer());
    goldenImageTest(captured, vernon_base_dir + "render/tests/golden/forward_shadow.png");
    // test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassNoShadow) {
    loadObjectFile(scene, vernon_base_dir + "assets/models/mary/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/models/floor/floor.obj");

    render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    setupSceneViewer(test_app, scene, "Forward Only");
    auto captured = runAndCapture(test_app, scene.framebuffer());
    goldenImageTest(captured, vernon_base_dir + "render/tests/golden/forward_noshadow.png");
    // test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassWithAnimation) {
    loadGLTF(scene, anim_system, vernon_base_dir + "assets/models/black_dragon_gltf/scene.gltf");
    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);

    shadow_pass->epilog = [this]() {
        const FrameBuffer &fb = scene.framebuffer();
        glViewport(0, 0, fb.width(), fb.height());
        fb.bind();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Forward + Animation");
    test_app.run();
}

TEST_F(ForwardPassTest, ForwardPassMultiAnimation) {
    // Load character mesh + skin + skeleton (no animation, or with a base pose)
    loadGLTF(scene, anim_system, vernon_base_dir + "assets/models/mannequin/mannequin.gltf");
    // Load animations from separate GLTFs (only animations, mesh is discarded)
    loadAnimationOnly(scene, anim_system, vernon_base_dir + "assets/models/idle/idle.gltf");
    loadAnimationOnly(scene, anim_system, vernon_base_dir + "assets/models/walk_forward/walk_forward.gltf");

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);
    anim_system->setActiveClip(3);
    shadow_pass->epilog = [this]() {
        const FrameBuffer &fb = scene.framebuffer();
        glViewport(0, 0, fb.width(), fb.height());
        fb.bind();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor(),
                                                    shadow_pass->lightVPPort(), shadow_pass->shadowMapPort());

    render_system->addDependency(shadow_pass, forward_pass);

    setupSceneViewer(test_app, scene, "Multi Animation (idle+walk)");
    test_app.run();
}
