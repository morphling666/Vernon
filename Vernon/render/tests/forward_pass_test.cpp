#include "env.h"
#include "render/light/light.h"
#include "render/pass/csm.h"
#include "render/pass/forward_shading.h"
#include "render/render_system.h"
#include "scene/importer.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class ForwardPassTest : public vernon::AppTestEnvironment {};

namespace {
void loadObjectFile(Scene &scene, const std::string &path) {
    Importer importer(path, Importer::NonDeformableKind);
    std::vector<std::shared_ptr<Object>> objects;
    importer >> objects;
    for (auto &obj : objects) {
        scene.addObject(obj);
    }
}
} // namespace

TEST_F(ForwardPassTest, ForwardPassWithShadow) {
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    scene.addCamera(camera);

    auto sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene.addLight(sun_light);

    loadObjectFile(scene, vernon_base_dir + "assets/models/mary/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/models/floor/floor.obj");

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 2048, 2048);

    shadow_pass->epilog = [&scene]() {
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
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    scene.addCamera(camera);

    auto sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene.addLight(sun_light);

    loadObjectFile(scene, vernon_base_dir + "assets/models/mary/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/models/floor/floor.obj");

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);

    render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    setupSceneViewer(test_app, scene, "Forward Only");
    auto captured = runAndCapture(test_app, scene.framebuffer());
    goldenImageTest(captured, vernon_base_dir + "render/tests/golden/forward_noshadow.png");
    // test_app.run();
}
