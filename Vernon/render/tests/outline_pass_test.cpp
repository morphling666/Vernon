#include "env.h"
#include "render/light/light.h"
#include "render/pass/forward_shading.h"
#include "render/pass/outline_pass.h"
#include "render/render_system.h"
#include "scene/importer.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class OutlinePassTest : public vernon::AppTestEnvironment {};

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

TEST_F(OutlinePassTest, OutlineBasic) {
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    scene.addCamera(camera);

    auto sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene.addLight(sun_light);

    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/floor/floor.obj");

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    auto *outline_pass =
        render_system->buildRenderPass<OutlinePass>(scene.renderContext(), &render_system->preprocessor());

    render_system->addDependency(forward_pass, outline_pass);

    setupSceneViewer(test_app, scene, "Outline Basic");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/outline_basic.png");
    // test_app.run();
}

TEST_F(OutlinePassTest, OutlineCustomColor) {
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    scene.addCamera(camera);

    auto sun_light = std::make_shared<DirectionalLight>(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene.addLight(sun_light);

    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    loadObjectFile(scene, vernon_base_dir + "assets/builtin/models/obj/floor/floor.obj");

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);

    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());

    auto *outline_pass = render_system->buildRenderPass<OutlinePass>(
        scene.renderContext(), &render_system->preprocessor(), Eigen::Vector3f(1.0, 0.4, 0.1));

    render_system->addDependency(forward_pass, outline_pass);

    outline_pass->setColor(Eigen::Vector3f(1.0, 0.0, 0.0));

    setupSceneViewer(test_app, scene, "Outline Red");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/outline_red.png");
    // test_app.run();
}
