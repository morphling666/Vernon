#include "env.h"
#include "render/light/light.h"
#include "render/pass/csm.h"
#include "render/render_system.h"
#include "scene/importer.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class ShadowPassTest : public vernon::AppTestEnvironment {};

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

TEST_F(ShadowPassTest, ShadowMapSingleSlice) {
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

    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(scene.renderContext(), sun_light.get(),
                                                                      &render_system->preprocessor(), 1024, 1024, 1);

    auto *window = setupSceneViewer(test_app, scene, "Shadow Map (1 slice)");
    // override visual to show shadow depth texture
    GUI *gui = test_app.getGUI();
    window->visual().addVisualCallback([gui, shadow_pass](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, shadow_pass->getShadowTexture(0));
    });
    auto captured = runAndCapture(test_app, shadow_pass->getShadowTexture(0));
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/shadow_1slice.png");
    // test_app.run();
}

TEST_F(ShadowPassTest, ShadowMapMultiSlice) {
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

    constexpr int num_slices = 3;
    auto *shadow_pass = render_system->buildRenderPass<ShadowMapPass>(
        scene.renderContext(), sun_light.get(), &render_system->preprocessor(), 1024, 1024, num_slices);

    for (int i = 0; i < num_slices; ++i) {
        const auto &tex = shadow_pass->getShadowTexture(i);
        EXPECT_NE(tex.textureId(), 0u);
    }

    setupSceneViewer(test_app, scene, "Shadow Map (3 slices)");
    auto captured = runAndCapture(test_app, scene.renderTarget());
    goldenImageTest(captured, vernon_base_dir + "Vernon/render/tests/golden/shadow_3slice.png");
    // test_app.run();
}
