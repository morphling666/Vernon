#include "arch/ui_system/style_sheet.h"
#include "arch/ui_system/window.h"
#include "procedual_generator/landscape.h"
#include "render/camera.h"
#include "render/pass/terrain_pass.h"
#include "render/render_system.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class TerrainPassTest : public vernon::AppTestEnvironment {};

class CameraSystem : public SystemBase {
public:
    CameraSystem(PlanetRenderPass *pass, Planet *planet, PerspectiveCamera *camera)
        : camera_(camera), planet_(planet), pass_(pass) {
        // tick_interval = 1s;
        planet_->generateChunk(anchor_);
    }
    const GlobalPosition &anchor() const { return anchor_; }
    void fixedUpdate() override {
        camera_->translateInRefFrame(Eigen::Vector3f(0.1, 0.1, 0), utils::Frame3f());
        pass_->update(anchor_);
    }

private:
    PerspectiveCamera *camera_;
    Planet *planet_;
    PlanetRenderPass *pass_;
    GlobalPosition anchor_{31, 121, 10};
    // GlobalPosition anchor_{80, 121, 10};
};

TEST_F(TerrainPassTest, Planet) {
    // setup render system
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0, 0, 10);
    param.focus = Eigen::Vector3f(30, 30, 0);
    // param.focus = Eigen::Vector3f(10, 0, 10);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    scene.addCamera(camera);
    auto *render_system = test_app.addSystem<RenderSystem>(&scene);
    // setup planet
    constexpr f64 earth_radius = 6371000;
    Planet planet(earth_radius);

    PlanetRenderer renderer(&planet);
    auto *pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &renderer);

    auto *camera_system = test_app.addSystem<CameraSystem>(pass, &planet, camera.get());
    test_app.addDependency(camera_system, render_system);
    // pass->update(anchor);
    // display
    GUI *gui = test_app.getGUI();
    auto *dock = gui->buildDockSpace();
    auto *window = gui->buildElement<Window>("Planet Viewer");
    dock->dockWindow(window->name());
    window->hideTabBar() = true;
    // handle resize
    window->subscribe<ResizeEvent>([gui, camera_system, pass, &scene](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui->dpi());
        scene.resize(resolution.x(), resolution.y());
        pass->update(camera_system->anchor());
    });

    window->visual().addVisualCallback([gui, &scene](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene.framebuffer().texture(GL_COLOR_ATTACHMENT0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui->fps()));
    });
    auto captured = runAndCapture(test_app, scene.framebuffer(), 1);
    goldenImageTest(captured, vernon_base_dir + "render/tests/golden/planet.png");
}