#include "py_scene.h"
#include "render/camera.h"
#include "utils/format.hpp"

#include <array>
#include <stdexcept>

namespace vernon {
namespace {

// The viewport's size until its window reports one.
constexpr std::array<u32, 2> initial_viewport_extent{1280, 720};
constexpr const char *visualizer_window_name = "Visualizer";

} // namespace

PyScene::PyScene(std::string name, PyGUI *py_gui) : scene_(std::move(name)) {
    setupScene();
    setupUI(py_gui->getGUI());
    py_gui->getDockSpace().dockWindow(visualizer_window_name);
}

PyScene::~PyScene() = default;

void PyScene::addObject(PyObject *obj) { scene_.addObject(obj->getObject()); }

void PyScene::addCamera(PyCamera *camera) {
    // default actiavte in python scene
    CameraId id = scene_.addCamera(camera->getCamera());
    scene_.activeCameraById(id);
}

void PyScene::render() {
    auto rendered = viewport_->render();
    if (!rendered) {
        throw std::runtime_error(rendered.unwrap_err());
    }
}

void PyScene::setupScene() {
    std::shared_ptr<DirectionalLight> sun_light =
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0, 1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene_.addLight(sun_light);

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, -2.0f, 0.0f);
    param.focus = Eigen::Vector3f(0, 0, 0);
    param.width = static_cast<float>(initial_viewport_extent[0]);
    param.height = static_cast<float>(initial_viewport_extent[1]);
    param.z_near = z_near;
    param.z_far = z_far;
    auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    CameraId id = scene_.addCamera(default_camera);
    scene_.activeCameraById(id);

    auto viewport = SceneViewport::create(scene_, initial_viewport_extent, "cubemaps/skybox");
    if (!viewport) {
        throw std::runtime_error(viewport.unwrap_err());
    }
    viewport_ = std::move(viewport).unwrap();
}

void PyScene::setupUI(GUI &gui) {
    Window *window = gui.buildElement<Window>(visualizer_window_name);
    window->hideTabBar() = true;
    // setup window handler
    window->addMouseEventHandler([this](const MouseEvent &event) { std::cout << "mouse event" << std::endl; });
    window->addKeyboardEventHandler([this](const KeyboardEvent &event) { std::cout << "keyboard event" << std::endl; });
    window->addWheelEventHandler([this](const WheelEvent &event) { std::cout << "wheel event" << std::endl; });

    window->subscribe<ResizeEvent>([this, &gui](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene_.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        const Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui.dpi()).cwiseMax(1.0F);
        auto resized = viewport_->resize({static_cast<u32>(resolution.x()), static_cast<u32>(resolution.y())});
        if (!resized) {
            VERNON_PANIC("Failed to resize the Python scene viewport: {}", resized.unwrap_err());
        }
    });
    VisualEffect &win_visual = window->visual();

    win_visual.addVisualCallback([this, &gui](const Painter &painter) {
        painter.fillRectImage(Rectangle(), viewport_->display());
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui.fps()));
    });
}

} // namespace vernon
