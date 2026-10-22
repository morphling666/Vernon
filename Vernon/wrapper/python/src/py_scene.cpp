#include "py_scene.h"
#include "scene/frame_inputs.h"
#include "scene/imported_scene.h"
#include "scene/render_proxies.h"
#include "utils/format.hpp"

#include <array>
#include <stdexcept>

namespace vernon {
namespace {

// The viewport's size until its window reports one.
constexpr std::array<u32, 2> initial_viewport_extent{1280, 720};
constexpr const char *visualizer_window_name = "Visualizer";

utils::RigidTransform<f64, 3> lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus,
                                     const Eigen::Vector3d &up) {
    auto pose = Camera::lookAt(eye, focus, up);
    if (!pose) {
        throw std::runtime_error(pose.unwrap_err());
    }
    return std::move(pose).unwrap();
}

} // namespace

PyScene::PyScene(PyGUI *py_gui) {
    setupScene();
    setupUI(py_gui->getGUI());
    py_gui->getDockSpace().dockWindow(visualizer_window_name);
}

PyScene::~PyScene() = default;

void PyScene::setCamera(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up, f64 fov,
                        f64 near, f64 far) {
    world_.set(camera_, ParentFromLocal{{}, lookAt(eye, focus, up)}).expect("the scene's camera is alive");
    world_.set(camera_, CameraLens{fov, near, far}).expect("the scene's camera is alive");
}

void PyScene::render() {
    auto rendered = viewport_->render(camera_);
    if (!rendered) {
        throw std::runtime_error(rendered.unwrap_err());
    }
}

void PyScene::setupScene() {
    world_.addView<TransformHierarchy>();
    world_.addView<RenderProxies>();
    const world::Entity sun = spawnPart(
        world_, "sun", {}, lookAt(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 1, -1), Eigen::Vector3d::UnitZ()));
    world_.set(sun, Sunlight{Eigen::Vector3f::Constant(0.5F)}).expect("the sun is alive");
    camera_ = spawnPart(world_, "camera", {},
                        lookAt(Eigen::Vector3d(0, -2, 0), Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ()));
    world_.set(camera_, CameraLens{}).expect("the camera is alive");

    auto viewport = SceneViewport::create(world_, initial_viewport_extent, "cubemaps/skybox");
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
