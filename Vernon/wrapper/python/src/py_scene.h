#ifndef VERNON_PYTHON_SCENE_H
#define VERNON_PYTHON_SCENE_H

#include "py_gui.h"
#include "scene/scene_viewport.h"

#include <array>
#include <memory>

namespace vernon {

/// A world drawn into a viewer window from its camera entity, under a sun.
class PyScene {
public:
    explicit PyScene(PyGUI *py_gui);
    ~PyScene();
    /// Places the camera at `eye` looking at `focus` with `up` toward the image's top row, taking a perspective lens of
    /// vertical field of view `fov` radians between `near` and `far`.
    void setCamera(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up, f64 fov,
                   f64 near, f64 far);
    void render();
    world::World &getWorld() { return world_; }
    world::Entity camera() const { return camera_; }
    /// The size in pixels of the image the camera draws.
    std::array<u32, 2> extent() const { return viewport_->extent(); }

private:
    void setupScene();
    void setupUI(GUI &gui);
    world::World world_;
    world::Entity camera_;
    // Declared after the world, which it draws, so that it is destroyed first.
    std::unique_ptr<SceneViewport> viewport_;
};

} // namespace vernon

#endif
