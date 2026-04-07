#include "scene_system.h"

namespace vernon {

SceneSystem::SceneSystem(std::string name) : scene_(std::move(name)) { setupScene(); }

Scene &SceneSystem::getScene() { return scene_; }

void SceneSystem::update() {}

void SceneSystem::setupScene() {
    scene_.initScene();

    std::shared_ptr<DirectionalLight> sun_light =
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0, 1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene_.addLight(sun_light);

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    PerspCameraParam param;
    // param.eye = Eigen::Vector3f(0.0f, -2.0f, 0.0f);
    // param.focus = Eigen::Vector3f(0, 0, 0);
    param.eye = Eigen::Vector3f(0.0f, 2.0, 6.0);
    param.focus = Eigen::Vector3f(0, 1.0, 0);
    param.width = scene_.width();
    param.height = scene_.height();
    param.z_near = z_near;
    param.z_far = z_far;
    // auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 1, 0));
    CameraId id = scene_.addCamera(default_camera);
    scene_.activeCameraById(id);
}

} // namespace vernon
