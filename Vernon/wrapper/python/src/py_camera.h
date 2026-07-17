#ifndef VERNON_PYTHON_CAMERA_H
#define VERNON_PYTHON_CAMERA_H

#include "utils/types.h"
#include <Eigen/Eigen>

namespace vernon {

class Camera;
class PerspectiveCamera;
class OrthographicCamera;

class PyCamera {
public:
    PyCamera() = default;
    const std::shared_ptr<Camera> &getCamera() const { return camera_; }

protected:
    std::shared_ptr<Camera> camera_;
};

class PyPerspectiveCamera : public PyCamera {
public:
    PyPerspectiveCamera(const Eigen::Ref<const Eigen::VectorXd> &eye, const Eigen::Ref<const Eigen::VectorXd> &focus,
                        f32 fov, f32 near, f32 far, const Eigen::Ref<const Eigen::VectorXd> &up);
};

class PyOrthographicCamera : public PyCamera {
public:
    PyOrthographicCamera(const Eigen::Ref<const Eigen::VectorXd> &eye, const Eigen::Ref<const Eigen::VectorXd> &focus,
                         f32 left, f32 right, f32 bottom, f32 top, f32 near, f32 far,
                         const Eigen::Ref<const Eigen::VectorXd> &up);
};

} // namespace vernon

#endif