#include "py_camera.h"
#include "render/camera.h"

namespace vernon {
PyPerspectiveCamera::PyPerspectiveCamera(const Eigen::Ref<const Eigen::VectorXd> &eye,
                                         const Eigen::Ref<const Eigen::VectorXd> &focus, f32 fov, f32 near, f32 far,
                                         const Eigen::Ref<const Eigen::VectorXd> &up) {
    PerspCameraParam param;
    param.eye = eye.cast<float>();
    param.focus = focus.cast<float>();
    param.fov = fov;
    param.z_near = near;
    param.z_far = far;
    camera_ = std::make_shared<PerspectiveCamera>(param, up.cast<float>());
}

PyOrthographicCamera::PyOrthographicCamera(const Eigen::Ref<const Eigen::VectorXd> &eye,
                                           const Eigen::Ref<const Eigen::VectorXd> &focus, f32 left, f32 right,
                                           f32 bottom, f32 top, f32 near, f32 far,
                                           const Eigen::Ref<const Eigen::VectorXd> &up) {
    OrthoCameraParam param;
    param.eye = eye.cast<float>();
    param.focus = focus.cast<float>();
    param.left = left;
    param.right = right;
    param.bottom = bottom;
    param.top = top;
    param.z_near = near;
    param.z_far = far;
    camera_ = std::make_shared<OrthographicCamera>(param, up.cast<float>());
}

} // namespace vernon