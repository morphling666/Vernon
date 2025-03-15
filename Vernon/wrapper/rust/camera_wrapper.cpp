#include "camera_wrapper.h"
#include "render/camera.h"

namespace vernon {

class CameraWrapper::CameraWrapperImpl {
public:
    CameraWrapperImpl() {}
    std::shared_ptr<Camera> camera;
};

CameraWrapper::CameraWrapper(std::int32_t camera_type, const float *pos, const float *focus, const float *up_vec)
    : _impl(std::make_shared<CameraWrapperImpl>()) {
    switch (static_cast<CameraType>(camera_type)) {
    case ORTHOGRAPHIC_TYPE: {
        _impl->camera =
            std::make_shared<OrthographicCamera>(Eigen::Vector3f(pos), Eigen::Vector3f(focus), Eigen::Vector3f(up_vec));
        break;
    }
    case PERSPECTIVE_TYPE: {
        _impl->camera =
            std::make_shared<PerspectiveCamera>(Eigen::Vector3f(pos), Eigen::Vector3f(focus), Eigen::Vector3f(up_vec));
        break;
    }
    default:
        break;
    }
}

void CameraWrapper::orth_bound(float left, float right, float bottom, float top, float near, float far) const {
    if (auto camera = std::dynamic_pointer_cast<OrthographicCamera>(_impl->camera)) {
        camera->setOrth(left, right, bottom, top, near, far);
    }
}

void CameraWrapper::persp_bound(float angle, float width, float height, float near, float far) const {
    if (auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(_impl->camera)) {
        camera->setPerspective(angle, width, height, near, far);
    }
}

std::unique_ptr<CameraWrapper> new_camera(std::int32_t camera_type, const float *pos, const float *focus,
                                          const float *up_vec) {
    return std::make_unique<CameraWrapper>(camera_type, pos, focus, up_vec);
}

} // namespace vernon