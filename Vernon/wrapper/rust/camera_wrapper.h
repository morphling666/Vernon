#pragma once
#ifndef CAMERA_WRAPPER_H
#define CAMERA_WRAPPER_H

#include "common.h"

namespace vernon {

class CameraWrapper {
public:
    CameraWrapper(std::int32_t camera_type, const float *pos, const float *focus, const float *up_vec);
    void orth_bound(float left, float right, float bottom, float top, float near, float far) const;
    void persp_bound(float angle, float width, float height, float near, float far) const;

private:
    class CameraWrapperImpl;
    std::shared_ptr<CameraWrapperImpl> _impl;
};

std::unique_ptr<CameraWrapper> new_camera(std::int32_t camera_type, const float *pos, const float *focus,
                                          const float *up_vec);

} // namespace vernon
#endif