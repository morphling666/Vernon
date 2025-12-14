#ifndef CAMERA_CONTROL_H
#define CAMERA_CONTROL_H

#include "render/camera.h"
#include "utils/transform.hpp"

namespace vernon {

class CameraControl {
public:
    CameraControl(int width, int height) : width_(width), height_(height) {}
    void resizeView(int width, int height) {
        width_ = width;
        height_ = height;
    }
    virtual void moveCamera(Camera *camera, const Eigen::Vector2f &prev_xy, const Eigen::Vector2f &cur_xy) {}

protected:
    Eigen::Vector3f mapToSphere(const Eigen::Vector2f &xy) {
        // map mouse to [-1, 1]
        float nx = (2.0f * xy.x() - width_) / width_;
        float ny = -(2.0f * xy.y() - height_) / height_; // invert y (screen to GL)

        float length2 = nx * nx + ny * ny;
        Eigen::Vector3f p(nx, ny, 0.0f);

        if (length2 <= 1.0f) {
            p.z() = -std::sqrt(1.0f - length2);
        } else {
            p.normalize();
        }
        return p;
    }
    int width_;
    int height_;
};

class FPSCameraControl : public CameraControl {
public:
    using CameraControl::CameraControl;
    void moveCamera(Camera *camera, const Eigen::Vector2f &prev_xy, const Eigen::Vector2f &cur_xy) override {
        Eigen::Vector3f curr = mapToSphere(cur_xy);

        Eigen::Vector3f prev = mapToSphere(prev_xy);

        // Rotation from last to current arcball vector
        Eigen::Vector3f axis = prev.cross(curr);

        float dot = prev.dot(curr);
        if (axis.squaredNorm() > 1e-8f) {
            axis.normalize();
            dot = std::clamp(dot, -1.0f, 1.0f);
            float angle = std::acos(dot);
            camera->rotate(Eigen::AngleAxisf(angle, axis).toRotationMatrix());
            Eigen::Vector3f u = camera->u();
            u.z() = 0;
            camera->setU(u.normalized());
        }
    }
};

class ArcballCameraControl : public CameraControl {
public:
    using CameraControl::CameraControl;
    void moveCamera(Camera *camera, const Eigen::Vector2f &prev_xy, const Eigen::Vector2f &cur_xy) override {
        Eigen::Vector3f curr = mapToSphere(cur_xy);

        Eigen::Vector3f prev = mapToSphere(prev_xy);

        // Rotation from last to current arcball vector
        Eigen::Vector3f axis = prev.cross(curr);

        float dot = prev.dot(curr);
        if (axis.squaredNorm() > 1e-8f) {
            dot = std::clamp(dot, -1.0f, 1.0f);
            float angle = std::acos(dot);
            axis.normalize();

            utils::Frame3f ref_frame = camera->frame();
            ref_frame.worldOrigin() = camera->focus();
            camera->rotateInRefFrame(Eigen::AngleAxisf(angle, axis).toRotationMatrix(), ref_frame);
            Eigen::Vector3f u = camera->u();
            u.z() = 0;
            camera->setU(u.normalized());
        }
        // Eigen::Vector2f delta = cur_xy - prev_xy;
        // float dx = 2.0f * delta.x() / width_;
        // float dy = 2.0f * delta.y() / height_;

        // // 水平旋转（绕世界Y轴）
        // float horizontal_angle = -dx * M_PI;
        // Eigen::Quaternionf horiz_rot(Eigen::AngleAxisf(horizontal_angle, camera->v()));

        // // 垂直旋转（绕相机右向量）
        // float vertical_angle = dy * M_PI;
        // Eigen::Quaternionf vert_rot(Eigen::AngleAxisf(vertical_angle, camera->u()));
        // utils::Frame3f ref_frame = camera->frame();
        // ref_frame.worldOrigin() = camera->focus();
        // camera->rotateInRefFrame((vert_rot * horiz_rot).toRotationMatrix(), ref_frame);
        // camera->rotate((vert_rot * horiz_rot).toRotationMatrix());
    }
};

} // namespace vernon

#endif