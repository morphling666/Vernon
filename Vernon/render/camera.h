#ifndef VERNON_CAMERA_H
#define VERNON_CAMERA_H

#include "geometry/common/frustum.hpp"
#include "scene/object.h"

namespace vernon {

using ViewField = geometry::Frustum3f;

/// \brief Camera common methods and data
struct CameraParam {
    Eigen::Vector3f eye{Eigen::Vector3f::Zero()};
    Eigen::Vector3f focus{-Eigen::Vector3f::UnitZ()};
    float z_near{0.1f};
    float z_far{1000.0f};
};

struct OrthoCameraParam : public CameraParam {
    float left{-100};
    float right{100};
    float bottom{-100};
    float top{100};
};

struct PerspCameraParam : public CameraParam {
    float width{100};
    float height{100};
    float fov{M_PI / 4};
};

/// \brief cv camera
class CVCamera : public Object {
public:
    CVCamera(f32 fx, f32 fy, f32 cx, f32 cy);
    const Eigen::Vector2f &focus() const;
    const Eigen::Vector2f &principalPoint() const;

private:
    // focal lengths fx and fy
    Eigen::Vector2f focus_;
    // principal point
    Eigen::Vector2f principal_;
};

class Camera : public Object {
public:
    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &ndc_pos) const;

    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_pos) const;

    float zNear() const { return z_near_; }
    float zFar() const { return z_far_; }
    const Eigen::Matrix4f &view() const { return view_; }
    const Eigen::Matrix4f &projection() { return projection_; }
    const Eigen::Vector3f &position() const;
    Eigen::Vector3f focus() const;
    const Eigen::Vector3f &initUp() const;
    float focusDist() const;

    Eigen::Vector3f direction() const;
    Eigen::Vector3f u() const;
    Eigen::Vector3f v() const;

    void setU(const Eigen::Vector3f &u_axis);

    const ViewField &getViewField() { return view_field_; }

    virtual ViewField getViewFieldBetweenZ(float near_z, float far_z) = 0;
    virtual void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) = 0;
    virtual ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) = 0;

protected:
    Camera(const CameraParam &param, const Eigen::Vector3f &up);

    void updateViewMatrix();

    void updateViewField();

    /// Called by derived constructors after projection is set up.
    /// Self-subscribes to own TransformUpdate (Immediate) so that
    /// view matrix + view field update automatically on frame change.
    void subscribeSelfTransformUpdate();

    Eigen::Matrix4f view_{Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f projection_{Eigen::Matrix4f::Identity()};
    ViewField view_field_;
    Eigen::Vector3f init_up_;
    float focus_dist_;

    float z_near_;
    float z_far_;
};

class OrthographicCamera : public Camera {
public:
    OrthographicCamera(const OrthoCameraParam &param, const Eigen::Vector3f &up = Eigen::Vector3f(0.0, 1.0, 0.0));

    float left() const;
    float right() const;
    float bottom() const;
    float top() const;

    void setOrth(float left, float right, float bottom, float top, float near, float far);
    void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    ViewField getViewFieldBetweenZ(float near_z, float far_z) override;

private:
    float left_;
    float right_;
    float bottom_;
    float top_;
};

class PerspectiveCamera : public Camera {
public:
    PerspectiveCamera(const PerspCameraParam &param = PerspCameraParam{},
                      const Eigen::Vector3f &up = Eigen::Vector3f(0, 1, 0));
    float fov() const;
    float width() const;
    float height() const;

    void setPerspective(float angle, float width, float height, float near, float far);
    void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    ViewField getViewFieldBetweenZ(float near_z, float far_z) override;

private:
    float fov_;
    float width_;
    float height_;
};

} // namespace vernon

#endif
