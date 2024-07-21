#ifndef CAMERA_H
#define CAMERA_H

#include "geometry/common/view_field.h"
#include "scene/object.h"

namespace Vernon {

enum class CameraType { ORTHOGRAPHIC_TYPE, PERSPECTIVE_TYPE };

/// \brief Camera common methods and data
class Camera : public Geometry::Object {
public:
    void updateRotateMatrix();
    void updateTranslationMatrix();
    void rotateView(const Eigen::Vector2f &screen_offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    /// \brief move both position and focus
    void translate(const Eigen::Vector3f &offset);
    /// \brief move position only, keep focus fixed
    void translatePosition(const Eigen::Vector3f &offset);
    /// \brief rotate focus by camera position, axis is
    void rotateFocusByPosition(const Eigen::Vector3f &focus_offset);
    /// \brief rotate position by focus
    void rotatePositionByFocus(const Eigen::Vector3f &position_offset);

    void moveOnPlane(const Eigen::Vector2f &screen_offset);
    void moveOnDirection(const Eigen::Vector2f &screen_offset);

    CameraType type() const { return _type; }
    float zNear() const { return z_near; }
    float zFar() const { return z_far; }

    const Eigen::Matrix4f &view() const { return _view; }
    const Eigen::Matrix4f &projection() { return _projection; }
    const Eigen::Vector3f &position() const { return _position; }
    const Eigen::Vector3f &focus() const { return _focus; }
    // camera xyz is equal to u, v, direction
    const Eigen::Vector3f &direction() const { return _direction; }
    const Eigen::Vector3f &u() const { return _u; }
    const Eigen::Vector3f &v() const { return _v; }
    const Eigen::Vector3f &upVector() const { return up; }

    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &ndc_pos);
    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_pos);
    void updateViewMatrix();
    void updateView();
    Geometry::ViewField &getViewField() { return view_field; }
    virtual Geometry::ViewField getViewFieldBetweenZ(float near_z, float far_z) = 0;
    virtual void setScaleFactor(float scale) = 0;
    virtual void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) = 0;
    virtual void updateViewField() = 0;
    virtual Geometry::ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                                  const Eigen::Vector3f &right_top) = 0;
    virtual ~Camera() = default;

protected:
    CameraType _type;
    float z_near;
    float z_far;
    Eigen::Vector3f _position;
    Eigen::Vector3f _focus;
    Eigen::Vector3f _direction;
    Eigen::Vector3f up;
    Eigen::Vector3f _v;
    Eigen::Vector3f _u;

    Geometry::ViewField view_field;

    Eigen::Matrix4f _projection;
    Eigen::Matrix4f _view;

    Eigen::Matrix4f translation;
    Eigen::Matrix4f rotation;
};

class OrthographicCamera : public Camera {
public:
    OrthographicCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                       const Eigen::Vector3f &up_vec = Eigen::Vector3f(0.0, 1.0, 0.0));
    void setOrth(float left, float right, float bottom, float top, float near, float far);
    void setScaleFactor(float scale) override;
    void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    void updateViewField() override;
    Geometry::ViewField getViewFieldBetweenZ(float near_z, float far_z) override;
    Geometry::ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                          const Eigen::Vector3f &right_top) override;
    ~OrthographicCamera() {}

private:
    float left_;
    float right_;
    float bottom_;
    float top_;
};

class PerspectiveCamera : public Camera {
public:
    PerspectiveCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                      const Eigen::Vector3f &up_vec = Eigen::Vector3f(0.0, 1.0, 0.0));
    void setPerspective(float angle, float width, float height, float near, float far);
    void setScaleFactor(float scale) override;
    void updateViewField() override;
    void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    Geometry::ViewField getViewFieldBetweenZ(float near_z, float far_z) override;
    Geometry::ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                          const Eigen::Vector3f &right_top) override;
    ~PerspectiveCamera() {}

private:
    float fov;
    float width_;
    float height_;
    float left_;
    float right_;
    float bottom_;
    float top_;
};

} // namespace Vernon

#endif
