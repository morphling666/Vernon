#ifndef CAMERA_H
#define CAMERA_H

#include "geometry/common/view_field.h"

namespace Vernon {

enum CameraType { ORTHOGRAPHIC_TYPE, PERSPECTIVE_TYPE };

class Camera {
public:
    Camera() {}
    void updateRotateMatrix();
    void updateTranslationMatrix();
    void rotateView(const Eigen::Vector2f &screen_offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void translate(const Eigen::Vector3f &offset);
    void moveOnPlane(const Eigen::Vector2f &screen_offset);
    void moveOnDirection(const Eigen::Vector2f &screen_offset);
    virtual void updateViewField() {}
    Eigen::Matrix4f &getView() { return view; }
    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &ndc_pos);
    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_pos);
    void updateViewMatrix();
    virtual void setScaleFactor(float scale);
    virtual void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top);
    virtual Geometry::ViewField getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                                  const Eigen::Vector3f &right_top) {
        return Geometry::ViewField{};
    }
    inline Geometry::ViewField &getViewField() { return view_field; }
    virtual ~Camera() {}
    int type;
    float z_near;
    float z_far;
    std::string name;
    Eigen::Vector3f position;
    Eigen::Vector3f focus;
    Eigen::Vector3f direction;
    Eigen::Vector3f up;
    Eigen::Vector3f v;
    Eigen::Vector3f u;

    Geometry::ViewField view_field;

    Eigen::Matrix4f projection;
    Eigen::Matrix4f model;
    Eigen::Matrix4f view;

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
