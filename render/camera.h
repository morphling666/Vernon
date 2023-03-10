#ifndef CAMERA_H
#define CAMERA_H

#include "utils/marching_cubes.h"
#include "utils/transform.h"
//#include <eigen3/Eigen/Eigen>
//#include <glm/glm.hpp>
//#include <glm/gtc/matrix_transform.hpp>
//#include <glm/gtc/type_ptr.hpp>

namespace Vernon {

class PlaneSurface : public ImplicitSurface {
public:
    PlaneSurface() : normal(Eigen::Vector3f(0.0, 1.0, 0.0)), distance(0.0f) {}
    PlaneSurface(const Eigen::Vector3f &point, const Eigen::Vector3f &norm) {
        normal = norm.normalized();
        distance = normal.dot(point);
    }
    float compute(Eigen::Vector3f &v) override { return normal.dot(v) - distance; }
    ~PlaneSurface() {}

private:
    // distance to origin
    Eigen::Vector3f normal;
    float distance;
};

struct ViewField {

    PlaneSurface left_plane;
    PlaneSurface right_plane;
    PlaneSurface bottom_plane;
    PlaneSurface top_plane;
    PlaneSurface near_plane;
    PlaneSurface far_plane;
};

enum CameraType { ORTHOGRAPHIC_TYPE, PERSPECTIVE_TYPE };

struct Camera {
    void updateRotateMatrix();
    void updateTranslationMatrix();
    void rotateView(const Eigen::Vector2f &screen_offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void translate(const Eigen::Vector3f &offset);
    void moveOnPlane(const Eigen::Vector2f &screen_offset);
    void moveOnDirection(const Eigen::Vector2f &screen_offset);
    VernonMatrix4 &getView() { return view; }
    VernonVector3 NDCSpaceToWorldSpace(const VernonVector3 &ndc_pos);
    VernonVector3 worldSpaceToNDCSpace(const VernonVector3 &world_pos);
    void updateViewMatrix();
    virtual void setScaleFactor(float scale);
    virtual void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top);
    virtual ~Camera() {}
    int type;
    float z_near;
    float z_far;

    Eigen::Vector3f position;
    Eigen::Vector3f focus;
    Eigen::Vector3f direction;
    Eigen::Vector3f up;
    Eigen::Vector3f v;
    Eigen::Vector3f u;

    ViewField view_field;

    VernonMatrix4 projection;
    VernonMatrix4 model;
    VernonMatrix4 view;

    VernonMatrix4 translation;
    VernonMatrix4 rotation;

    Transform transform;
};

struct OrthographicCamera : public Camera {
    OrthographicCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                       const Eigen::Vector3f &up_vec = Eigen::Vector3f(0.0, 1.0, 0.0));
    void setOrth(float left, float right, float bottom, float top, float near, float far);
    void setScaleFactor(float scale) override;
    void scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) override;
    ~OrthographicCamera() {}

private:
    float left_;
    float right_;
    float bottom_;
    float top_;
};

struct PerspectiveCamera : public Camera {
public:
    PerspectiveCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                      const Eigen::Vector3f &up_vec = Eigen::Vector3f(0.0, 1.0, 0.0));
    void setPerspective(float angle, float width, float height, float near, float far);
    void setScaleFactor(float scale) override;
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
