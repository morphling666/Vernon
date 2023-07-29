#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "types/types.h"

namespace Vernon {
// nodes transform influence world_pos and local_pos and local_axis and children's world_pos

class Transform {
public:
    Transform(Transform *p = nullptr);
    Transform(const VernonVector3 &pos, Transform *p = nullptr);
    Transform(const VernonVector3 &pos, const VernonVector3 &x, const VernonVector3 &y, const VernonVector3 &z,
              Transform *p = nullptr);
    Transform(const Transform &trans);
    Transform &operator=(const Transform &trans);
    void initTransform(const VernonVector3 &pos, const VernonVector3 &x, const VernonVector3 &y, const VernonVector3 &z,
                       Transform *p = nullptr);
    void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr);
    void setParent(Transform *p);
    void appendChild(Transform *child) { children.push_back(child); }
    void removeChild(Transform *child) {
        for (auto it = children.begin(); it != children.end(); ++it) {
            if (*it == child) {
                children.erase(it);
                break;
            }
        }
    }
    void setOrigin(const VernonVector3 &pos);
    void setLocalCoordinate(const VernonVector3 &origin, const VernonVector3 &orient);
    inline void setTransformable(bool enable) { fixed = !enable; }
    void enableWorldProxy(Transform *proxy_);
    void enableParentProxy(Transform *proxy_);
    void disableProxy();
    void updateCoordinate();
    VernonMatrix4 toRotationMatrix() {
        VernonMatrix4 rot(VernonMatrix4::Identity());
        for (int i = 0; i < 3; ++i) {
            rot(i, 0) = axis_x(i);
            rot(i, 1) = axis_y(i);
            rot(i, 2) = axis_z(i);
        }
        return rot;
    }
    VernonMatrix4 getTranslation();
    VernonMatrix4 getRotation();
    VernonMatrix4 getScale();

    float &scaleX() { return scale_vector(0); }
    float &scaleY() { return scale_vector(1); }
    float &scaleZ() { return scale_vector(2); }

    VernonMatrix4 getModelMatrix() { return VernonMatrix4::Identity(); }
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void scale(const Eigen::Vector3f &scale_factor);
    void rotate(const Eigen::Matrix4f &rotat);
    void transform(const VernonMatrix4 &trans);

    void translateOnPosition(const Eigen::Vector3f &offset, Eigen::Vector3f &pos);
    void rotateOnPosition(float angle, const Eigen::Vector3f &axis, Eigen::Vector3f &pos);
    void scaleOnPosition(const Eigen::Vector3f &scale_factor, Eigen::Vector3f &pos);
    void rotateOnPosition(const Eigen::Matrix4f &rotat, Eigen::Vector3f &pos);
    void transformOnPosition(const Eigen::Matrix4f &trans, Eigen::Vector3f &pos);

    VernonVector3 mapFromWorldToLocalPoint(const VernonVector3 &world_pos);
    VernonVector3 mapFromLocalToWorldPoint(const VernonVector3 &local_pos);
    VernonVector3 mapFromParentToLocalPoint(const VernonVector3 &parent_pos);
    VernonVector3 mapFromLocalToParentPoint(const VernonVector3 &local_pos);

    VernonVector3 mapFromWorldToLocalDirection(const VernonVector3 &world_dir);
    VernonVector3 mapFromLocalToWorldDirection(const VernonVector3 &local_dir);
    VernonVector3 mapFromParentToLocalDirection(const VernonVector3 &parent_dir);
    VernonVector3 mapFromLocalToParentDirection(const VernonVector3 &local_dir);
    // private:
    VernonQuaternion local_rotation;
    VernonVector3 scale_vector;

    // world position of coordinator origin
    VernonVector3 origin;
    // position of coordinator origin relevant to parent
    VernonVector3 local_origin;
    // world coordinator direction
    VernonVector3 axis_x;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_x;
    // world coordinator direction
    VernonVector3 axis_y;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_y;
    // world coordinator direction
    VernonVector3 axis_z;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_z;
    // hierarchy transform nodes tree
    // parent transform node
    Transform *parent;
    Transform *proxy;
    // children transform node
    std::list<Transform *> children;
    int hierarchy_level;
    bool fixed;
};

CLASS_REFLECTION(Transform)
FIELD_BEGIN(Transform, "Transform")
FIELD(origin, Transform, PROPERTY("Hint", "coordinator origin"), PROPERTY("Vectorf", 3))
FIELD(axis_x, Transform, PROPERTY("Hint", "coordinator axis-x"), PROPERTY("Vectorf", 3))
FIELD(axis_y, Transform, PROPERTY("Hint", "coordinator axis-y"), PROPERTY("Vectorf", 3))
FIELD(axis_z, Transform, PROPERTY("Hint", "coordinator axis-z"), PROPERTY("Vectorf", 3))
FIELD_END
CLASS_REFLECTION_END

namespace TransformUtils {

float radians(float angle);

VernonMatrix4 translate(const VernonMatrix4 &prev_trans, const VernonVector3 &offset);
VernonMatrix4 rotate(const VernonMatrix4 &prev_rot, float angle, const VernonVector3 &axis);
VernonMatrix4 scale(const VernonMatrix4 &prev_scale, const VernonVector3 &scale_factor);
void detachTransform(const VernonMatrix4 &transform, VernonVector3 &translate, VernonMatrix4 &rotation,
                     VernonVector3 &scale);

VernonMatrix4 perspective(float eye_fov, float aspect, float z_near, float z_far);
VernonMatrix4 frustum(float left, float right, float bottom, float top, float z_near, float z_far);
VernonMatrix4 ortho(float left, float right, float bottom, float top, float z_near, float z_far);
VernonMatrix4 lookAt(const VernonVector3 &eye, const VernonVector3 &target, const VernonVector3 &up);

} // namespace TransformUtils

namespace Utils {

struct Transform {
    Eigen::Vector3f local_origin;
    Eigen::Vector3f origin;
    // rpy
    Eigen::Vector3f local_orient;
    Eigen::Vector3f orient;
    Transform *parent;
};

} // namespace Utils

} // namespace Vernon

#endif
