#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "types/types.h"

namespace Vernon {
// nodes transform influence world_pos and local_pos and local_axis and children's world_pos
enum TransformCoordinate { WorldCoordinate, ParentCoordinate, LocalCoordinate };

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
    void setParent(Transform *p);
    void appendChild(Transform *child) { children.push_back(child); }
    void setOrigin(const VernonVector3 &pos);
    inline void setTransformable(bool enable) { fixed = !enable; }
    void useWorldProxy();
    void useParentProxy();
    void updateCoordinate();
    VernonMatrix4 &getTranslation() { return m_translation; }
    VernonMatrix4 &getRotation() { return m_rotation; }
    VernonMatrix4 &getScale() { return m_scale; }

    float &scaleX() { return m_scale(0, 0); }
    float &scaleY() { return m_scale(1, 1); }
    float &scaleZ() { return m_scale(2, 2); }

    VernonMatrix4 getModelMatrix() { return m_translation * m_rotation * m_scale; }
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void scale(const Eigen::Vector3f &scale_factor);
    void rotate(const Eigen::Matrix4f &rotat);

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

    VernonVector3 applyTransform(const VernonVector3 &world_pos);
    // private:
    VernonMatrix4 m_translation;
    VernonMatrix4 m_rotation;
    VernonMatrix4 m_scale;

    VernonMatrix4 prev_translation;
    VernonMatrix4 prev_rotation;
    VernonMatrix4 prev_scale;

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
    std::unique_ptr<Transform> proxy;
    // children transform node
    std::list<Transform *> children;
    int hierarchy_level;
    bool fixed;
    TransformCoordinate coord_mode;
};

namespace TransformUtils {

float radians(float angle);

VernonMatrix4 translate(const VernonMatrix4 &prev_trans, const VernonVector3 &offset);
VernonMatrix4 rotate(const VernonMatrix4 &prev_rot, float angle, const VernonVector3 &axis);
VernonMatrix4 scale(const VernonMatrix4 &prev_scale, const VernonVector3 &scale_factor);

VernonMatrix4 perspective(float eye_fov, float aspect, float z_near, float z_far);
VernonMatrix4 frustum(float left, float right, float bottom, float top, float z_near, float z_far);
VernonMatrix4 ortho(float left, float right, float bottom, float top, float z_near, float z_far);
VernonMatrix4 lookAt(const VernonVector3 &eye, const VernonVector3 &target, const VernonVector3 &up);

} // namespace TransformUtils

} // namespace Vernon

#endif
