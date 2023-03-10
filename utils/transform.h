#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "types/types.h"

namespace Vernon {
// nodes transform influence world_pos and local_pos and local_axis and children's world_pos
class Transform {
public:
    Transform(Transform *p = nullptr);
    Transform(const VernonVector3 &pos, const VernonVector3 &forward_dir, const VernonVector3 &up_dir,
              Transform *p = nullptr);

    void initTransform(const VernonVector3 &pos, const VernonVector3 &forward_dir, const VernonVector3 &up_dir,
                       Transform *p = nullptr);
    void setParent(Transform *p);
    void insertChild(int i, Transform *child) { children[i] = child; }
    void deleteChild(int i) { children.erase(i); }
    VernonMatrix4 &getTranslation() { return m_translation; }
    VernonMatrix4 &getRotation() { return m_rotation; }
    VernonMatrix4 &getScale() { return m_scale; }
    VernonMatrix4 &getProjection() { return m_projection; }

    float &scaleX() { return m_scale(0, 0); }
    float &scaleY() { return m_scale(1, 1); }
    float &scaleZ() { return m_scale(2, 2); }

    VernonMatrix4 getModelMatrix() { return m_translation * m_rotation * m_scale; }
    VernonMatrix4 getViewMatrix();
    void translate(const Eigen::Vector3f &offset);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void scale(const Eigen::Vector3f &scale_factor);
    void rotate(const Eigen::Matrix4f &rotat);

    VernonVector3 mapFromGlobalToLocalPoint(const VernonVector3 &pos);
    VernonVector3 mapFromLocalToGlobalPoint(const VernonVector3 &pos);
    VernonVector3 mapFromParentToLocalPoint(const VernonVector3 &pos);
    VernonVector3 mapFromLocalToParentPoint(const VernonVector3 &pos);

    VernonVector3 mapFromGlobalToLocalDirection(const VernonVector3 &dir);
    VernonVector3 mapFromLocalToGlobalDirection(const VernonVector3 &dir);
    VernonVector3 mapFromParentToLocalDirection(const VernonVector3 &dir);
    VernonVector3 mapFromLocalToParentDirection(const VernonVector3 &dir);
    // private:
    VernonMatrix4 m_translation;
    VernonMatrix4 m_rotation;
    VernonMatrix4 m_scale;

    VernonMatrix4 m_projection;

    VernonVector3 scale_factor;
    VernonVector3 local_scale_factor;

    // world position of coordinator origin
    VernonVector3 position;
    // position of coordinator origin relevant to parent
    VernonVector3 local_position;
    // world coordinator direction
    VernonVector3 axis_y;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_y;
    // world coordinator direction
    VernonVector3 axis_x;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_x;
    // world coordinator direction
    VernonVector3 axis_z;
    // direction of coordinator origin relevant to parent
    VernonVector3 local_axis_z;

    VernonVector3 up;
    VernonVector3 local_up;

    // hierarchy transform nodes tree
    // parent transform node
    Transform *parent;
    Transform *root;
    // children transform node
    std::unordered_map<int, Transform *> children;
    int hierarchy_level;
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
