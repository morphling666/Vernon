#include "transform.h"
#include "utils.h"

namespace Vernon {

Transform::Transform(Transform *p) : parent(p) {
    position.setZero();
    local_position.setZero();
    axis_z = VernonVector3(0.0, 0.0, 1.0);
    local_axis_z = axis_z;
    up = VernonVector3(0.0, 1.0, 0.0);
    local_up = up;
    root = this;
    hierarchy_level = 0;
    axis_y = VernonVector3(0.0, 1.0, 0.0);
    axis_x = VernonVector3(1.0, 0.0, 0.0);
    local_axis_y = axis_y;
    local_axis_x = axis_x;
    if (p) {
        root = p->root;
        hierarchy_level = p->hierarchy_level + 1;
        local_position = p->mapFromGlobalToLocalPoint(position);
        local_axis_x = p->mapFromGlobalToLocalDirection(axis_x);
        local_axis_y = p->mapFromGlobalToLocalDirection(axis_y);
        local_axis_z = p->mapFromGlobalToLocalDirection(axis_z);
        local_up = p->mapFromGlobalToLocalDirection(up);
    }
}

Transform::Transform(const VernonVector3 &pos, const VernonVector3 &forward_dir, const VernonVector3 &up_dir,
                     Transform *p)
    : position(pos), local_position(pos), axis_z(forward_dir.normalized()), local_axis_z(axis_z),
      up(up_dir.normalized()), local_up(up), parent(p), root(this), hierarchy_level(0) {

    axis_y = (up - up.dot(axis_z) * axis_z).normalized();
    axis_x = axis_y.cross(axis_z);
    local_axis_y = axis_y;
    local_axis_x = axis_x;
    if (p) {
        root = p->root;
        hierarchy_level = p->hierarchy_level + 1;
        local_position = p->mapFromGlobalToLocalPoint(position);
        local_axis_x = p->mapFromGlobalToLocalDirection(axis_x);
        local_axis_y = p->mapFromGlobalToLocalDirection(axis_y);
        local_axis_z = p->mapFromGlobalToLocalDirection(axis_z);
        local_up = p->mapFromGlobalToLocalDirection(up);
    }
}

void Transform::initTransform(const VernonVector3 &pos, const VernonVector3 &forward_dir, const VernonVector3 &up_dir,
                              Transform *p) {
    position = pos;
    local_position = pos;
    axis_z = forward_dir.normalized();
    local_axis_z = axis_z;
    up = up_dir.normalized();
    local_up = up;
    parent = p;
    root = this;
    hierarchy_level = 0;
    axis_y = (up - up.dot(axis_z) * axis_z).normalized();
    axis_x = axis_y.cross(axis_z);
    local_axis_y = axis_y;
    local_axis_x = axis_x;
    if (p) {
        root = p->root;
        hierarchy_level = p->hierarchy_level + 1;
        local_position = p->mapFromGlobalToLocalPoint(position);
        local_axis_x = p->mapFromGlobalToLocalDirection(axis_x);
        local_axis_y = p->mapFromGlobalToLocalDirection(axis_y);
        local_axis_z = p->mapFromGlobalToLocalDirection(axis_z);
        local_up = p->mapFromGlobalToLocalDirection(up);
    }
}

void Transform::setParent(Transform *p) {
    if (p) {
        parent = p;
        root = p->root;
        hierarchy_level = p->hierarchy_level + 1;
        local_position = p->mapFromGlobalToLocalPoint(position);
        local_axis_x = p->mapFromGlobalToLocalDirection(axis_x);
        local_axis_y = p->mapFromGlobalToLocalDirection(axis_y);
        local_axis_z = p->mapFromGlobalToLocalDirection(axis_z);
        local_up = p->mapFromGlobalToLocalDirection(up);
        //        std::cout << "local_pos="<<local_position<<std::endl;
        //        std::cout << "local_x="<<local_axis_x<<std::endl;
        //        std::cout << "local_y="<<local_axis_y<<std::endl;
        //        std::cout << "local_z="<<local_axis_z<<std::endl;
        //        std::cout << "local_up="<<local_up<<std::endl;

        //        std::cout << "pos="<<position<<std::endl;
        //        std::cout << "x="<<axis_x<<std::endl;
        //        std::cout << "y="<<axis_y<<std::endl;
        //        std::cout << "z="<<axis_z<<std::endl;
        //        std::cout << "up="<<up<<std::endl;

        //        std::cout << "===================="<<std::endl;
    }
}

VernonMatrix4 Transform::getViewMatrix() {
    return TransformUtils::lookAt(local_position, local_position + local_axis_z, local_up);
}

VernonVector3 Transform::mapFromGlobalToLocalPoint(const VernonVector3 &pos) {
    // move back to origin
    VernonMatrix4 local_translation(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        local_translation(i, 3) = -position(i);
    }
    // rotate to identity
    VernonMatrix4 local_rotation(VernonMatrix4::Identity());
    Eigen::Vector3f direction = axis_z;
    Eigen::Vector3f v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);
    local_rotation(0, 0) = -u.x();
    local_rotation(0, 1) = -u.y();
    local_rotation(0, 2) = -u.z();

    local_rotation(1, 0) = v.x();
    local_rotation(1, 1) = v.y();
    local_rotation(1, 2) = v.z();

    local_rotation(2, 0) = -direction.x();
    local_rotation(2, 1) = -direction.y();
    local_rotation(2, 2) = -direction.z();

    return (local_rotation * local_translation * VernonVector4(pos.x(), pos.y(), pos.z(), 1.0)).head<3>();
}

VernonVector3 Transform::mapFromLocalToGlobalPoint(const VernonVector3 &pos) {
    VernonMatrix3 global_translation(VernonMatrix3::Identity());
    for (int i = 0; i < 3; ++i) {
        global_translation(i, 3) = position(i);
    }
    // rotate to identity
    VernonMatrix3 global_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = axis_z;
    Eigen::Vector3f v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);

    global_rotation(0, 0) = -u.x();
    global_rotation(0, 1) = v.x();
    global_rotation(0, 2) = -direction.x();

    global_rotation(1, 0) = -u.y();
    global_rotation(1, 1) = v.y();
    global_rotation(1, 2) = -direction.y();

    global_rotation(2, 0) = -u.z();
    global_rotation(2, 1) = v.z();
    global_rotation(2, 2) = -direction.z();

    return global_translation * global_rotation * pos;
}

VernonVector3 Transform::mapFromParentToLocalPoint(const VernonVector3 &pos) {
    // move back to origin
    VernonMatrix3 child_translation(VernonMatrix3::Identity());
    for (int i = 0; i < 3; ++i) {
        child_translation(i, 3) = -local_position(i);
    }
    // rotate to identity
    VernonMatrix3 child_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = local_axis_z;
    Eigen::Vector3f v = (local_up - local_up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);
    child_rotation(0, 0) = -u.x();
    child_rotation(0, 1) = -u.y();
    child_rotation(0, 2) = -u.z();

    child_rotation(1, 0) = v.x();
    child_rotation(1, 1) = v.y();
    child_rotation(1, 2) = v.z();

    child_rotation(2, 0) = -direction.x();
    child_rotation(2, 1) = -direction.y();
    child_rotation(2, 2) = -direction.z();

    return child_rotation * child_translation * pos;
}

VernonVector3 Transform::mapFromLocalToParentPoint(const VernonVector3 &pos) {
    VernonMatrix3 parent_translation(VernonMatrix3::Identity());
    for (int i = 0; i < 3; ++i) {
        parent_translation(i, 3) = local_position(i);
    }
    // rotate to identity
    VernonMatrix3 parent_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = local_axis_z;
    Eigen::Vector3f v = (local_up - local_up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);

    parent_rotation(0, 0) = -u.x();
    parent_rotation(0, 1) = v.x();
    parent_rotation(0, 2) = -direction.x();

    parent_rotation(1, 0) = -u.y();
    parent_rotation(1, 1) = v.y();
    parent_rotation(1, 2) = -direction.y();

    parent_rotation(2, 0) = -u.z();
    parent_rotation(2, 1) = v.z();
    parent_rotation(2, 2) = -direction.z();

    return parent_translation * parent_rotation * pos;
}

VernonVector3 Transform::mapFromGlobalToLocalDirection(const VernonVector3 &dir) {
    // rotate to identity
    VernonMatrix3 local_rotation(VernonMatrix3::Identity());

    VernonVector3 direction = axis_z;
    VernonVector3 v = (up - up.dot(direction) * direction).normalized();
    VernonVector3 u = v.cross(direction);
    local_rotation(0, 0) = -u.x();
    local_rotation(0, 1) = -u.y();
    local_rotation(0, 2) = -u.z();

    local_rotation(1, 0) = v.x();
    local_rotation(1, 1) = v.y();
    local_rotation(1, 2) = v.z();

    local_rotation(2, 0) = -direction.x();
    local_rotation(2, 1) = -direction.y();
    local_rotation(2, 2) = -direction.z();

    return local_rotation * dir;
}

VernonVector3 Transform::mapFromLocalToGlobalDirection(const VernonVector3 &dir) {
    // rotate to identity
    VernonMatrix3 global_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = axis_z;
    Eigen::Vector3f v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);

    global_rotation(0, 0) = -u.x();
    global_rotation(0, 1) = v.x();
    global_rotation(0, 2) = -direction.x();

    global_rotation(1, 0) = -u.y();
    global_rotation(1, 1) = v.y();
    global_rotation(1, 2) = -direction.y();

    global_rotation(2, 0) = -u.z();
    global_rotation(2, 1) = v.z();
    global_rotation(2, 2) = -direction.z();

    return global_rotation * dir;
}

VernonVector3 Transform::mapFromParentToLocalDirection(const VernonVector3 &dir) {
    // rotate to identity
    VernonMatrix3 child_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = local_axis_z;
    Eigen::Vector3f v = (local_up - local_up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);
    child_rotation(0, 0) = -u.x();
    child_rotation(0, 1) = -u.y();
    child_rotation(0, 2) = -u.z();

    child_rotation(1, 0) = v.x();
    child_rotation(1, 1) = v.y();
    child_rotation(1, 2) = v.z();

    child_rotation(2, 0) = -direction.x();
    child_rotation(2, 1) = -direction.y();
    child_rotation(2, 2) = -direction.z();

    return child_rotation * dir;
}

VernonVector3 Transform::mapFromLocalToParentDirection(const VernonVector3 &dir) {
    // rotate to identity
    VernonMatrix3 parent_rotation(VernonMatrix3::Identity());
    Eigen::Vector3f direction = local_axis_z;
    Eigen::Vector3f v = (local_up - local_up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);

    parent_rotation(0, 0) = -u.x();
    parent_rotation(0, 1) = v.x();
    parent_rotation(0, 2) = -direction.x();

    parent_rotation(1, 0) = -u.y();
    parent_rotation(1, 1) = v.y();
    parent_rotation(1, 2) = -direction.y();

    parent_rotation(2, 0) = -u.z();
    parent_rotation(2, 1) = v.z();
    parent_rotation(2, 2) = -direction.z();

    return parent_rotation * dir;
}

void Transform::translate(const Eigen::Vector3f &offset) {
    for (int i = 0; i < 3; ++i) {
        m_translation(i, 3) += offset(i);
    }
}

void Transform::rotate(float angle, const Eigen::Vector3f &axis) {
    //    Eigen::Matrix3f N;
    //    Eigen::Vector3f axis_norm = axis.normalized();;

    //    N << 0, -axis_norm(2), axis_norm(1),
    //        axis_norm(2), 0, -axis_norm(0),
    //        -axis_norm(1), axis_norm(0), 0;
    //    Eigen::Matrix3f I = Eigen::Matrix3f::Identity();
    //    Eigen::Matrix3f R = std::cos(angle) * I + (1 - std::cos(angle)) * axis_norm * axis_norm.transpose() +
    //    std::sin(angle) * N; m_rotation << R(0, 0), R(0, 1), R(0, 2), 0,
    //                R(1, 0), R(1, 1), R(1, 2), 0,
    //                R(2, 0), R(2, 1), R(2, 2), 0,
    //                0, 0, 0, 1;
    //    local_up = rotateWithAxis(local_up, axis, std::sin(angle), std::cos(angle));
    //    local_axis_x = rotateWithAxis(local_axis_x, axis, std::sin(angle), std::cos(angle));
    //    local_axis_y = rotateWithAxis(local_axis_y, axis, std::sin(angle), std::cos(angle));
    //    local_axis_z = rotateWithAxis(local_axis_z, axis, std::sin(angle), std::cos(angle));
    up = mapFromLocalToGlobalDirection(local_up);
    axis_x = mapFromLocalToGlobalDirection(local_axis_x);
    axis_y = mapFromLocalToGlobalDirection(local_axis_y);
    axis_z = mapFromLocalToGlobalDirection(local_axis_z);
}

void Transform::rotate(const Eigen::Matrix4f &rotat) { m_rotation *= rotat; }

void Transform::scale(const Eigen::Vector3f &scale_factor) {
    for (int i = 0; i < 3; ++i) {
        m_scale(i, i) *= scale_factor(i);
    }
}

namespace TransformUtils {

float radians(float angle) { return angle * M_PI / 180; }

VernonMatrix4 translate(const VernonMatrix4 &prev_trans, const VernonVector3 &offset) {
    VernonMatrix4 trans(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        trans(i, 3) = offset(i);
    }
    return prev_trans * trans;
}

VernonMatrix4 rotate(const VernonMatrix4 &prev_rot, float angle, const VernonVector3 &axis) {
    VernonMatrix3 N;
    VernonVector3 axis_norm = axis.normalized();
    ;

    N << 0, -axis_norm(2), axis_norm(1), axis_norm(2), 0, -axis_norm(0), -axis_norm(1), axis_norm(0), 0;
    VernonMatrix3 I = VernonMatrix3::Identity();
    VernonMatrix3 R =
        std::cos(angle) * I + (1 - std::cos(angle)) * axis_norm * axis_norm.transpose() + std::sin(angle) * N;

    VernonMatrix4 rot;
    rot << R(0, 0), R(0, 1), R(0, 2), 0, R(1, 0), R(1, 1), R(1, 2), 0, R(2, 0), R(2, 1), R(2, 2), 0, 0, 0, 0, 1;
    return prev_rot * rot;
}

VernonMatrix4 scale(const VernonMatrix4 &prev_scale, const VernonVector3 &scale_factor) {
    VernonMatrix4 sc(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        sc(i, i) = scale_factor(i);
    }
    return prev_scale * sc;
}

VernonMatrix4 perspective(float eye_fov, float aspect, float z_near, float z_far) {
    VernonMatrix4 projection;
    float half_angle = 0.5 * eye_fov;
    projection << std::tan(M_PI_2 - half_angle) / aspect, 0, 0, 0, 0, std::tan(M_PI_2 - half_angle), 0, 0, 0, 0,
        -(z_near + z_far) / (z_far - z_near), -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

VernonMatrix4 frustum(float left, float right, float bottom, float top, float z_near, float z_far) {
    VernonMatrix4 projection;
    projection << 2 * z_near / (right - left), 0, (right + left) / (right - left), 0, 0, 2 * z_near / (top - bottom),
        (top + bottom) / (top - bottom), 0, 0, 0, -(z_near + z_far) / (z_far - z_near),
        -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

VernonMatrix4 ortho(float left, float right, float bottom, float top, float z_near, float z_far) {
    VernonMatrix4 projection;
    projection << 2 / (right - left), 0, 0, -(right + left) / (right - left), 0, 2 / (top - bottom), 0,
        -(top + bottom) / (top - bottom), 0, 0, -2 / (z_far - z_near), -(z_far + z_near) / (z_far - z_near), 0, 0, 0, 1;
    return projection;
}

VernonMatrix4 lookAt(const VernonVector3 &eye, const VernonVector3 &target, const VernonVector3 &up) {
    // move back to origin
    VernonMatrix4 translation(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        translation(i, 3) = -eye(i);
    }
    // rotate to identity
    VernonMatrix4 rotation(VernonMatrix4::Identity());
    Eigen::Vector3f direction = (target - eye).normalized();
    Eigen::Vector3f v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);
    rotation(0, 0) = -u.x();
    rotation(0, 1) = -u.y();
    rotation(0, 2) = -u.z();

    rotation(1, 0) = v.x();
    rotation(1, 1) = v.y();
    rotation(1, 2) = v.z();

    rotation(2, 0) = -direction.x();
    rotation(2, 1) = -direction.y();
    rotation(2, 2) = -direction.z();

    return rotation * translation;
}

} // namespace TransformUtils

} // namespace Vernon
