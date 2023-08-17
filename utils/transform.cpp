#include "transform.h"

namespace Vernon {
namespace Utils {

Transform::Transform()
    : origin(Eigen::Vector3f::Zero()), local_origin(Eigen::Vector3f::Zero()), axis_x(Eigen::Vector3f(1.0, 0.0, 0.0)),
      local_axis_x(axis_x), axis_y(Eigen::Vector3f(0.0, 1.0, 0.0)), local_axis_y(axis_y),
      axis_z(Eigen::Vector3f(0.0, 0.0, 1.0)), local_axis_z(axis_z) {}

Transform::Transform(const Eigen::Vector3f &o)
    : origin(o), local_origin(o), axis_x(Eigen::Vector3f(1.0, 0.0, 0.0)), local_axis_x(axis_x),
      axis_y(Eigen::Vector3f(0.0, 1.0, 0.0)), local_axis_y(axis_y), axis_z(Eigen::Vector3f(0.0, 0.0, 1.0)),
      local_axis_z(axis_z) {}

Transform::Transform(const Eigen::Vector3f &o, const Eigen::Vector3f &x, const Eigen::Vector3f &y,
                     const Eigen::Vector3f &z)
    : origin(o), local_origin(o), axis_x(x), local_axis_x(x), axis_y(y), local_axis_y(y), axis_z(z), local_axis_z(z) {}

void Transform::setLocalCoordinate(const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy) {
    local_origin = origin;
    Eigen::Matrix3f rotation = getRotation(rpy);
    local_axis_x = rotation.col(0);
    local_axis_y = rotation.col(1);
    local_axis_z = rotation.col(2);
}

Eigen::Matrix3f Transform::getWorldRotation() const {
    Eigen::Matrix3f rotation;
    rotation.block(0, 0, 3, 1) = axis_x;
    rotation.block(0, 1, 3, 1) = axis_y;
    rotation.block(0, 2, 3, 1) = axis_z;
    return rotation;
}

Eigen::Matrix3f Transform::getLocalRotation() const {
    Eigen::Matrix3f rotation;
    rotation.block(0, 0, 3, 1) = local_axis_x;
    rotation.block(0, 1, 3, 1) = local_axis_y;
    rotation.block(0, 2, 3, 1) = local_axis_z;
    return rotation;
}

} // namespace Utils
} // namespace Vernon
