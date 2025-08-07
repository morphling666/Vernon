#include "common.h"
#include "utils/utils.h"

namespace vernon {
namespace geometry {

NormalCoord NormalCoord::rotationToNormal(NormalCoord &coord, Eigen::Vector3f &target_normal) {
    NormalCoord res;
    Eigen::Vector3f axis = coord.n.cross(target_normal).normalized();
    float cos_theta = coord.n.dot(target_normal);
    float sin_theta = coord.n.cross(target_normal).norm();
    // Eigen::Matrix3f A = Eigen::Matrix3f::Zero();
    // A(0, 1) = -axis(2);
    // A(0, 2) = axis(1);
    // A(1, 2) = -axis(0);
    // A(1, 0) = -A(0, 1);
    // A(2, 1) = -A(1, 2);
    // A(2, 0) = -A(0, 2);
    // Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity() + A * sin_theta + A * A * (1 - cos_theta);
    res.e1 = utils::rotateWithAxis(coord.e1, axis, sin_theta, cos_theta).normalized();
    // res.e1 = (rotation * coord.e1).normalized();
    res.n = target_normal.normalized();
    res.e2 = res.n.cross(res.e1);
    // float cos_theta_check = res.e1.dot(coord.e1);
    // float orth_check = res.e1.dot(res.n);
    // printf("coord dot=%f\n", coord.e1.dot(coord.n));
    // printf("theta=%f, theta2=%f, dot=%f\n",cos_theta, cos_theta_check, orth_check);
    return res;
}

} // namespace geometry
} // namespace vernon