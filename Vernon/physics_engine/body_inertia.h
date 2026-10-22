#ifndef BODY_INERTIA_H
#define BODY_INERTIA_H

#include "utils/types.h"
#include <Eigen/Eigen>

namespace vernon {
namespace physics {

/// A body's mass, its rotational inertia about its center of mass along the axes of its frame, and where in that frame
/// the center of mass is.
struct BodyInertia {
    f64 mass{0.0};
    Eigen::Matrix3d rotational{Eigen::Matrix3d::Zero()};
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
};

} // namespace physics
} // namespace vernon

#endif
