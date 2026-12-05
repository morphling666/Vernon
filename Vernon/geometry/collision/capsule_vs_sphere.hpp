#ifndef VERNON_GEOMETRY_COLLISION_CAPSULE_VS_SPHERE_HPP
#define VERNON_GEOMETRY_COLLISION_CAPSULE_VS_SPHERE_HPP

#include "geometry/collision/convex_core.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<double, DIM> collide(const Capsule<T, DIM> &a, const Sphere<T, DIM> &b,
                                     const RelativePose<DIM> &b_in_a) {
    const LineSegment<double, DIM> axis(a.startPoint().template cast<double>(), a.endPoint().template cast<double>());
    const Eigen::Vector<double, DIM> &center = b_in_a.translation;
    const Eigen::Vector<double, DIM> on_axis = axis.closestPointOnSegment(center);
    const Eigen::Vector<double, DIM> offset = on_axis - center;
    const double length = offset.norm();
    // a sphere centered on the axis separates across it
    const Eigen::Vector<double, DIM> normal =
        length > utils::epsilon<double>()
            ? Eigen::Vector<double, DIM>(offset / length)
            : anyPerpendicular<double, DIM>(Eigen::Vector<double, DIM>(axis.vertex(1) - axis.vertex(0)));
    CollisionResult<double, DIM> result;
    result.normal = normal;
    result.distance = length - a.radius() - b.radius();
    result.witness_a = on_axis - (a.radius() * normal);
    result.witness_b = center + (b.radius() * normal);
    result.feature_a = none;
    result.feature_b = none;
    return result;
}

/// \brief computed as the capsule against the sphere, in the sphere's frame and back
template <typename T, int DIM>
CollisionResult<double, DIM> collide(const Sphere<T, DIM> &a, const Capsule<T, DIM> &b,
                                     const RelativePose<DIM> &b_in_a) {
    return swapped<DIM>(collide(b, a, b_in_a.inverse()), b_in_a);
}

} // namespace vernon::geometry

#endif
