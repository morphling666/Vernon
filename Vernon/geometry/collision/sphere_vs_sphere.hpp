#ifndef VERNON_GEOMETRY_COLLISION_SPHERE_VS_SPHERE_HPP
#define VERNON_GEOMETRY_COLLISION_SPHERE_VS_SPHERE_HPP

#include "geometry/collision/convex_core.hpp"

namespace vernon::geometry {

/// \brief balls about `a` and `b`, in the frame they are given in
template <int DIM>
CollisionResult<double, DIM> collideBalls(const Eigen::Vector<double, DIM> &a, double radius_a,
                                          const Eigen::Vector<double, DIM> &b, double radius_b) {
    const Eigen::Vector<double, DIM> offset = a - b;
    const double length = offset.norm();
    // coincident centers separate along any axis
    const Eigen::Vector<double, DIM> normal = length > utils::epsilon<double>()
                                                  ? Eigen::Vector<double, DIM>(offset / length)
                                                  : Eigen::Vector<double, DIM>(Eigen::Vector<double, DIM>::UnitX());
    CollisionResult<double, DIM> result;
    result.normal = normal;
    result.distance = length - radius_a - radius_b;
    result.witness_a = a - (radius_a * normal);
    result.witness_b = b + (radius_b * normal);
    result.feature_a = none;
    result.feature_b = none;
    return result;
}

template <typename T, int DIM>
CollisionResult<double, DIM> collide(const Sphere<T, DIM> &a, const Sphere<T, DIM> &b,
                                     const RelativePose<DIM> &b_in_a) {
    return collideBalls<DIM>(Eigen::Vector<double, DIM>::Zero(), a.radius(), b_in_a.translation, b.radius());
}

} // namespace vernon::geometry

#endif
