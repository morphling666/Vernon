#ifndef VERNON_GEOMETRY_COLLISION_CAPSULE_VS_CAPSULE_HPP
#define VERNON_GEOMETRY_COLLISION_CAPSULE_VS_CAPSULE_HPP

#include "geometry/collision/convex_core.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<double, DIM> collide(const Capsule<T, DIM> &a, const Capsule<T, DIM> &b,
                                     const RelativePose<DIM> &b_in_a) {
    using Vector = Eigen::Vector<double, DIM>;
    const LineSegment<double, DIM> axis_a(a.startPoint().template cast<double>(), a.endPoint().template cast<double>());
    const LineSegment<double, DIM> axis_b(b_in_a.point(b.startPoint().template cast<double>()),
                                          b_in_a.point(b.endPoint().template cast<double>()));
    const LineSegment<double, DIM> closest = axis_a.closestPointsBetweenSegments(axis_b);
    const Vector on_a = closest.vertex(0);
    const Vector on_b = closest.vertex(1);
    const Vector offset = on_a - on_b;
    const double length = offset.norm();
    const Vector direction_a = axis_a.vertex(1) - axis_a.vertex(0);
    Vector normal;
    if (length > utils::epsilon<double>()) {
        normal = offset / length;
    } else {
        // crossing axes separate along their common perpendicular, parallel ones across their direction
        normal = anyPerpendicular<double, DIM>(direction_a);
        if constexpr (DIM == 3) {
            const Vector across = direction_a.cross(Vector(axis_b.vertex(1) - axis_b.vertex(0)));
            if (!across.isZero(utils::epsilon<double>())) {
                normal = across.normalized();
            }
        }
    }
    CollisionResult<double, DIM> result;
    result.normal = normal;
    result.distance = length - a.radius() - b.radius();
    result.witness_a = on_a - (a.radius() * normal);
    result.witness_b = on_b + (b.radius() * normal);
    result.feature_a = none;
    result.feature_b = none;
    return result;
}

} // namespace vernon::geometry

#endif
