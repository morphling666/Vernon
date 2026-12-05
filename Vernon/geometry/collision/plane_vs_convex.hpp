#ifndef VERNON_GEOMETRY_COLLISION_PLANE_VS_CONVEX_HPP
#define VERNON_GEOMETRY_COLLISION_PLANE_VS_CONVEX_HPP

#include "geometry/collision/convex_core.hpp"
#include "geometry/common/plane.hpp"

namespace vernon::geometry {

/// \brief The solid half-space below a plane, n.dot(x) <= d, against a convex shape: the shape's point deepest along
/// -n decides. Its feature is the support vertex; a contact manifold finds the face resting on the plane.
template <typename T, int DIM, typename B, typename = std::enable_if_t<is_convex_shape<B>>>
CollisionResult<double, DIM> collide(const PlaneSurface<T, DIM> &a, const B &b, const RelativePose<DIM> &b_in_a) {
    using U = typename ConvexCore<B>::Scalar;
    const double length = a.normal.template cast<double>().norm();
    const Eigen::Vector<double, DIM> up = a.normal.template cast<double>() / length;
    decltype(auto) core = ConvexCore<B>::core(b);
    const auto placed = posed<U, DIM>(core, b_in_a);
    const SupportPoint<double, DIM> deepest = placed.support(-up);
    CollisionResult<double, DIM> result;
    result.normal = -up;
    result.witness_b = deepest.pos - (static_cast<double>(ConvexCore<B>::margin(b)) * up);
    result.distance = up.dot(result.witness_b) - (static_cast<double>(a.distance) / length);
    result.witness_a = result.witness_b - (result.distance * up);
    result.feature_a = none;
    result.feature_b = deepest.vertex ? core.feature({*deepest.vertex}, 1) : Option<Feature>(none);
    return result;
}

template <typename T, int DIM, typename A, typename = std::enable_if_t<is_convex_shape<A>>>
CollisionResult<double, DIM> collide(const A &a, const PlaneSurface<T, DIM> &b, const RelativePose<DIM> &b_in_a) {
    return swapped<DIM>(collide(b, a, b_in_a.inverse()), b_in_a);
}

} // namespace vernon::geometry

#endif
