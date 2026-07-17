#ifndef VERNON_GEOMETRY_COLLISION_CONVEXHULL_VS_BOX_HPP
#define VERNON_GEOMETRY_COLLISION_CONVEXHULL_VS_BOX_HPP

#include "geometry/common/box_collider.hpp"
#include "geometry/common/convex_hull_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const ConvexHullCollider<T, DIM> &cld_a,
                                               const BoxCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    ConvexCollision<DIM> convex_collision(
        [&cld_a](const Eigen::Vector<double, DIM> &dir) { return cld_a.getSupportVertex(dir.template cast<T>()); },
        [&cld_b](const Eigen::Vector<double, DIM> &dir) { return cld_b.getSupportVertex(dir.template cast<T>()); });
    auto res = convex_collision.distance();
    return result;
}

} // namespace vernon::geometry

#endif