#ifndef VERNON_GEOMETRY_COLLISION_BOX_VS_SPHERE_HPP
#define VERNON_GEOMETRY_COLLISION_BOX_VS_SPHERE_HPP

#include "geometry/common/box_collider.hpp"
#include "geometry/common/sphere_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const BoxCollider<T, DIM> &cld_a, const SphereCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    Eigen::Vector<T, DIM> closest = cld_a.closestPointInVolume(cld_b.center()).point;
    Eigen::Vector<T, DIM> dir = closest - cld_b.center();

    T radius = cld_b.radius();
    T penetration = std::numeric_limits<T>::max();
    T epislon = utils::epsilon<T>();
    Eigen::Vector<T, DIM> dir_norm = dir.normalized();
    T dist = dir.norm();
    if (dist > radius) {
        result.witness_a = closest;
        result.witness_b = cld_b.center() + radius * dir_norm;
        result.distance = dist - radius;
    } else {
        Contact<T, DIM> ct;
        ct.penetration = radius - dist;
        if (dir.isZero(epislon)) {
            // sphere center is inside the box volume
            dir_norm.setZero();
            dir_norm(0) = 1;
            ClosestPoint<T, DIM> cp = cld_a.closestPointOnSurface(cld_b.center());
            closest = cp.point;
            dir_norm = -cp.direction;
            ct.penetration = radius + (closest - cld_b.center()).norm();
        }
        result.witness_a = closest;
        result.witness_b = cld_b.center() + radius * dir_norm;

        ct.normal = dir_norm;
        ct.contact_point = (result.witness_a + result.witness_b) / 2;

        result.distance = -ct.penetration;
        result.contact = std::move(ct);
    }
    return result;
}

} // namespace vernon::geometry

#endif