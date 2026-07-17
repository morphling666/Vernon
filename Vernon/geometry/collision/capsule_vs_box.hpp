#ifndef VERNON_GEOMETRY_COLLISION_CAPSULE_VS_BOX_HPP
#define VERNON_GEOMETRY_COLLISION_CAPSULE_VS_BOX_HPP

#include "geometry/common/box_collider.hpp"
#include "geometry/common/capsule_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const CapsuleCollider<T, DIM> &cld_a, const BoxCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    const LineSegment<T, DIM> &line = cld_a.middleLine();
    Eigen::Vector<T, DIM> segment_point = line.closestPointOnSegment(cld_b.center());
    Eigen::Vector<T, DIM> obb_point = cld_b.closestPointInVolume(segment_point).point;

    Eigen::Vector<T, DIM> dir = obb_point - segment_point;
    T radius = cld_a.radius();
    T penetration = std::numeric_limits<T>::max();
    T epislon = utils::epsilon<T>();
    Eigen::Vector<T, DIM> dir_norm = dir.normalized();
    T dist = dir.norm();
    if (dist > radius) {
        result.witness_a = segment_point + radius * dir_norm;
        result.witness_b = obb_point;
        result.distance = dist - radius;
    } else {
        Contact<T, DIM> ct;
        ct.penetration = std::abs(radius - dist);
        if (dir.isZero(epislon)) {
            // segment point lies inside the box volume
            ClosestPoint<T, DIM> cp = cld_b.closestPointOnSurface(segment_point);
            obb_point = cp.point;
            dir_norm = -cp.direction;
            ct.penetration = radius + (cp.point - segment_point).norm();
        }
        result.witness_a = segment_point + radius * dir_norm;
        result.witness_b = obb_point;

        ct.normal = -dir_norm;
        ct.contact_point = (result.witness_a + result.witness_b) / 2;
        result.distance = -ct.penetration;
        result.contact = std::move(ct);
    }
    return result;
}

} // namespace vernon::geometry

#endif