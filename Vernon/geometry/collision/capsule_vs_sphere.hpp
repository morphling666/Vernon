#ifndef VERNON_GEOMETRY_COLLISION_CAPSULE_VS_SPHERE_HPP
#define VERNON_GEOMETRY_COLLISION_CAPSULE_VS_SPHERE_HPP

#include "geometry/common/capsule_collider.hpp"
#include "geometry/common/sphere_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const CapsuleCollider<T, DIM> &cld_a,
                                               const SphereCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    T penetration = std::numeric_limits<T>::max();
    T epislon = utils::epsilon<T>();

    const LineSegment<T, DIM> &line1 = cld_a.middleLine();
    Eigen::Vector<T, DIM> closest1 = line1.closestPointOnSegment(cld_b.center());
    Eigen::Vector<T, DIM> closest2 = cld_b.center();
    Eigen::Vector<T, DIM> diff = closest2 - closest1;
    T radius1 = cld_a.radius();
    T radius2 = cld_b.radius();
    T distance = diff.norm();
    Eigen::Vector<T, DIM> diff_norm = diff.normalized();
    T total_radius = radius1 + radius2;
    if (distance < total_radius) {
        Contact<T, DIM> ct;
        ct.penetration = total_radius - distance;
        if (diff.isZero(epislon)) {
            // sphere center on capsule axis: pick any perpendicular
            Eigen::Vector<T, DIM> p = line1.vertex(0) - line1.vertex(1);
            int i;
            for (i = 0; i < DIM; ++i) {
                if (std::abs(p(i)) > 1e-4)
                    break;
            }
            int j = (i + 1) % DIM;
            diff_norm.setZero();
            diff_norm(i) = -p(j);
            diff_norm(j) = p(i);
            diff_norm = diff_norm.normalized();
        }
        ct.normal = -diff_norm;
        ct.contact_point = (closest1 + closest2) / 2;
        result.distance = -ct.penetration;
        result.contact = std::move(ct);
        result.witness_a = closest1 + radius1 * diff_norm;
        result.witness_b = closest2 - radius2 * diff_norm;
    } else {
        result.distance = distance - total_radius;
        result.witness_a = closest1 + radius1 * diff_norm;
        result.witness_b = closest2 - radius2 * diff_norm;
    }

    return result;
}

} // namespace vernon::geometry

#endif
