#ifndef VERNON_GEOMETRY_COLLISION_SPHERE_VS_SPHERE_HPP
#define VERNON_GEOMETRY_COLLISION_SPHERE_VS_SPHERE_HPP

#include "geometry/common/sphere_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const SphereCollider<T, DIM> &cld_a,
                                               const SphereCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    T penetration = std::numeric_limits<T>::max();
    T epislon = utils::epsilon<T>();

    Eigen::Vector<T, DIM> world_center1 = cld_a.center();
    Eigen::Vector<T, DIM> world_center2 = cld_b.center();
    T radius1 = cld_a.radius();
    T radius2 = cld_b.radius();
    Eigen::Vector<T, DIM> dir = world_center1 - world_center2;
    Eigen::Vector<T, DIM> dir_norm = dir.normalized();
    T dist = dir.norm() - (radius1 + radius2);
    if (dist > epislon) {
        result.witness_a = world_center1 - radius1 * dir.normalized();
        result.witness_b = world_center2 + radius2 * dir.normalized();
        result.distance = dist;
        return result;
    }
    Contact<T, DIM> ct;
    if (dir.isZero(epislon)) {
        // coincident centers: pick any direction
        Eigen::Vector<T, DIM> d = Eigen::Vector<T, DIM>::Zero();
        d(0) = 1;
        dir_norm = d;
    }
    result.witness_a = world_center1 - radius1 * dir_norm;
    result.witness_b = world_center2 + radius2 * dir_norm;
    ct.penetration = std::abs(dist);
    ct.contact_point = (result.witness_a + result.witness_b) / 2;
    ct.normal = dir_norm;
    result.distance = -ct.penetration;
    result.contact = std::move(ct);
    return result;
}

} // namespace vernon::geometry

#endif
