#ifndef VERNON_GEOMETRY_COLLISION_BOX_VS_BOX_HPP
#define VERNON_GEOMETRY_COLLISION_BOX_VS_BOX_HPP

#include "geometry/common/box_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM> T projectOBB(const BoxCollider<T, DIM> &obb, const Eigen::Vector<T, DIM> &axis) {
    Eigen::Vector<T, DIM> half_extents = obb.size() / 2;
    T val = 0;
    for (int i = 0; i < DIM; ++i) {
        val += half_extents(i) * std::abs(axis.dot(obb.orient(i)));
    }
    return val;
}

template <typename T, int DIM>
bool testAxis(const Eigen::Vector<T, DIM> &axis, const BoxCollider<T, DIM> &obb1, const BoxCollider<T, DIM> &obb2,
              T &penetration, Eigen::Vector<T, DIM> &contact_normal, CollisionResult<T, DIM> &result) {
    T epislon = utils::epsilon<T>();
    if (axis.isZero(epislon))
        return true; // skip near-zero axis vectors (parallel edges)

    Eigen::Vector<T, DIM> normal = axis.normalized();

    T projection1 = projectOBB(obb1, normal);
    T projection2 = projectOBB(obb2, normal);

    T distance = (obb2.center() - obb1.center()).dot(normal);
    if (distance < 0) {
        normal = -normal;
        distance = -distance;
    }

    T overlap = projection1 + projection2 - distance;
    if (overlap < 0) {
        T dist = std::abs(overlap);
        if (dist < result.distance) {
            result.distance = dist;
            result.witness_a = obb1.center() + normal * projection1;
            result.witness_b = obb2.center() - normal * projection2;
        }
        return false; // separating axis exists
    }
    if (overlap < penetration) {
        penetration = overlap;
        contact_normal = -normal;
        result.witness_a = obb1.center() + normal * projection1;
        result.witness_b = obb2.center() - normal * projection2;
    }
    return true;
}

template <typename T, int DIM>
CollisionResult<T, DIM> collisionDetectionImpl(const BoxCollider<T, DIM> &cld_a, const BoxCollider<T, DIM> &cld_b) {
    CollisionResult<T, DIM> result;
    T penetration = std::numeric_limits<T>::max();
    if constexpr (DIM == 2) {
        // 2D OBB-OBB not implemented yet
    } else if constexpr (DIM == 3) {
        Eigen::Vector<T, DIM> contact_normal;

        // 6 face-normal axes
        for (int i = 0; i < DIM; ++i) {
            if (!testAxis<T, DIM>(cld_a.orient(i), cld_a, cld_b, penetration, contact_normal, result)) {
                return result;
            }
            if (!testAxis<T, DIM>(cld_b.orient(i), cld_a, cld_b, penetration, contact_normal, result)) {
                return result;
            }
        }

        // 9 edge-edge cross axes
        for (int i = 0; i < DIM; ++i) {
            for (int j = 0; j < DIM; ++j) {
                if (!testAxis<T, DIM>(cld_a.orient(i).cross(cld_b.orient(j)), cld_a, cld_b, penetration, contact_normal,
                                      result)) {
                    return result;
                }
            }
        }
        result.distance = -penetration;
        Contact<T, DIM> ct;
        ct.normal = contact_normal;
        ct.penetration = penetration;
        ct.contact_point = (result.witness_a + result.witness_b) / 2;
        result.contact = std::move(ct);
    }
    return result;
}

} // namespace vernon::geometry

#endif
