#ifndef VERNON_BOX_H
#define VERNON_BOX_H

#include "common.h"
// #include "collider.h"
#include "sphere_collider.h"

namespace Vernon {
namespace Geometry {

/// \brief calculate n!
template <size_t N> unsigned long factorial() {
    if constexpr (N == 1)
        return 1;
    return N * factorial<N - 1>();
}

/// \brief calculate C(n, r)
template <size_t N, size_t R> unsigned long nChooser() {
    unsigned long sum = 1;
    for (int i = 1; i <= R; ++i) {
        sum = sum * (N - R + 1) / i;
    }
    return sum;
}

/// \brief oriented bounding box
template <typename T, int DIM> class BoxCollider : public Utils::Transform<T> {
public:
    BoxCollider(const Eigen::Vector<T, DIM> &size) : Utils::Transform<T>(), _box{Eigen::Vector<T, DIM>::Zero(), size} {}
    BoxCollider(const Eigen::Vector<T, DIM> &center, const Eigen::Vector<T, DIM> &size)
        : Utils::Transform<T>(), _box{center, size} {}
    const Eigen::Vector<T, DIM> &center() const { return _box.center; }
    const Eigen::Vector<T, DIM> &size() const { return _box.size; }
    CollisionResult<T, DIM> collisionDetection(const BoxCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        if constexpr (DIM == 2) {
            // temopral no implement for 2D version
        } else if constexpr (DIM == 3) {
            Eigen::Vector<T, DIM> contact_normal;

            // Test each face normal of both boxes
            for (int i = 0; i < DIM; ++i) {
                if (!testAxis(Utils::Transform<T>::_frame.axis(i), *this, collider, penetration, contact_normal,
                              result)) {
                    return result; // Early exit on no collision
                }
                if (!testAxis(collider.frame().axis(i), *this, collider, penetration, contact_normal, result)) {
                    return result; // Early exit on no collision
                }
            }

            // Test cross axis (projections) between pairs of edges
            for (int i = 0; i < DIM; ++i) {
                for (int j = 0; j < DIM; ++j) {
                    if (!testAxis(Utils::Transform<T>::_frame.axis(i).cross(collider.frame().axis(j)), *this, collider,
                                  penetration, contact_normal, result)) {
                        return result; // Early exit on no collision
                    }
                }
            }
            std::cout << "pen=" << penetration << ",normal=" << contact_normal << std::endl;
            // If collision is detected, store contact normal and penetration depth
            // result.witness_a = center() - contact_normal * (size() / 2).norm(); // Simple approximation
            // result.witness_b = collider.center() + contact_normal * (collider.size() / 2).norm(); // Simple
            // approximation
            result.distance = -penetration;
            Contact<T, DIM> ct;
            ct.normal = contact_normal;
            ct.penetration = penetration;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;
        }
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        Eigen::Vector<T, DIM> closest = closestPointToBox(collider.center());
        Eigen::Vector<T, DIM> dir = closest - collider.center();
        T radius = collider.radius();
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T dist = dir.norm();
        if (dist > radius) {
            // no collision
            result.witness_a = closest;
            result.witness_b = collider.center() + radius * dir_norm;
            result.distance = dist - radius;
        } else {
            if (dir.isZero(epislon)) {
                // closest point is on sphere center, select any dir
                dir_norm.setZero();
                dir_norm(0) = 1;
            }
            result.witness_a = closest;
            result.witness_b = collider.center() + radius * dir_norm;
            Contact<T, DIM> ct;
            ct.normal = -dir_norm;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;
            ct.penetration = std::abs(radius - dist);
            result.contact = ct;
            result.distance = -ct.penetration;
        }
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider<T, DIM> &collider) const;
    Eigen::Vector<T, DIM> closestPointToBox(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> d = point - _box.center;
        // Start result at center of box; make steps from there
        Eigen::Vector<T, DIM> q = _box.center;
        Eigen::Vector<T, DIM> half_extent = _box.size / 2;
        // For each OBB axis...
        for (int i = 0; i < DIM; i++) {
            // ...project d onto that axis to get the distance
            // along the axis of d from the box center
            T dist = d.dot(Utils::Transform<T>::_frame.axis(i));
            // If distance farther than the box extents, clamp to the box
            if (dist > half_extent(i))
                dist = half_extent(i);
            if (dist < -half_extent(i))
                dist = -half_extent(i);
            // Step that distance along the axis to get world coordinate
            q += dist * Utils::Transform<T>::_frame.axis(i);
        }
        return q;
    }

private:
    static T projectOBB(const BoxCollider &obb, const Eigen::Vector<T, DIM> &axis) {
        Eigen::Vector<T, DIM> half_extents = obb.size() / 2;
        T val = 0;
        for (int i = 0; i < DIM; ++i) {
            val += half_extents(i) * std::abs(axis.dot(obb._frame.axis(i)));
        }
        return val;
    }
    static bool testAxis(const Eigen::Vector<T, DIM> &axis, const BoxCollider &obb1, const BoxCollider &obb2,
                         T &penetration, Eigen::Vector<T, DIM> &contact_normal, CollisionResult<T, DIM> &result) {
        std::cout << "test axis=" << axis << std::endl;
        T epislon = 1e-6;
        if (axis.isZero(epislon))
            return true; // Skip near-zero axis vectors

        Eigen::Vector<T, DIM> normal = axis.normalized();

        T projection1 = projectOBB(obb1, normal);
        T projection2 = projectOBB(obb2, normal);

        T distance = (obb2.center() - obb1.center()).dot(normal);
        if (distance < 0) {
            normal = -normal;
            distance = -distance;
        }

        T overlap = projection1 + projection2 - distance;
        std::cout << "proj1=" << projection1 << ",proj2=" << projection2 << ",dist=" << distance << std::endl;
        if (overlap < 0) {
            T dist = std::abs(overlap);
            if (dist < result.distance) {
                result.distance = dist;
                result.witness_a = obb1.center() + normal * projection1;
                result.witness_b = obb2.center() - normal * projection2;
            }
            return false; // A separation exists
        }
        if (overlap < penetration) {
            penetration = overlap;
            contact_normal = normal;
            result.witness_a = obb1.center() + normal * projection1;
            result.witness_b = obb2.center() - normal * projection2;
        }
        return true;
    }

    Bounds<T, DIM> _bounds;
    Box<T, DIM> _box;
};

template <typename T, int DIM>
CollisionResult<T, DIM> SphereCollider<T, DIM>::collisionDetection(const BoxCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T> using BoxCollider3 = BoxCollider<T, 3>;
template <typename T> using BoxCollider2 = BoxCollider<T, 2>;
using BoxCollider3f = BoxCollider3<float>;
using BoxCollider3d = BoxCollider3<double>;

using BoxCollider2f = BoxCollider2<float>;
using BoxCollider2d = BoxCollider2<double>;

} // namespace Geometry
} // namespace Vernon

#endif