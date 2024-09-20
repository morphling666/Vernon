#ifndef VERNON_SPHERE_COLLIDER_H
#define VERNON_SPHERE_COLLIDER_H

#include "collider.h"
#include "common.h"

namespace Vernon {
namespace Geometry {

/// \brief oriented bounding box
template <typename T, int DIM> class SphereCollider : public Utils::Transform<T> {
public:
    SphereCollider(T radius) : Utils::Transform<T>(), _sphere{Eigen::Vector<T, DIM>::Zero(), radius} {}
    SphereCollider(const Eigen::Vector<T, DIM> &center, T radius) : Utils::Transform<T>(), _sphere{center, radius} {}
    /// \brief world center
    Eigen::Vector<T, DIM> center() const {
        return Utils::Transform<T>::_frame.mapFromLocalToWorldPosition(_sphere.center);
    }
    /// \brief local center
    const Eigen::Vector<T, DIM> &localCenter() const { return _sphere.center; }
    T radius() const { return _sphere.radius; }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;

        Eigen::Vector<T, DIM> world_center1 = center();
        Eigen::Vector<T, DIM> world_center2 = collider.center();
        T radius1 = radius();
        T radius2 = collider.radius();
        Eigen::Vector<T, DIM> dir = world_center1 - world_center2;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T dist = dir.norm() - (radius1 + radius2);
        if (dist > epislon) {
            // no collision
            result.witness_a = world_center1 - radius1 * dir.normalized();
            result.witness_b = world_center2 + radius2 * dir.normalized();
            result.distance = dist;
            return result;
        }
        // collision
        Contact<T, DIM> ct;
        if (dir.isZero(epislon)) {
            // center collision, select any direction witness
            Eigen::Vector<T, DIM> d = Eigen::Vector<T, DIM>::Zero();
            d(0) = 1;
            dir_norm = d;
        }
        result.witness_a = world_center1 - radius1 * dir_norm;
        result.witness_b = world_center2 + radius2 * dir_norm;
        ct.penetration = std::abs(dist);
        ct.contact_point = (result.witness_a + result.witness_b) / 2;
        ct.normal = dir_norm;
        result.contact = ct;
        result.distance = -ct.penetration;
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const BoxCollider<T, DIM> &collider) const;
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider<T, DIM> &collider) const;
    Eigen::Vector<T, DIM> closestPointToSphere(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> world_center = center();
        Eigen::Vector<T, DIM> dir = point - world_center;
        T epislon = 1e-6;
        if (dir.isZero(epislon)) {
            // point is on center. choose any dirction
            Eigen::Vector<T, DIM> d = Eigen::Vector<T, DIM>::Zero();
            d(0) = 1;
            return world_center + _sphere.radius * d;
        }
        // direction to sphere
        return world_center + _sphere.radius * dir.normalized();
    }

private:
    Bounds<T, DIM> _bounds;
    Sphere<T, DIM> _sphere;
};

template <typename T> using SphereCollider3 = SphereCollider<T, 3>;
template <typename T> using SphereCollider2 = SphereCollider<T, 2>;
using SphereCollider3f = SphereCollider3<float>;
using SphereCollider3d = SphereCollider3<double>;

using SphereCollider2f = SphereCollider2<float>;
using SphereCollider2d = SphereCollider2<double>;

} // namespace Geometry
} // namespace Vernon

#endif