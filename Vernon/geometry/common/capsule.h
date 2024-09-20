#ifndef CAPSULE_H
#define CAPSULE_H

#include "common.h"
// #include "collider.h"
#include "box.h"

#include <iostream>
#include <limits>
#include <unordered_map>

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class CapsuleCollider : public Utils::Transform<T> {
public:
    CapsuleCollider(const Eigen::Vector<T, DIM> &start, const Eigen::Vector<T, DIM> &end, T radius)
        : Utils::Transform<T>(), _capsule{start, end, radius} {}

    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;

        LineSegment<T, DIM> line1{_capsule.start_point, _capsule.end_point};
        LineSegment<T, DIM> line2{collider._capsule.start_point, collider._capsule.end_point};
        // return closest1, closest2
        LineSegment<T, DIM> ps = line1.closestPointsBetweenSegments(line2);

        const Eigen::Vector<T, DIM> &closest1 = ps.endpoint1;
        const Eigen::Vector<T, DIM> &closest2 = ps.endpoint2;
        // Calculate the vector between closest points and distance
        Eigen::Vector<T, DIM> diff = closest2 - closest1;
        // std::cout<<"c1="<<closest1<<",c2="<<closest2<<std::endl;
        T radius1 = radius();
        T radius2 = collider.radius();
        T distance = diff.norm();
        Eigen::Vector<T, DIM> diff_norm = diff.normalized();
        // Check if there is a collision
        T total_radius = _capsule.radius + collider._capsule.radius;
        if (distance < total_radius) {
            // collision
            Contact<T, DIM> ct;
            ct.penetration = total_radius - distance;
            if (diff.isZero(epislon)) {
                // line segment intersection
                if (line1.parallel(line2)) {
                    // choose any vector pependular to capsule middle line
                    Eigen::Vector<T, DIM> p = line1.endpoint1 - line1.endpoint2;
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
                } else {
                    diff_norm =
                        (line1.endpoint1 - line1.endpoint2).cross(line2.endpoint1 - line2.endpoint2).normalized();
                }
            }
            ct.normal = diff_norm;
            ct.contact_point = (closest1 + closest2) / 2;
            result.contact = ct;
            result.distance = -ct.penetration;
            result.witness_a = closest1 + radius1 * diff_norm;
            result.witness_b = closest2 - radius2 * diff_norm;
        } else {
            // no collision
            result.distance = distance - total_radius;
            result.witness_a = closest1 + radius1 * diff_norm;
            result.witness_b = closest2 - radius2 * diff_norm;
        }

        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;

        LineSegment<T, DIM> line1{_capsule.start_point, _capsule.end_point};
        // return closest1, closest2
        Eigen::Vector<T, DIM> closest1 = line1.closestPointToSegment(collider.center());
        Eigen::Vector<T, DIM> closest2 = collider.center();
        // Calculate the vector between closest points and distance
        Eigen::Vector<T, DIM> diff = closest2 - closest1;
        // std::cout<<"c1="<<closest1<<",c2="<<closest2<<std::endl;
        T radius1 = radius();
        T radius2 = collider.radius();
        T distance = diff.norm();
        Eigen::Vector<T, DIM> diff_norm = diff.normalized();
        // Check if there is a collision
        T total_radius = radius1 + radius2;
        if (distance < total_radius) {
            // collision
            Contact<T, DIM> ct;
            ct.penetration = total_radius - distance;
            if (diff.isZero(epislon)) {
                // line segment intersection point
                // choose any vector pependular to capsule middle line
                Eigen::Vector<T, DIM> p = line1.endpoint1 - line1.endpoint2;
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
            ct.normal = diff_norm;
            ct.contact_point = (closest1 + closest2) / 2;
            result.contact = ct;
            result.distance = -ct.penetration;
            result.witness_a = closest1 + radius1 * diff_norm;
            result.witness_b = closest2 - radius2 * diff_norm;
        } else {
            // no collision
            result.distance = distance - total_radius;
            result.witness_a = closest1 + radius1 * diff_norm;
            result.witness_b = closest2 - radius2 * diff_norm;
        }

        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const BoxCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        LineSegment<T, DIM> line{_capsule.start_point, _capsule.end_point};
        Eigen::Vector<T, DIM> segment_point = line.closestPointToSegment(collider.center());
        Eigen::Vector<T, DIM> obb_point = collider.closestPointToBox(segment_point);

        Eigen::Vector<T, DIM> dir = obb_point - segment_point;
        T radius = _capsule.radius;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T dist = dir.norm();
        if (dist > radius) {
            // no collision
            result.witness_a = segment_point + radius * dir_norm;
            result.witness_b = obb_point;
            result.distance = dist - radius;
        } else {
            if (dir.isZero(epislon)) {
                // closest point is on sphere center, select any dir
                dir_norm.setZero();
                dir_norm(0) = 1;
            }
            result.witness_a = segment_point + radius * dir_norm;
            result.witness_b = obb_point;
            Contact<T, DIM> ct;
            ct.normal = -dir_norm;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;
            ct.penetration = std::abs(radius - dist);
            result.contact = ct;
            result.distance = -ct.penetration;
        }
        return result;
    }
    T radius() const { return _capsule.radius; }

private:
    Bounds<T, DIM> _bounds;
    Capsule<T, DIM> _capsule;
};

template <typename T, int DIM>
CollisionResult<T, DIM> SphereCollider<T, DIM>::collisionDetection(const CapsuleCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T, int DIM>
CollisionResult<T, DIM> BoxCollider<T, DIM>::collisionDetection(const CapsuleCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T> using CapsuleCollider3 = CapsuleCollider<T, 3>;
template <typename T> using CapsuleCollider2 = CapsuleCollider<T, 2>;
using CapsuleCollider3f = CapsuleCollider3<float>;
using CapsuleCollider3d = CapsuleCollider3<double>;

using CapsuleCollider2f = CapsuleCollider2<float>;
using CapsuleCollider2d = CapsuleCollider2<double>;

} // namespace Geometry
} // namespace Vernon

#endif