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

template <typename T, int DIM> class CapsuleCollider : public BoundTrait<T, DIM> {
public:
    CapsuleCollider(const Eigen::Vector<T, DIM> &start, const Eigen::Vector<T, DIM> &end, T radius)
        : BoundTrait<T, DIM>(), _capsule{start, end, radius} {
        buildBounds();
    }

    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;

        LineSegment<T, DIM> line1(_capsule.start_point, _capsule.end_point);
        LineSegment<T, DIM> line2(collider._capsule.start_point, collider._capsule.end_point);
        // return closest1, closest2
        LineSegment<T, DIM> ps = line1.closestPointsBetweenSegments(line2);

        const Eigen::Vector<T, DIM> &closest1 = ps.vertex(0);
        const Eigen::Vector<T, DIM> &closest2 = ps.vertex(1);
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
                } else {
                    diff_norm =
                        (line1.vertex(0) - line1.vertex(1)).cross(line2.vertex(0) - line2.vertex(1)).normalized();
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

        LineSegment<T, DIM> line1(_capsule.start_point, _capsule.end_point);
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
        LineSegment<T, DIM> line(_capsule.start_point, _capsule.end_point);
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
    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v;
        Eigen::Vector<T, DIM> max_v;
        Eigen::Vector<T, DIM> dir = _capsule.end_point - _capsule.start_point;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> axis = Eigen::Vector<T, DIM>::Zero();
            axis(i) = 1;
            T dist = dir.dot(axis);
            if (dist > 0) {
                max_v(i) = (_capsule.start_point + axis * (dir.dot(axis) + _capsule.radius))(i);
                min_v(i) = (_capsule.start_point - axis * _capsule.radius)(i);
            } else {
                max_v(i) = (_capsule.start_point + axis * _capsule.radius)(i);
                min_v(i) = (_capsule.start_point - axis * (-dist + _capsule.radius))(i);
            }
        }
        BoundTrait<T, DIM>::_bounds.template emplaceBound<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        Eigen::Vector<T, DIM> center = (_capsule.start_point + _capsule.end_point) / 2;
        BoundTrait<T, DIM>::_bounds.template emplaceBound<SphereBound<T, DIM>>(_capsule.radius, std::move(center));
    }

protected:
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

/// \brief support 3d transform
template <typename T> class CapsuleCollider3 : public CapsuleCollider<T, 3>, public Utils::Transform<T> {
public:
    CapsuleCollider3(Eigen::Vector3<T> start, Eigen::Vector3<T> end, T radius)
        : CapsuleCollider<T, 3>(std::move(start), std::move(end), radius), Utils::Transform<T>() {
        Eigen::Vector3<T> n =
            (CapsuleCollider<T, 3>::_capsule.end_point - CapsuleCollider<T, 3>::_capsule.start_point).normalized();
        Eigen::Vector3<T> center =
            (CapsuleCollider<T, 3>::_capsule.start_point + CapsuleCollider<T, 3>::_capsule.end_point) / 2;
        Eigen::Vector3<T> t, b;
        getTBFromN<T>(n, t, b);
        Eigen::Matrix3<T> orient;
        orient.col(0) = t.normalized();
        orient.col(1) = b.normalized();
        orient.col(2) = n;
        Utils::Transform<T>::_frame = Utils::Frame<T>(center, orient);
    }

protected:
    void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        CapsuleCollider<T, 3>::_capsule.start_point += world_offset;
        CapsuleCollider<T, 3>::_capsule.end_point += world_offset;
        CapsuleCollider<T, 3>::buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const Utils::Frame<T> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector3<T> local_start =
            factor * ref_frame.mapFromWorldToLocalPosition(CapsuleCollider<T, 3>::_capsule.start_point);
        Eigen::Vector3<T> local_end =
            factor * ref_frame.mapFromWorldToLocalPosition(CapsuleCollider<T, 3>::_capsule.end_point);
        CapsuleCollider<T, 3>::_capsule.start_point = ref_frame.mapFromLocalToWorldPosition(local_start);
        CapsuleCollider<T, 3>::_capsule.end_point = ref_frame.mapFromLocalToWorldPosition(local_end);
        CapsuleCollider<T, 3>::_capsule.radius *= factor;
        CapsuleCollider<T, 3>::buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> local_start =
            rotation * ref_frame.mapFromWorldToLocalPosition(CapsuleCollider<T, 3>::_capsule.start_point);
        Eigen::Vector3<T> local_end =
            rotation * ref_frame.mapFromWorldToLocalPosition(CapsuleCollider<T, 3>::_capsule.end_point);
        CapsuleCollider<T, 3>::_capsule.start_point = ref_frame.mapFromLocalToWorldPosition(local_start);
        CapsuleCollider<T, 3>::_capsule.end_point = ref_frame.mapFromLocalToWorldPosition(local_end);
        CapsuleCollider<T, 3>::buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans, const Utils::Frame<T> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

using CapsuleCollider3f = CapsuleCollider3<float>;
using CapsuleCollider3d = CapsuleCollider3<double>;

} // namespace Geometry
} // namespace Vernon

#endif