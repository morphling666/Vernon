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
template <typename T, int DIM> class BoxCollider : public BoundTrait<T, DIM>, public Box<T, DIM> {
public:
    BoxCollider(Eigen::Vector<T, DIM> size, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero(),
                Eigen::Matrix<T, DIM, DIM> orient = Eigen::Matrix<T, DIM, DIM>::Identity())
        : BoundTrait<T, DIM>(), Box<T, DIM>{std::move(size), std::move(center), std::move(orient)} {
        buildBounds();
    }

    CollisionResult<T, DIM> collisionDetection(const BoxCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        if constexpr (DIM == 2) {
            // temopral no implement for 2D version
        } else if constexpr (DIM == 3) {
            Eigen::Vector<T, DIM> contact_normal;

            // Test each face normal of both boxes
            for (int i = 0; i < DIM; ++i) {
                if (!testAxis(Box<T, DIM>::orient(i), *this, collider, penetration, contact_normal, result)) {
                    return result; // Early exit on no collision
                }
                if (!testAxis(collider.orient(i), *this, collider, penetration, contact_normal, result)) {
                    return result; // Early exit on no collision
                }
            }

            // Test cross axis (projections) between pairs of edges
            for (int i = 0; i < DIM; ++i) {
                for (int j = 0; j < DIM; ++j) {
                    if (!testAxis(Box<T, DIM>::orient(i).cross(collider.orient(j)), *this, collider, penetration,
                                  contact_normal, result)) {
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
            result.contact = std::move(ct);
        }
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        Eigen::Vector<T, DIM> closest = Box<T, DIM>::closestPointInVolume(collider.center()).point;
        Eigen::Vector<T, DIM> dir = closest - collider.center();
        std::cout << "closest=" << closest << std::endl;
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
            ClosestPoint<T, DIM> cp = Box<T, DIM>::closestPointOnSurface(collider.center());
            Eigen::Vector<T, DIM> &point_on_box = cp.point;
            dir_norm = cp.direction;
            result.witness_a = point_on_box;
            result.witness_b = collider.center() - radius * dir_norm;
            Contact<T, DIM> ct;
            ct.normal = dir_norm;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;
            ct.penetration = radius + (point_on_box - collider.center()).norm();
            result.distance = -ct.penetration;
            result.contact = std::move(ct);
        }
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider<T, DIM> &collider) const;
    void buildBounds() {
        // add aabb boud
        AxisAlignedBound<T, DIM> aabb;
        size_t v_size = (1 << DIM);
        for (size_t i = 0; i < v_size; ++i) {
            Eigen::Vector<T, DIM> p = Box<T, DIM>::_center;
            for (int j = 0; j < DIM; ++j) {
                if (i & (1 << j)) {
                    // if 1 bit, orient + direction
                    p += Box<T, DIM>::orient(j) * Box<T, DIM>::_size(j);
                } else {
                    // if 0 bit, orient - direction
                    p -= Box<T, DIM>::orient(j) * Box<T, DIM>::_size(j);
                }
                aabb.Union(p);
            }
        }
        BoundTrait<T, DIM>::_bounds.template emplaceBound<AxisAlignedBound<T, DIM>>(std::move(aabb));
        // add sphere bound
        BoundTrait<T, DIM>::_bounds.template emplaceBound<SphereBound<T, DIM>>(Box<T, DIM>::_size.norm() / 2,
                                                                               Box<T, DIM>::_center);
    }

protected:
    static T projectOBB(const BoxCollider &obb, const Eigen::Vector<T, DIM> &axis) {
        Eigen::Vector<T, DIM> half_extents = obb.size() / 2;
        T val = 0;
        for (int i = 0; i < DIM; ++i) {
            val += half_extents(i) * std::abs(axis.dot(obb.orient(i)));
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

/// \brief support 3d transform
template <typename T> class BoxCollider3 : public BoxCollider<T, 3>, public Utils::Transform<T> {
public:
    BoxCollider3(Eigen::Vector3<T> size, Eigen::Vector3<T> center = Eigen::Vector3<T>::Zero(),
                 Eigen::Matrix3<T> orient = Eigen::Matrix3<T>::Identity())
        : BoxCollider<T, 3>(std::move(size), std::move(center), std::move(orient)), Utils::Transform<T>() {
        Utils::Transform<T>::_frame = Utils::Frame<T>(BoxCollider<T, 3>::_center, BoxCollider<T, 3>::_orient);
    }

protected:
    void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        BoxCollider<T, 3>::_center += world_offset;
        BoxCollider<T, 3>::buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> local_center =
            ref_frame.mapFromWorldToLocalPosition(BoxCollider<T, 3>::_center).cwiseProduct(scale_factor);

        BoxCollider<T, 3>::_center = ref_frame.mapFromLocalToWorldPosition(local_center);
        BoxCollider<T, 3>::_size = BoxCollider<T, 3>::_size.cwiseProduct(scale_factor);
        BoxCollider<T, 3>::buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> local_center = rotation * ref_frame.mapFromWorldToLocalPosition(BoxCollider<T, 3>::_center);

        BoxCollider<T, 3>::_center = ref_frame.mapFromLocalToWorldPosition(local_center);

        // update world orient
        Eigen::Vector3<T> local_orient_x = rotation * ref_frame.mapFromWorldToLocalVector(BoxCollider<T, 3>::orient(0));
        Eigen::Vector3<T> local_orient_y = rotation * ref_frame.mapFromWorldToLocalVector(BoxCollider<T, 3>::orient(1));
        Eigen::Vector3<T> local_orient_z = rotation * ref_frame.mapFromWorldToLocalVector(BoxCollider<T, 3>::orient(2));
        Eigen::Matrix3<T> world_axis;
        world_axis.col(0) = ref_frame.mapFromLocalToWorldVector(local_orient_x);
        world_axis.col(1) = ref_frame.mapFromWorldToLocalVector(local_orient_y);
        world_axis.col(2) = ref_frame.mapFromWorldToLocalVector(local_orient_z);
        BoxCollider<T, 3>::_orient = Utils::GramSchmidtProcess<T, 3>(world_axis);

        BoxCollider<T, 3>::buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans, const Utils::Frame<T> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

using BoxCollider3f = BoxCollider3<float>;
using BoxCollider3d = BoxCollider3<double>;

} // namespace Geometry
} // namespace Vernon

#endif