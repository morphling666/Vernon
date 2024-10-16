#ifndef VERNON_SPHERE_COLLIDER_H
#define VERNON_SPHERE_COLLIDER_H

#include "collider.hpp"
#include "sphere.hpp"

namespace Vernon {
namespace Geometry {

/// \brief oriented bounding box
template <typename T, int DIM> class SphereCollider : public BoundTrait<T, DIM>, public Sphere<T, DIM> {
public:
    SphereCollider(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : BoundTrait<T, DIM>(), Sphere<T, DIM>(radius, std::move(center)) {
        buildBounds();
    }

    CollisionResult<T, DIM> collisionDetection(const SphereCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = 1e-8;

        Eigen::Vector<T, DIM> world_center1 = Sphere<T, DIM>::center();
        Eigen::Vector<T, DIM> world_center2 = collider.center();
        T radius1 = Sphere<T, DIM>::radius();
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
        result.distance = -ct.penetration;
        result.contact = std::move(ct);
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const BoxCollider<T, DIM> &collider) const;
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider<T, DIM> &collider) const;

    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v = Sphere<T, DIM>::_center - Sphere<T, DIM>::_radius * Eigen::Vector<T, DIM>::Ones();
        Eigen::Vector<T, DIM> max_v = Sphere<T, DIM>::_center + Sphere<T, DIM>::_radius * Eigen::Vector<T, DIM>::Ones();
        BoundTrait<T, DIM>::_bounds.template emplace<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        BoundTrait<T, DIM>::_bounds.template emplace<SphereBound<T, DIM>>(Sphere<T, DIM>::_radius,
                                                                          Sphere<T, DIM>::_center);
    }
};

/// \brief support 3d transform
template <typename T> class SphereCollider3 : public SphereCollider<T, 3>, public Utils::Transform3<T> {
public:
    SphereCollider3(T radius, Eigen::Vector3<T> center = Eigen::Vector3<T>::Zero())
        : SphereCollider<T, 3>(radius, std::move(center)), Utils::Transform3<T>() {
        Utils::Transform3<T>::_frame = Utils::Frame3<T>(SphereCollider<T, 3>::_center);
    }

protected:
    void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const Utils::Frame3<T> &ref_frame) override {
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        SphereCollider<T, 3>::_center += world_offset;
        SphereCollider<T, 3>::buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const Utils::Frame3<T> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector3<T> local_center = factor * ref_frame.mapFromWorldToLocalPosition(SphereCollider<T, 3>::_center);

        SphereCollider<T, 3>::_center = ref_frame.mapFromLocalToWorldPosition(local_center);
        SphereCollider<T, 3>::_radius *= factor;
        SphereCollider<T, 3>::buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const Utils::Frame3<T> &ref_frame) override {
        Eigen::Vector3<T> local_center =
            rotation * ref_frame.mapFromWorldToLocalPosition(SphereCollider<T, 3>::_center);

        SphereCollider<T, 3>::_center = ref_frame.mapFromLocalToWorldPosition(local_center);
        SphereCollider<T, 3>::buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans,
                                            const Utils::Frame3<T> &ref_frame) override {
        // no implement because maybe lead to no more sphere
    }
};

using SphereCollider3f = SphereCollider3<float>;
using SphereCollider3d = SphereCollider3<double>;

} // namespace Geometry
} // namespace Vernon

#endif