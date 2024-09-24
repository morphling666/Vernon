#ifndef VERNON_SPHERE_COLLIDER_H
#define VERNON_SPHERE_COLLIDER_H

#include "collider.h"
#include "common.h"

namespace Vernon {
namespace Geometry {

/// \brief oriented bounding box
template <typename T, int DIM> class SphereCollider : public BoundTrait<T, DIM> {
public:
    SphereCollider(T radius, const Eigen::Vector<T, DIM> &center = Eigen::Vector<T, DIM>::Zero())
        : BoundTrait<T, DIM>(), _sphere{center, radius} {
        buildBounds();
    }
    /// \brief world center
    const Eigen::Vector<T, DIM> &center() const { return _sphere.center; }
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
    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v = _sphere.center - _sphere.radius * Eigen::Vector<T, DIM>::Ones();
        Eigen::Vector<T, DIM> max_v = _sphere.center + _sphere.radius * Eigen::Vector<T, DIM>::Ones();
        BoundTrait<T, DIM>::_bounds.template emplaceBound<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        BoundTrait<T, DIM>::_bounds.template emplaceBound<SphereBound<T, DIM>>(_sphere.radius, _sphere.center);
    }

protected:
    Sphere<T, DIM> _sphere;
};

/// \brief support 3d transform
template <typename T> class SphereCollider3 : public SphereCollider<T, 3>, public Utils::Transform<T> {
public:
    SphereCollider3(T radius, Eigen::Vector3<T> center = Eigen::Vector3<T>::Zero())
        : SphereCollider<T, 3>(radius, std::move(center)), Utils::Transform<T>() {
        Utils::Transform<T>::_frame = Utils::Frame<T>(SphereCollider<T, 3>::_sphere.center);
    }

protected:
    void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        SphereCollider<T, 3>::_sphere.center += world_offset;
        SphereCollider<T, 3>::buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const Utils::Frame<T> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector3<T> local_center =
            factor * ref_frame.mapFromWorldToLocalPosition(SphereCollider<T, 3>::_sphere.center);

        SphereCollider<T, 3>::_sphere.center = ref_frame.mapFromLocalToWorldPosition(local_center);
        SphereCollider<T, 3>::_sphere.radius *= factor;
        SphereCollider<T, 3>::buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const Utils::Frame<T> &ref_frame) override {
        Eigen::Vector3<T> local_center =
            rotation * ref_frame.mapFromWorldToLocalPosition(SphereCollider<T, 3>::_sphere.center);

        SphereCollider<T, 3>::_sphere.center = ref_frame.mapFromLocalToWorldPosition(local_center);
        SphereCollider<T, 3>::buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans, const Utils::Frame<T> &ref_frame) override {
        // no implement because maybe lead to no more sphere
    }
};

using SphereCollider3f = SphereCollider3<float>;
using SphereCollider3d = SphereCollider3<double>;

} // namespace Geometry
} // namespace Vernon

#endif