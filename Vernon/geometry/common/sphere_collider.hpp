#ifndef VERNON_SPHERE_COLLIDER_H
#define VERNON_SPHERE_COLLIDER_H

#include "collider.hpp"
#include "sphere.hpp"

namespace vernon {
namespace geometry {

/// \brief oriented bounding box
template <typename T, int DIM> class SphereCollider : public Sphere<T, DIM>, public ShapeTrait<T, DIM> {
public:
    SphereCollider(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : Sphere<T, DIM>(radius, std::move(center)), ShapeTrait<T, DIM>() {
        // ShapeTrait<T, DIM>::frame_ = utils::Frame<T, DIM>(Sphere<T, DIM>::center_);
        // // setup frame which is align to box center and orient
        // ShapeTrait<T, DIM>::setRelativeFrame(Sphere<T, DIM>::center_, Eigen::Matrix<T, DIM, DIM>::Identity());
        // ShapeTrait<T, DIM>::rest_frame_ = ShapeTrait<T, DIM>::frame_;
        buildBounds();
    }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = utils::epsilon<T>();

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
    CollisionResult<T, DIM> collisionDetection(const ConvexHullCollider<T, DIM> &collider) const;
    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v =
            Sphere<T, DIM>::center_ - Eigen::Vector<T, DIM>::Constant(Sphere<T, DIM>::radius_);
        Eigen::Vector<T, DIM> max_v =
            Sphere<T, DIM>::center_ + Eigen::Vector<T, DIM>::Constant(Sphere<T, DIM>::radius_);
        ShapeTrait<T, DIM>::bounds_.template emplace<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        ShapeTrait<T, DIM>::bounds_.template emplace<SphereBound<T, DIM>>(Sphere<T, DIM>::radius_,
                                                                          Sphere<T, DIM>::center_);
    }
};

template <typename T> using SphereCollider3 = SphereCollider<T, 3>;

using SphereCollider3f = SphereCollider3<float>;
using SphereCollider3d = SphereCollider3<double>;

} // namespace geometry
} // namespace vernon

#endif