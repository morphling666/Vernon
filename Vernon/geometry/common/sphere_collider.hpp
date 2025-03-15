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
        ShapeTrait<T, DIM>::frame_ = utils::Frame<T, DIM>(Sphere<T, DIM>::center_);
        // setup frame which is align to box center and orient
        ShapeTrait<T, DIM>::setRelativeFrame(Sphere<T, DIM>::center_, Eigen::Matrix<T, DIM, DIM>::Identity());
        ShapeTrait<T, DIM>::rest_frame_ = ShapeTrait<T, DIM>::frame_;
        buildBounds();
    }
    SphereCollider getTransformedCollider() const {
        SphereCollider sphere = *this;
        sphere.setRestFrame(sphere.frame(), true);
        return sphere;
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

    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v = Sphere<T, DIM>::center_ - Sphere<T, DIM>::radius_ * Eigen::Vector<T, DIM>::Ones();
        Eigen::Vector<T, DIM> max_v = Sphere<T, DIM>::center_ + Sphere<T, DIM>::radius_ * Eigen::Vector<T, DIM>::Ones();
        ShapeTrait<T, DIM>::bounds_.template emplace<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        ShapeTrait<T, DIM>::bounds_.template emplace<SphereBound<T, DIM>>(Sphere<T, DIM>::radius_,
                                                                          Sphere<T, DIM>::center_);
    }

protected:
    void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) override {
        Eigen::Matrix<T, DIM + 1, DIM + 1> model =
            to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector<T, DIM + 1> center_homo(Eigen::Vector<T, DIM + 1>::Ones());
        center_homo.template segment<DIM>(0) = Sphere<T, DIM>::center_;
        Eigen::Vector<T, DIM> new_center = (model * center_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> radius_vec(Eigen::Vector<T, DIM + 1>::Zero());
        radius_vec(0) = Sphere<T, DIM>::radius_;
        Eigen::Vector<T, DIM> new_radius_vec = (model * radius_vec).template head<DIM>();

        // update new param
        Sphere<T, DIM>::center_ = new_center;
        Sphere<T, DIM>::radius_ = new_radius_vec.norm();

        buildBounds();
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        Sphere<T, DIM>::center_ += world_offset;
        buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector<T, DIM> local_center = factor * ref_frame.mapFromWorldToLocalPosition(Sphere<T, DIM>::center_);

        Sphere<T, DIM>::center_ = ref_frame.mapFromLocalToWorldPosition(local_center);
        Sphere<T, DIM>::radius_ *= factor;
        buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> local_center = rotation * ref_frame.mapFromWorldToLocalPosition(Sphere<T, DIM>::center_);

        Sphere<T, DIM>::center_ = ref_frame.mapFromLocalToWorldPosition(local_center);
        buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

template <typename T> using SphereCollider3 = SphereCollider<T, 3>;

using SphereCollider3f = SphereCollider3<float>;
using SphereCollider3d = SphereCollider3<double>;

} // namespace geometry
} // namespace vernon

#endif