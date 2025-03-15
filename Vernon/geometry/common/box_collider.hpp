#ifndef VERNON_BOX_COLLIDER_H
#define VERNON_BOX_COLLIDER_H

#include "box.hpp"
#include "sphere_collider.hpp"

namespace vernon {
namespace geometry {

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
template <typename T, int DIM> class BoxCollider : public Box<T, DIM>, public ShapeTrait<T, DIM> {
public:
    BoxCollider(Eigen::Vector<T, DIM> size, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero(),
                Eigen::Matrix<T, DIM, DIM> orient = Eigen::Matrix<T, DIM, DIM>::Identity())
        : Box<T, DIM>(std::move(size), std::move(center), std::move(orient)), ShapeTrait<T, DIM>() {
        // setup frame which is align to box center and orient
        ShapeTrait<T, DIM>::setRelativeFrame(Box<T, DIM>::center_, Box<T, DIM>::orient_);
        ShapeTrait<T, DIM>::rest_frame_ = ShapeTrait<T, DIM>::frame_;
        // build aabb and sbb
        buildBounds();
    }
    BoxCollider getTransformedCollider() const {
        BoxCollider box = *this;
        box.setRestFrame(box.frame(), true);
        return box;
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
            // std::cout << "pen=" << penetration << ",normal=" << contact_normal << std::endl;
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

        T radius = collider.radius();
        T penetration = std::numeric_limits<T>::max();
        T epislon = utils::epsilon<T>();
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T dist = dir.norm();
        if (dist > radius) {
            // no collision
            result.witness_a = closest;
            result.witness_b = collider.center() + radius * dir_norm;
            result.distance = dist - radius;
        } else {
            Contact<T, DIM> ct;
            ct.penetration = radius - dist;
            if (dir.isZero(epislon)) {
                // sphere center is in(on) box
                dir_norm.setZero();
                dir_norm(0) = 1;
                ClosestPoint<T, DIM> cp = Box<T, DIM>::closestPointOnSurface(collider.center());
                closest = cp.point;
                dir_norm = -cp.direction;
                ct.penetration = radius + (closest - collider.center()).norm();
            }
            result.witness_a = closest;
            result.witness_b = collider.center() + radius * dir_norm;

            ct.normal = dir_norm;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;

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
            Eigen::Vector<T, DIM> p = Box<T, DIM>::center_;
            for (int j = 0; j < DIM; ++j) {
                if (i & (1 << j)) {
                    // if 1 bit, orient + direction
                    p += Box<T, DIM>::orient(j) * Box<T, DIM>::size_(j);
                } else {
                    // if 0 bit, orient - direction
                    p -= Box<T, DIM>::orient(j) * Box<T, DIM>::size_(j);
                }
                aabb.Union(p);
            }
        }
        ShapeTrait<T, DIM>::bounds_.template emplace<AxisAlignedBound<T, DIM>>(std::move(aabb));
        // add sphere bound
        ShapeTrait<T, DIM>::bounds_.template emplace<SphereBound<T, DIM>>(Box<T, DIM>::size_.norm() / 2,
                                                                          Box<T, DIM>::center_);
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
        // std::cout << "test axis=" << axis << std::endl;
        T epislon = utils::epsilon<T>();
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
        // std::cout << "proj1=" << projection1 << ",proj2=" << projection2 << ",dist=" << distance << std::endl;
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
            contact_normal = -normal;
            result.witness_a = obb1.center() + normal * projection1;
            result.witness_b = obb2.center() - normal * projection2;
        }
        return true;
    }
    void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) override {
        Eigen::Matrix<T, DIM + 1, DIM + 1> model =
            to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector<T, DIM + 1> center_homo(Eigen::Vector<T, DIM + 1>::Ones());
        center_homo.template segment<DIM>(0) = Box<T, DIM>::center_;
        Eigen::Vector<T, DIM> new_center = (model * center_homo).template head<DIM>();

        Eigen::Matrix<T, DIM, DIM> new_axis;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM + 1> axis_homo(Eigen::Vector<T, DIM + 1>::Zero());
            axis_homo.template segment<DIM>(0) = Box<T, DIM>::orient_.col(i) * Box<T, DIM>::size_(i);
            new_axis.col(i) = (model * axis_homo).template head<DIM>();
        }
        Box<T, DIM>::center_ = new_center;
        for (int i = 0; i < DIM; ++i) {
            Box<T, DIM>::size_(i) = new_axis.col(i).norm();
            Box<T, DIM>::orient_.col(i) = new_axis.col(i) / Box<T, DIM>::size_(i);
        }
        buildBounds();
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        Box<T, DIM>::center_ += world_offset;
        buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> local_center =
            ref_frame.mapFromWorldToLocalPosition(Box<T, DIM>::center_).cwiseProduct(scale_factor);

        Box<T, DIM>::center_ = ref_frame.mapFromLocalToWorldPosition(local_center);
        Box<T, DIM>::size_ = Box<T, DIM>::size_.cwiseProduct(scale_factor);
        buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> local_center = rotation * ref_frame.mapFromWorldToLocalPosition(Box<T, DIM>::center_);

        Box<T, DIM>::center_ = ref_frame.mapFromLocalToWorldPosition(local_center);

        // update world orient
        Eigen::Matrix<T, DIM, DIM> world_axis;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> local_orient = rotation * ref_frame.mapFromWorldToLocalVector(Box<T, DIM>::orient(i));
            world_axis.col(i) = ref_frame.mapFromLocalToWorldVector(local_orient);
        }
        Box<T, DIM>::orient_ = utils::GramSchmidtProcess<T, DIM>(world_axis);

        buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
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

template <typename T> using BoxCollider3 = BoxCollider<T, 3>;

using BoxCollider3f = BoxCollider3<float>;
using BoxCollider3d = BoxCollider3<double>;

} // namespace geometry
} // namespace vernon

#endif