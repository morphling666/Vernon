#ifndef VERNON_CAPSULE_COLLIDER_H
#define VERNON_CAPSULE_COLLIDER_H

#include "box_collider.hpp"
#include "capsule.hpp"

#include <iostream>
#include <limits>
#include <unordered_map>

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class CapsuleCollider : public Capsule<T, DIM>, public ShapeTrait<T, DIM> {
public:
    CapsuleCollider(T length, T radius) : Capsule<T, DIM>(length, radius), ShapeTrait<T, DIM>() {

        Eigen::Vector<T, DIM> normal = Capsule<T, 3>::direction().normalized();
        Eigen::Vector<T, DIM> center = Capsule<T, 3>::center();
        // calculate n-d orient
        auto orth_axis = getOrthogonalVectors(normal);
        Eigen::Matrix<T, DIM, DIM> orient;
        for (int i = 0; i < DIM; ++i) {
            if (i == DIM - 1) {
                orient.col(i) = normal;
            } else {
                orient.col(i) = orth_axis[i];
            }
        }
        // setup frame which is align to box center and orient
        ShapeTrait<T, DIM>::setRelativeFrame(std::move(center), std::move(orient));
        ShapeTrait<T, DIM>::rest_frame = ShapeTrait<T, DIM>::_frame;

        buildBounds();
    }
    CapsuleCollider(Eigen::Vector<T, DIM> start, Eigen::Vector<T, DIM> end, T radius)
        : Capsule<T, DIM>(std::move(start), std::move(end), radius), ShapeTrait<T, DIM>() {

        Eigen::Vector<T, DIM> normal = Capsule<T, 3>::direction().normalized();
        Eigen::Vector<T, DIM> center = Capsule<T, 3>::center();
        // calculate n-d orient
        auto orth_axis = getOrthogonalVectors(normal);
        Eigen::Matrix<T, DIM, DIM> orient;
        for (int i = 0; i < DIM; ++i) {
            if (i == DIM - 1) {
                orient.col(i) = normal;
            } else {
                orient.col(i) = orth_axis[i];
            }
        }
        // setup frame which is align to box center and orient
        ShapeTrait<T, DIM>::setRelativeFrame(std::move(center), std::move(orient));
        ShapeTrait<T, DIM>::rest_frame = ShapeTrait<T, DIM>::_frame;

        buildBounds();
    }
    CapsuleCollider getTransformedCollider() const {
        CapsuleCollider capsule = *this;
        capsule.setRestFrame(capsule.frame(), true);
        return capsule;
    }
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider &collider) const {
        CollisionResult<T, DIM> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = Utils::epsilon<T>();

        const LineSegment<T, DIM> &line1 = Capsule<T, DIM>::middle_line;
        const LineSegment<T, DIM> &line2 = collider.middleLine();
        // return closest1, closest2
        LineSegment<T, DIM> ps = line1.closestPointsBetweenSegments(line2);

        const Eigen::Vector<T, DIM> &closest1 = ps.vertex(0);
        const Eigen::Vector<T, DIM> &closest2 = ps.vertex(1);
        // Calculate the vector between closest points and distance
        Eigen::Vector<T, DIM> diff = closest2 - closest1;
        // std::cout<<"c1="<<closest1<<",c2="<<closest2<<std::endl;
        T radius1 = Capsule<T, DIM>::_radius;
        T radius2 = collider.radius();
        T distance = diff.norm();
        Eigen::Vector<T, DIM> diff_norm = diff.normalized();
        // Check if there is a collision
        T total_radius = Capsule<T, DIM>::_radius + collider.radius();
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
            ct.normal = -diff_norm;
            ct.contact_point = (closest1 + closest2) / 2;
            result.distance = -ct.penetration;
            result.contact = std::move(ct);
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
        T epislon = Utils::epsilon<T>();

        const LineSegment<T, DIM> &line1 = Capsule<T, DIM>::middleLine();
        // return closest1, closest2
        Eigen::Vector<T, DIM> closest1 = line1.closestPointOnSegment(collider.center());
        Eigen::Vector<T, DIM> closest2 = collider.center();
        // Calculate the vector between closest points and distance
        Eigen::Vector<T, DIM> diff = closest2 - closest1;
        // std::cout<<"c1="<<closest1<<",c2="<<closest2<<std::endl;
        T radius1 = Capsule<T, DIM>::_radius;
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
            ct.normal = -diff_norm;
            ct.contact_point = (closest1 + closest2) / 2;
            result.distance = -ct.penetration;
            result.contact = std::move(ct);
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
        std::cout << "a name=" << ShapeTrait<T, DIM>::name() << ",b name=" << collider.name() << std::endl;
        CollisionResult<T, DIM> result;
        const LineSegment<T, DIM> &line = Capsule<T, DIM>::middleLine();
        Eigen::Vector<T, DIM> segment_point = line.closestPointOnSegment(collider.center());
        Eigen::Vector<T, DIM> obb_point = collider.closestPointInVolume(segment_point).point;

        Eigen::Vector<T, DIM> dir = obb_point - segment_point;
        T radius = Capsule<T, DIM>::_radius;
        T penetration = std::numeric_limits<T>::max();
        T epislon = Utils::epsilon<T>();
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T dist = dir.norm();
        if (dist > radius) {
            // no collision
            result.witness_a = segment_point + radius * dir_norm;
            result.witness_b = obb_point;
            result.distance = dist - radius;
        } else {
            Contact<T, DIM> ct;
            ct.penetration = std::abs(radius - dist);
            if (dir.isZero(epislon)) {
                // closest point is in box bound
                ClosestPoint<T, DIM> cp = collider.closestPointOnSurface(segment_point);
                obb_point = cp.point;
                dir_norm = -cp.direction;
                ct.penetration = radius + (cp.point - segment_point).norm();
                std::cout << "capsule-box 1=" << -dir_norm << std::endl;
            }
            std::cout << "capsule-box 2=" << -dir_norm << std::endl;
            result.witness_a = segment_point + radius * dir_norm;
            result.witness_b = obb_point;

            ct.normal = -dir_norm;
            ct.contact_point = (result.witness_a + result.witness_b) / 2;
            result.distance = -ct.penetration;
            result.contact = std::move(ct);
        }
        return result;
    }

    void buildBounds() {
        // add aabb bound
        Eigen::Vector<T, DIM> min_v;
        Eigen::Vector<T, DIM> max_v;
        Eigen::Vector<T, DIM> dir = Capsule<T, DIM>::direction();
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> axis = Eigen::Vector<T, DIM>::Zero();
            axis(i) = 1;
            T dist = dir.dot(axis);
            if (dist > 0) {
                max_v(i) = (Capsule<T, DIM>::startPoint() + axis * (dir.dot(axis) + Capsule<T, DIM>::_radius))(i);
                min_v(i) = (Capsule<T, DIM>::startPoint() - axis * Capsule<T, DIM>::_radius)(i);
            } else {
                max_v(i) = (Capsule<T, DIM>::startPoint() + axis * Capsule<T, DIM>::_radius)(i);
                min_v(i) = (Capsule<T, DIM>::startPoint() - axis * (-dist + Capsule<T, DIM>::_radius))(i);
            }
        }
        ShapeTrait<T, DIM>::_bounds.template emplace<AxisAlignedBound<T, DIM>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        Eigen::Vector<T, DIM> center = Capsule<T, DIM>::center();
        ShapeTrait<T, DIM>::_bounds.template emplace<SphereBound<T, DIM>>(Capsule<T, DIM>::_radius, std::move(center));
    }

protected:
    void chasingFrame(const Utils::Frame<T, DIM> &from_frame, const Utils::Frame<T, DIM> &to_frame) override {
        Eigen::Matrix<T, DIM + 1, DIM + 1> model =
            to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector<T, DIM + 1> start_homo(Eigen::Vector<T, DIM + 1>::Ones());
        start_homo.template segment<DIM>(0) = Capsule<T, DIM>::startPoint();
        Eigen::Vector<T, DIM> new_start = (model * start_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> end_homo(Eigen::Vector<T, DIM + 1>::Ones());
        end_homo.template segment<DIM>(0) = Capsule<T, DIM>::endPoint();
        Eigen::Vector<T, DIM> new_end = (model * end_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> radius_vec(Eigen::Vector<T, DIM + 1>::Zero());
        radius_vec(0) = Capsule<T, DIM>::_radius;
        Eigen::Vector<T, DIM> new_radius_vec = (model * radius_vec).template head<DIM>();

        // update new param
        Capsule<T, DIM>::middle_line.vertex(0) = new_start;
        Capsule<T, DIM>::middle_line.vertex(1) = new_end;
        Capsule<T, DIM>::_radius = new_radius_vec.norm();

        buildBounds();
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const Utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        Capsule<T, DIM>::startPoint() += world_offset;
        Capsule<T, DIM>::endPoint() += world_offset;
        buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const Utils::Frame<T, DIM> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector<T, DIM> local_start =
            factor * ref_frame.mapFromWorldToLocalPosition(Capsule<T, DIM>::startPoint());
        Eigen::Vector<T, DIM> local_end = factor * ref_frame.mapFromWorldToLocalPosition(Capsule<T, DIM>::endPoint());
        Capsule<T, DIM>::startPoint() = ref_frame.mapFromLocalToWorldPosition(local_start);
        Capsule<T, DIM>::endPoint() = ref_frame.mapFromLocalToWorldPosition(local_end);
        Capsule<T, DIM>::_radius *= factor;
        buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const Utils::Frame<T, DIM> &ref_frame) override {
        Eigen::Vector<T, DIM> local_start =
            rotation * ref_frame.mapFromWorldToLocalPosition(Capsule<T, DIM>::startPoint());
        Eigen::Vector<T, DIM> local_end = rotation * ref_frame.mapFromWorldToLocalPosition(Capsule<T, DIM>::endPoint());
        Capsule<T, DIM>::startPoint() = ref_frame.mapFromLocalToWorldPosition(local_start);
        Capsule<T, DIM>::endPoint() = ref_frame.mapFromLocalToWorldPosition(local_end);
        buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const Utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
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

using CapsuleCollider3f = CapsuleCollider3<float>;
using CapsuleCollider3d = CapsuleCollider3<double>;

} // namespace Geometry
} // namespace Vernon

#endif