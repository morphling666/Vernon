#ifndef VERNON_CYLINDER_COLLIDER_H
#define VERNON_CYLINDER_COLLIDER_H

#include "box_collider.hpp"
#include "cylinder.hpp"

#include <iostream>
#include <limits>
#include <unordered_map>

namespace vernon {
namespace geometry {

/// TODO: not functional ready
template <typename T> class CylinderCollider : public Cylinder<T>, public ShapeTrait3<T> {
public:
    CylinderCollider(T length, T radius) : Cylinder<T>(length, radius), ShapeTrait3<T>() {

        Eigen::Vector3<T> n = Cylinder<T>::direction().normalized();
        Eigen::Vector3<T> center = Cylinder<T>::center();
        // calculate n-d orient
        auto [t, b] = getTBFromN<T>(n);
        Eigen::Matrix3<T> orient;
        orient.col(0) = t.normalized();
        orient.col(1) = b.normalized();
        orient.col(2) = n;
        ShapeTrait3<T>::setRelativeFrame(std::move(center), std::move(orient));
        ShapeTrait3<T>::setRestFrame(ShapeTrait3<T>::frame());

        buildBounds();
    }
    CylinderCollider(Eigen::Vector3<T> start, Eigen::Vector3<T> end, T radius)
        : Cylinder<T>(std::move(start), std::move(end), radius), ShapeTrait3<T>() {

        Eigen::Vector3<T> n = Cylinder<T>::direction().normalized();
        Eigen::Vector3<T> center = Cylinder<T>::center();

        auto [t, b] = getTBFromN<T>(n);
        Eigen::Matrix3<T> orient;
        orient.col(0) = t.normalized();
        orient.col(1) = b.normalized();
        orient.col(2) = n;
        ShapeTrait3<T>::setRelativeFrame(std::move(center), std::move(orient));
        ShapeTrait3<T>::setRestFrame(ShapeTrait3<T>::frame());

        buildBounds();
    }
    CylinderCollider getTransformedCollider() const {
        CylinderCollider cylinder = *this;
        cylinder.setRestFrame(cylinder.frame(), true);
        return cylinder;
    }
    // TODO: implement collision detection
    CollisionResult3<T> collisionDetection(const CylinderCollider<T> &collider) const {
        CollisionResult3<T> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = utils::epsilon<T>();
        return result;
    }
    CollisionResult3<T> collisionDetection(const SphereCollider<T, 3> &collider) const {
        CollisionResult3<T> result;
        T penetration = std::numeric_limits<T>::max();
        T epislon = utils::epsilon<T>();
        return result;
    }
    CollisionResult3<T> collisionDetection(const BoxCollider<T, 3> &collider) const {
        CollisionResult3<T> result;
        return result;
    }

    void buildBounds() {
        // add aabb bound
        Eigen::Vector3<T> min_v;
        Eigen::Vector3<T> max_v;
        Eigen::Vector3<T> dir = Cylinder<T>::direction();
        for (int i = 0; i < 3; ++i) {
            Eigen::Vector3<T> axis = Eigen::Vector3<T>::Zero();
            axis(i) = 1;
            T dist = dir.dot(axis);
            if (dist > 0) {
                max_v(i) = (Cylinder<T>::startPoint() + axis * (dir.dot(axis) + Cylinder<T>::radius_))(i);
                min_v(i) = (Cylinder<T>::startPoint() - axis * Cylinder<T>::radius_)(i);
            } else {
                max_v(i) = (Cylinder<T>::startPoint() + axis * Cylinder<T>::radius_)(i);
                min_v(i) = (Cylinder<T>::startPoint() - axis * (-dist + Cylinder<T>::radius_))(i);
            }
        }
        ShapeTrait3<T>::bounds_.template emplace<AxisAlignedBound<T, 3>>(std::move(min_v), std::move(max_v));
        // add sphere bound
        Eigen::Vector3<T> center = Cylinder<T>::center();
        ShapeTrait3<T>::bounds_.template emplace<SphereBound<T, 3>>(Cylinder<T>::radius_, std::move(center));
    }

protected:
    void chasingFrame(const utils::Frame3<T> &from_frame, const utils::Frame3<T> &to_frame) override {
        Eigen::Matrix4<T> model = to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector4<T> start_homo(Eigen::Vector4<T>::Ones());
        start_homo.template segment<3>(0) = Cylinder<T>::startPoint();
        Eigen::Vector3<T> new_start = (model * start_homo).template head<3>();

        Eigen::Vector4<T> end_homo(Eigen::Vector4<T>::Ones());
        end_homo.template segment<3>(0) = Cylinder<T>::endPoint();
        Eigen::Vector3<T> new_end = (model * end_homo).template head<3>();

        Eigen::Vector4<T> radius_vec(Eigen::Vector4<T>::Zero());
        radius_vec(0) = Cylinder<T>::radius_;
        Eigen::Vector3<T> new_radius_vec = (model * radius_vec).template head<3>();

        // update new param
        Cylinder<T>::middle_line.vertex(0) = new_start;
        Cylinder<T>::middle_line.vertex(1) = new_end;
        Cylinder<T>::radius_ = new_radius_vec.norm();

        buildBounds();
    }
    void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const utils::Frame3<T> &ref_frame) override {
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        Cylinder<T>::startPoint() += world_offset;
        Cylinder<T>::endPoint() += world_offset;
        buildBounds();
    }
    void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const utils::Frame3<T> &ref_frame) override {
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector3<T> local_start = factor * ref_frame.mapFromWorldToLocalPosition(Cylinder<T>::startPoint());
        Eigen::Vector3<T> local_end = factor * ref_frame.mapFromWorldToLocalPosition(Cylinder<T>::endPoint());
        Cylinder<T>::startPoint() = ref_frame.mapFromLocalToWorldPosition(local_start);
        Cylinder<T>::endPoint() = ref_frame.mapFromLocalToWorldPosition(local_end);
        Cylinder<T>::radius_ *= factor;
        buildBounds();
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const utils::Frame3<T> &ref_frame) override {
        Eigen::Vector3<T> local_start = rotation * ref_frame.mapFromWorldToLocalPosition(Cylinder<T>::startPoint());
        Eigen::Vector3<T> local_end = rotation * ref_frame.mapFromWorldToLocalPosition(Cylinder<T>::endPoint());
        Cylinder<T>::startPoint() = ref_frame.mapFromLocalToWorldPosition(local_start);
        Cylinder<T>::endPoint() = ref_frame.mapFromLocalToWorldPosition(local_end);
        buildBounds();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans,
                                            const utils::Frame3<T> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

using CylinderColliderf = CylinderCollider<float>;
using CylinderColliderd = CylinderCollider<double>;

} // namespace geometry
} // namespace vernon

#endif