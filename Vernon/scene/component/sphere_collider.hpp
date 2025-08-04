#ifndef VERNON_SCENE_SPHERE_COLLIDER_H
#define VERNON_SCENE_SPHERE_COLLIDER_H
#include "collider_component.h"
#include "geometry/common/sphere_collider.hpp"

using namespace vernon::geometry;
namespace vernon {

template <typename T, int DIM>
class SphereColliderComponent : public ColliderComponent<T, DIM, SphereCollider<T, DIM>> {
    using BaseComp = ColliderComponent<T, DIM, SphereCollider<T, DIM>>;

public:
    using BaseComp::BaseComp;
    SphereCollider<T, DIM> getTransformedCollider() const override {
        SphereColliderComponent comp_copy = *this;
        comp_copy.setRestFrame(comp_copy.frame(), true);
        return *comp_copy.getCollider();
    }

protected:
    void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Matrix<T, DIM + 1, DIM + 1> model =
            to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector<T, DIM + 1> center_homo(Eigen::Vector<T, DIM + 1>::Ones());
        center_homo.template segment<DIM>(0) = cld->center();
        Eigen::Vector<T, DIM> new_center = (model * center_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> radius_vec(Eigen::Vector<T, DIM + 1>::Zero());
        radius_vec(0) = cld->radius();
        Eigen::Vector<T, DIM> new_radius_vec = (model * radius_vec).template head<DIM>();

        // update new param
        *cld = SphereCollider<T, DIM>(new_radius_vec.norm(), std::move(new_center));
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);

        Eigen::Vector<T, DIM> new_center = cld->center() + world_offset;
        // update new param
        *cld = SphereCollider<T, DIM>(cld->radius(), std::move(new_center));
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();
        // scale should be same, if not, it will never be sphere
        T factor = scale_factor.norm();
        Eigen::Vector<T, DIM> local_center = factor * ref_frame.mapFromWorldToLocalPosition(cld->center());

        // update new param
        *cld = SphereCollider<T, DIM>(cld->radius() * factor, ref_frame.mapFromLocalToWorldPosition(local_center));
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> local_center = rotation * ref_frame.mapFromWorldToLocalPosition(cld->center());

        // update new param
        *cld = SphereCollider<T, DIM>(cld->radius(), ref_frame.mapFromLocalToWorldPosition(local_center));
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

} // namespace vernon

#endif
