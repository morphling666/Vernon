#ifndef VERNON_SCENE_CAPSULE_COLLIDER_H
#define VERNON_SCENE_CAPSULE_COLLIDER_H

#include "box_collider.hpp"
#include "geometry/common/capsule_collider.hpp"

using namespace vernon::geometry;

namespace vernon {

template <typename T, int DIM>
class CapsuleColliderComponent : public ColliderComponent<T, DIM, CapsuleCollider<T, DIM>> {
    using BaseComp = ColliderComponent<T, DIM, CapsuleCollider<T, DIM>>;

public:
    using BaseComp::BaseComp;
    CapsuleCollider<T, DIM> getTransformedCollider() const override {
        CapsuleColliderComponent comp_copy = *this;
        comp_copy.setRestFrame(comp_copy.frame(), true);
        return *comp_copy.getCollider();
    }

protected:
    void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Matrix<T, DIM + 1, DIM + 1> model =
            to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
        Eigen::Vector<T, DIM + 1> start_homo(Eigen::Vector<T, DIM + 1>::Ones());
        start_homo.template segment<DIM>(0) = cld->startPoint();
        Eigen::Vector<T, DIM> new_start = (model * start_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> end_homo(Eigen::Vector<T, DIM + 1>::Ones());
        end_homo.template segment<DIM>(0) = cld->endPoint();
        Eigen::Vector<T, DIM> new_end = (model * end_homo).template head<DIM>();

        Eigen::Vector<T, DIM + 1> radius_vec(Eigen::Vector<T, DIM + 1>::Zero());
        radius_vec(0) = cld->radius();
        Eigen::Vector<T, DIM> new_radius_vec = (model * radius_vec).template head<DIM>();

        // update new param
        *cld = CapsuleCollider<T, DIM>(std::move(new_start), std::move(new_end), new_radius_vec.norm());
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        // update new param
        *cld = CapsuleCollider<T, DIM>(cld->startPoint() + world_offset, cld->endPoint() + world_offset, cld->radius());
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();
        // scale should be same, if not, it will never be capsule
        T factor = scale_factor.norm();
        Eigen::Vector<T, DIM> local_start = factor * ref_frame.mapFromWorldToLocalPosition(cld->startPoint());
        Eigen::Vector<T, DIM> local_end = factor * ref_frame.mapFromWorldToLocalPosition(cld->endPoint());

        Eigen::Vector<T, DIM> new_start = ref_frame.mapFromLocalToWorldPosition(local_start);
        Eigen::Vector<T, DIM> new_end = ref_frame.mapFromLocalToWorldPosition(local_end);

        // update new param
        *cld = CapsuleCollider<T, DIM>(std::move(new_start), std::move(new_end), cld->radius() * factor);
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> local_start = rotation * ref_frame.mapFromWorldToLocalPosition(cld->startPoint());
        Eigen::Vector<T, DIM> local_end = rotation * ref_frame.mapFromWorldToLocalPosition(cld->endPoint());
        Eigen::Vector<T, DIM> new_start = ref_frame.mapFromLocalToWorldPosition(local_start);
        Eigen::Vector<T, DIM> new_end = ref_frame.mapFromLocalToWorldPosition(local_end);

        // update new param
        *cld = CapsuleCollider<T, DIM>(std::move(new_start), std::move(new_end), cld->radius());
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

} // namespace vernon

#endif