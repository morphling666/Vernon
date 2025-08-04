#ifndef VERNON_SCENE_BOX_COLLIDER_H
#define VERNON_SCENE_BOX_COLLIDER_H

#include "geometry/common/box_collider.hpp"
#include "sphere_collider.hpp"

using namespace vernon::geometry;

namespace vernon {

template <typename T, int DIM> class BoxColliderComponent : public ColliderComponent<T, DIM, BoxCollider<T, DIM>> {
    using BaseComp = ColliderComponent<T, DIM, BoxCollider<T, DIM>>;

public:
    using BaseComp::BaseComp;
    BoxCollider<T, DIM> getTransformedCollider() const override {
        BoxColliderComponent comp_copy = *this;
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

        Eigen::Matrix<T, DIM, DIM> new_axis;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM + 1> axis_homo(Eigen::Vector<T, DIM + 1>::Zero());
            axis_homo.template segment<DIM>(0) = cld->orient(i) * cld->size()(i);
            new_axis.col(i) = (model * axis_homo).template head<DIM>();
        }

        Eigen::Vector<T, DIM> new_size(Eigen::Vector<T, DIM>::Zero());
        Eigen::Matrix<T, DIM, DIM> new_orient;
        for (int i = 0; i < DIM; ++i) {
            new_size(i) = new_axis.col(i).norm();
            new_orient.col(i) = new_axis.col(i) / new_size(i);
        }
        // update data
        *cld = BoxCollider<T, DIM>(std::move(new_size), std::move(new_center), std::move(new_orient));
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);

        Eigen::Vector<T, DIM> new_center = cld->center() + world_offset;
        // update data
        *cld = BoxCollider<T, DIM>(cld->size(), std::move(new_center), cld->orient());
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> local_center =
            ref_frame.mapFromWorldToLocalPosition(cld->center()).cwiseProduct(scale_factor);

        Eigen::Vector<T, DIM> new_center = ref_frame.mapFromLocalToWorldPosition(local_center);
        Eigen::Vector<T, DIM> new_size = cld->size().cwiseProduct(scale_factor);
        // update data
        *cld = BoxCollider<T, DIM>(std::move(new_size), std::move(new_center), cld->orient());
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();

        Eigen::Vector<T, DIM> local_center = rotation * ref_frame.mapFromWorldToLocalPosition(cld->center());

        Eigen::Vector<T, DIM> new_center = ref_frame.mapFromLocalToWorldPosition(local_center);

        // update world orient
        Eigen::Matrix<T, DIM, DIM> world_axis;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> local_orient = rotation * ref_frame.mapFromWorldToLocalVector(cld->orient(i));
            world_axis.col(i) = ref_frame.mapFromLocalToWorldVector(local_orient);
        }
        Eigen::Matrix<T, DIM, DIM> new_orient = utils::GramSchmidtProcess<T, DIM>(world_axis);
        // update data
        *cld = BoxCollider<T, DIM>(cld->size(), std::move(new_center), std::move(new_orient));
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

// template <typename T, int DIM>
// CollisionResult<T, DIM>
// SphereColliderComponent<T, DIM>::collisionDetection(const BoxColliderComponent<T, DIM> &collider) const {
//     return getTransformedCollider().collisionDetection(collider.getTransformedCollider());
// }

} // namespace vernon
#endif