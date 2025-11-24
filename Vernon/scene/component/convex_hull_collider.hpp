#ifndef VERNON_SCENE_CONVEX_HULL_COLLIDER_H
#define VERNON_SCENE_CONVEX_HULL_COLLIDER_H

#include "collider_component.h"
#include "geometry/common/convex_hull_collider.hpp"

using namespace vernon::geometry;

namespace vernon {

template <typename T, int DIM>
class ConvexHullColliderComponent : public ColliderComponent<T, DIM, ConvexHullCollider<T, DIM>> {
    using BaseComp = ColliderComponent<T, DIM, ConvexHullCollider<T, DIM>>;

public:
    using BaseComp::BaseComp;
    ConvexHullCollider<T, DIM> getTransformedCollider() const override {
        ConvexHullColliderComponent comp_copy = *this;
        comp_copy.setRestFrame(comp_copy.frame(), true);
        return *comp_copy.getCollider();
    }

protected:
    void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) override {
        auto cld = BaseComp::getCollider();
        // setTransform
    }
    // transform function
    void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();
    }
    void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                             const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();
        // scale should be same, if not, it will never be capsule
    }
    void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                              const utils::Frame<T, DIM> &ref_frame) override {
        auto cld = BaseComp::getCollider();
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                            const utils::Frame<T, DIM> &ref_frame) override {
        // no implement because maybe lead to no more capsule
    }
};

} // namespace vernon

#endif