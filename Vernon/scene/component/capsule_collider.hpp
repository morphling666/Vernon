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

// template <typename T, int DIM>
// CollisionResult<T, DIM>
// SphereColliderComponent<T, DIM>::collisionDetection(const CapsuleColliderComponent<T, DIM> &collider) const {
//     return getTransformedCollider().collisionDetection(collider.getTransformedCollider());
// }

// template <typename T, int DIM>
// CollisionResult<T, DIM>
// BoxColliderComponent<T, DIM>::collisionDetection(const CapsuleColliderComponent<T, DIM> &collider) const {
//     return getTransformedCollider().collisionDetection(collider.getTransformedCollider());
// }

template <typename T, int DIM, typename... ColliderTs> class ColliderGroup {

public:
    template <typename ColliderT, typename... Args> ColliderT *addCollider(Args &&...args) {
        static_assert(is_any_same_v<ColliderT, ColliderTs...>, "collider type should in types");
        auto id = container_.template insert<std::unique_ptr<ColliderT>>(
            std::make_unique<ColliderT>(std::forward<Args>(args)...));
        ColliderT *cld = container_.template get<std::unique_ptr<ColliderT>>(id).get();
        ptr_to_id_[cld] = id;
        return cld;
    }
    template <typename ColliderT> void removeCollider(ColliderT *cld) {
        static_assert(is_any_same_v<ColliderT, ColliderTs...>, "collider type should in types");
        auto it = ptr_to_id_.find(cld);
        if (it != ptr_to_id_.end()) {
            container_.erase(it->second);
            /// TODO: update bounds here
        }
    }

    std::vector<std::pair<ColliderPair<T, DIM>, CollisionResult<T, DIM>>>
    collisionDetection(const ColliderGroup &group) const {
        std::vector<std::pair<ColliderPair<T, DIM>, CollisionResult<T, DIM>>> results;
        // clang format off
        for (auto &cld1 : container_) {
            std::visit(
                [&](auto &&arg1) {
                    for (auto &cld2 : group.container_) {
                        std::visit(
                            [&](auto &&arg2) {
                                ColliderPair<T, DIM> cld_pair;
                                cld_pair.collider_a = arg1.get();
                                cld_pair.collider_b = arg2.get();
                                results.emplace_back(cld_pair, arg1->collisionDetection(*arg2));
                            },
                            cld2);
                    }
                },
                cld1);
        }
        // clang format on
        return results;
    }
    template <typename Func> void visit(Func &&func) {
        for (auto &cld : container_) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, cld);
        }
    }
    size_t size() const { return container_.size(); }
    bool empty() const { return !container_.size(); }

private:
    std::unordered_map<void *, int> ptr_to_id_;
    utils::TypeContainer<std::unique_ptr<ColliderTs>...> container_;
};

template <typename T>
using ColliderComponents3 =
    ColliderGroup<T, 3, BoxColliderComponent<T, 3>, SphereColliderComponent<T, 3>, CapsuleColliderComponent<T, 3>>;

template <typename T>
using ColliderComponents2 =
    ColliderGroup<T, 2, BoxColliderComponent<T, 2>, SphereColliderComponent<T, 2>, CapsuleColliderComponent<T, 2>>;

using ColliderComponents3f = ColliderComponents3<float>;
using ColliderComponents3d = ColliderComponents3<double>;

using ColliderComponents2f = ColliderComponents2<float>;
using ColliderComponents2d = ColliderComponents2<double>;

} // namespace vernon

#endif