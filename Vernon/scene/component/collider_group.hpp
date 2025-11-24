#ifndef VERNON_SCENE_COLLIDER_GROUP_H
#define VERNON_SCENE_COLLIDER_GROUP_H
#include "capsule_collider.hpp"
#include "convex_hull_collider.hpp"

namespace vernon {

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
using ColliderComponents3 = ColliderGroup<T, 3, BoxColliderComponent<T, 3>, SphereColliderComponent<T, 3>,
                                          CapsuleColliderComponent<T, 3>, ConvexHullColliderComponent<T, 3>>;

template <typename T>
using ColliderComponents2 = ColliderGroup<T, 2, BoxColliderComponent<T, 2>, SphereColliderComponent<T, 2>,
                                          CapsuleColliderComponent<T, 2>, ConvexHullColliderComponent<T, 2>>;

using ColliderComponents3f = ColliderComponents3<float>;
using ColliderComponents3d = ColliderComponents3<double>;

using ColliderComponents2f = ColliderComponents2<float>;
using ColliderComponents2d = ColliderComponents2<double>;
} // namespace vernon

#endif