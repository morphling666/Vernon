#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "geometry/primitive.h"

#include <memory>

namespace vernon {
namespace geometry {

template <typename T, int DIM> class BoxCollider;
template <typename T, int DIM> class SphereCollider;
template <typename T, int DIM> class CapsuleCollider;

template <typename T, int DIM> struct Contact {
    Eigen::Vector<T, DIM> contact_point;
    // the direction which A should move in near future
    Eigen::Vector<T, DIM> normal;
    T penetration = 0;
};

/// \brief results by A call collide B, if no contact, a and b is the nearest point
template <typename T, int DIM> struct CollisionResult {
    bool collision() const { return contact.has_value(); }
    Eigen::Vector<T, DIM> witness_a;
    Eigen::Vector<T, DIM> witness_b;
    T distance = std::numeric_limits<T>::max();
    std::optional<Contact<T, DIM>> contact = std::nullopt;
};

template <typename T> using CollisionResult3 = CollisionResult<T, 3>;
template <typename T> using CollisionResult2 = CollisionResult<T, 2>;

using CollisionResult3f = CollisionResult3<float>;
using CollisionResult3d = CollisionResult3<double>;
using CollisionResult2f = CollisionResult2<float>;
using CollisionResult2d = CollisionResult2<double>;

template <typename T, int DIM, bool IsConst> class ColliderRefBase {
    using ColliderPointer = std::conditional_t<
        IsConst, std::variant<BoxCollider<T, DIM> *, SphereCollider<T, DIM> *, CapsuleCollider<T, DIM> *>,
        std::variant<const BoxCollider<T, DIM> *, const SphereCollider<T, DIM> *, const CapsuleCollider<T, DIM> *>>;

public:
    ColliderRefBase() = default;
    ColliderRefBase(const ColliderPointer &collider) : collider_ref_(collider) {}
    ColliderRefBase(const ColliderRefBase<T, DIM, false> &non_const_ref) : collider_ref_(non_const_ref.collider_ref_) {}
    ColliderRefBase &operator=(const ColliderPointer &collider) {
        collider_ref_ = collider;
        return *this;
    }
    ColliderRefBase &operator=(const ColliderRefBase<T, DIM, false> &non_const_ref) {
        collider_ref_ = non_const_ref.collider_ref_;
        return *this;
    }
    CollisionResult<T, DIM> collisionDetection(const ColliderRefBase &cld_ref) const {
        return std::visit(
            [&](auto &&cld1) {
                auto transformed_cld1 = cld1->getTransformedCollider();
                return std::visit(
                    [&](auto &&cld2) { return transformed_cld1.collisionDetection(cld2->getTransformedCollider()); },
                    cld_ref.collider_ref_);
            },
            collider_ref_);
    }

private:
    ColliderPointer collider_ref_;
};

template <typename T, int DIM> using ColliderRef = ColliderRefBase<T, DIM, false>;
template <typename T, int DIM> using ColliderConstRef = ColliderRefBase<T, DIM, true>;

template <typename T, int DIM> struct ColliderPair {
    ColliderConstRef<T, DIM> collider_a;
    ColliderConstRef<T, DIM> collider_b;
};

template <typename T> using ColliderPair3 = ColliderPair<T, 3>;

using ColliderPair3f = ColliderPair3<float>;
using ColliderPair3d = ColliderPair3<double>;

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
                    auto transformed_collider = arg1->getTransformedCollider();
                    for (auto &cld2 : group.container_) {
                        std::visit(
                            [&](auto &&arg2) {
                                ColliderPair<T, DIM> cld_pair;
                                cld_pair.collider_a = arg1.get();
                                cld_pair.collider_b = arg2.get();
                                results.emplace_back(
                                    cld_pair, transformed_collider.collisionDetection(arg2->getTransformedCollider()));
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

} // namespace geometry
} // namespace vernon

#endif