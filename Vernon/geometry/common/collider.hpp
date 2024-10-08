#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "bound.hpp"
#include "utils/transform.h"

#include <memory>

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class BoxCollider;
template <typename T, int DIM> class SphereCollider;
template <typename T, int DIM> class CapsuleCollider;

template <typename T> class BoxCollider3;
template <typename T> class SphereCollider3;
template <typename T> class CapsuleCollider3;
// template <typename T> class ConvexHullCollider3;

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

template <typename T, int DIM> class BoundTrait {
public:
    const Bounds<T, DIM> &bound() const { return _bounds; }
    Bounds<T, DIM> &bound() { return _bounds; }

protected:
    Bounds<T, DIM> _bounds;
};

template <typename T, int DIM, typename... ColliderTs> class ColliderGroup : public BoundTrait<T, DIM> {
public:
    ColliderGroup() : BoundTrait<T, DIM>() {}
    template <typename ColliderT> ColliderGroup(const std::shared_ptr<ColliderT> &collider) {
        colliders.emplace_back(collider);
        ptr_to_offset[collider.get()] = colliders.size() - 1;
    }

    template <typename ColliderT, typename... Args> ColliderT *addCollider(Args &&...args) {
        std::shared_ptr<ColliderT> cld = std::make_shared<ColliderT>(std::forward<Args>(args)...);
        colliders.emplace_back(cld);
        ptr_to_offset[cld.get()] = colliders.size() - 1;
        return cld.get();
    }
    template <typename ColliderT> void removeCollider(ColliderT *cld) {
        auto it = ptr_to_offset.find(cld);
        if (it != ptr_to_offset.end()) {
            size_t offset = it->second;
            ptr_to_offset.erase(it->first);
            if (offset != colliders.size() - 1) {
                // update ptr to new offset
                std::visit([offset, this](auto &&arg) { ptr_to_offset[arg.get()] = offset; }, colliders.back());
                std::swap(colliders[offset], colliders.back());
            }
            colliders.pop_back();
        }
    }
    std::vector<CollisionResult<T, DIM>> collisionDetection(const ColliderGroup &group) const {
        std::vector<CollisionResult<T, DIM>> results;
        for (auto &cld1 : colliders) {
            std::visit(
                [&](auto &&arg1) {
                    for (auto &cld2 : group.colliders) {
                        std::visit([&](auto &&arg2) { results.emplace_back(arg1->collisionDetection(*arg2)); }, cld2);
                    }
                },
                cld1);
        }
        return results;
    }

protected:
    std::vector<std::variant<std::shared_ptr<ColliderTs>...>> colliders;
    std::unordered_map<void *, size_t> ptr_to_offset;
};

template <typename T> using Colliders3 = ColliderGroup<T, 3, BoxCollider3<T>, SphereCollider3<T>, CapsuleCollider3<T>>;
// using Colliders = ColliderGroup<T, DIM, BoxCollider<T, DIM>, SphereCollider<T, DIM>, CapsuleCollider<T, DIM>,
//                                 ConvexHullCollider<T, DIM>>;
using Colliders3f = Colliders3<float>;
using Colliders3d = Colliders3<double>;

template <typename T> using CollisionResult3 = CollisionResult<T, 3>;
template <typename T> using CollisionResult2 = CollisionResult<T, 2>;

using CollisionResult3f = CollisionResult3<float>;
using CollisionResult3d = CollisionResult3<double>;
using CollisionResult2f = CollisionResult2<float>;
using CollisionResult2d = CollisionResult2<double>;

} // namespace Geometry
} // namespace Vernon

#endif