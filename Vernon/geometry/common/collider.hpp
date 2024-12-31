#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "geometry/primitive.h"

#include <memory>

namespace Vernon {
namespace Geometry {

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

template <typename T, int DIM, typename... ColliderTs> class ColliderGroup {

public:
    template <typename ColliderT, typename... Args> ColliderT *addCollider(Args &&...args) {
        static_assert(is_any_same_v<ColliderT, ColliderTs...>, "collider type should in types");
        auto id = _container.template insert<std::unique_ptr<ColliderT>>(
            std::make_unique<ColliderT>(std::forward<Args>(args)...));
        ColliderT *cld = _container.template get<std::unique_ptr<ColliderT>>(id).get();
        ptr_to_id[cld] = id;
        return cld;
    }
    template <typename ColliderT> void removeCollider(ColliderT *cld) {
        static_assert(is_any_same_v<ColliderT, ColliderTs...>, "collider type should in types");
        auto it = ptr_to_id.find(cld);
        if (it != ptr_to_id.end()) {
            _container.erase(it->second);
            /// TODO: update bounds here
        }
    }

    std::vector<CollisionResult<T, DIM>> collisionDetection(const ColliderGroup &group) const {
        std::vector<CollisionResult<T, DIM>> results;
        // clang format off
        for (auto &cld1 : _container) {
            std::visit(
                [&](auto &&arg1) {
                    auto transformed_collider = arg1->getTransformedCollider();
                    for (auto &cld2 : group._container) {
                        std::visit(
                            [&](auto &&arg2) {
                                results.emplace_back(
                                    transformed_collider.collisionDetection(arg2->getTransformedCollider()));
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
        for (auto &cld : _container) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, cld);
        }
    }
    size_t size() const { return _container.size(); }
    bool empty() const { return !_container.size(); }

protected:
    std::unordered_map<void *, int> ptr_to_id;
    Utils::TypeContainer<std::unique_ptr<ColliderTs>...> _container;
};

} // namespace Geometry
} // namespace Vernon

#endif