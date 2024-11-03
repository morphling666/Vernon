#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "bound.hpp"
#include "utils/transform.hpp"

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

template <typename T, int DIM, typename... ColliderTs>
class ColliderGroup : public Utils::Transform<T, DIM>, Utils::TypeContainer<ColliderTs...> {
    using base_t = Utils::TypeContainer<ColliderTs...>;

public:
    using ColliderId = typename base_t::ItemId;
    template <typename ColliderT, typename... Args> ColliderId addCollider(Args &&...args) {
        ColliderId id = base_t::template insert<ColliderT>(std::forward<Args>(args)...);
        _bounds.Union(getCollider<ColliderT>(id).bound());
        return id;
    }
    void removeCollider(ColliderId id) { base_t::erase(id); }
    template <typename ColliderT> ColliderT &getCollider(ColliderId id) { return base_t::template get<ColliderT>(id); }
    std::vector<CollisionResult3<T>> collisionDetection(const ColliderGroup &group) {
        std::vector<CollisionResult3<T>> results;
        for (auto &cld1 : *this) {
            std::visit(
                [&](auto &&arg1) {
                    for (auto &cld2 : group) {
                        std::visit([&](auto &&arg2) { results.emplace_back(arg1.collisionDetection(arg2)); }, cld2);
                    }
                },
                cld1);
        }
        return results;
    }

protected:
    Bounds<T, DIM> _bounds;
};

// TODO: CylinderCollider, ConvexhullCollider need to be added
template <typename T>
using Colliders3 = ColliderGroup<T, 3, BoxCollider<T, 3>, SphereCollider<T, 3>, CapsuleCollider<T, 3>>;

template <typename T>
using Colliders2 = ColliderGroup<T, 2, BoxCollider<T, 2>, SphereCollider<T, 2>, CapsuleCollider<T, 2>>;

using Colliders3f = Colliders3<float>;
using Colliders3d = Colliders3<double>;

using Colliders2f = Colliders2<float>;
using Colliders2d = Colliders2<double>;

} // namespace Geometry
} // namespace Vernon

#endif