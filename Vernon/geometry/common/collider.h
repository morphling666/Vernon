#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "bound.h"
#include "utils/transform.h"

#include <memory>

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class BoxCollider;
template <typename T, int DIM> class SphereCollider;
template <typename T, int DIM> class CapsuleCollider;
template <typename T, int DIM> class ConvexHullCollider;

template <typename T, int DIM, typename... ColliderTs> class ColliderGroup : public Utils::Transform<T> {
public:
    template <typename ColliderT, typename... Args> ColliderT *appendCollider(Args &&...args) {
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

protected:
    Bounds<T, DIM> _bounds;
    std::vector<std::variant<std::shared_ptr<ColliderTs>>...> colliders;
    std::unordered_map<void *, size_t> ptr_to_offset;
};

template <typename T, int DIM> struct Contact {
    Eigen::Vector<T, DIM> contact_point;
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

template <typename T, int DIM>
using Colliders = ColliderGroup<T, DIM, BoxCollider<T, DIM>, SphereCollider<T, DIM>, CapsuleCollider<T, DIM>,
                                ConvexHullCollider<T, DIM>>;
template <typename T> using Colliders3 = Colliders<T, 3>;
template <typename T> using Colliders2 = Colliders<T, 2>;

template <typename T> using CollisionResult3 = CollisionResult<T, 3>;
template <typename T> using CollisionResult2 = CollisionResult<T, 2>;

using Colliders3f = CollisionResult3<float>;
using Colliders3d = CollisionResult3<double>;
using Colliders2f = CollisionResult2<float>;
using Colliders2d = CollisionResult2<double>;

} // namespace Geometry
} // namespace Vernon

#endif