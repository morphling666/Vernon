#ifndef VERNON_COLLIDER_H
#define VERNON_COLLIDER_H

#include "geometry/shape.hpp"
#include <memory>

namespace vernon {
namespace geometry {

template <typename T, int DIM> class BoxCollider;
template <typename T, int DIM> class SphereCollider;
template <typename T, int DIM> class CapsuleCollider;
template <typename T, int DIM> class ConvexHullCollider;
// ---- collider kind tag ---------------------------------------------------

/// Compact, dense identifier for every concrete collider type. Used as the
/// index into the dispatch table; ordering and contiguity matter, do not
/// re-arrange casually. Keep `Count` last.
enum class ColliderKind : u8 { Sphere, Box, Capsule, Mesh, Heightmap, ConvexHull, Count };

inline constexpr usize kColliderKindCount = static_cast<usize>(ColliderKind::Count);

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

} // namespace geometry
} // namespace vernon

#endif