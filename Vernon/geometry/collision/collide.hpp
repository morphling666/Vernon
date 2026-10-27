#ifndef VERNON_GEOMETRY_COLLISION_COLLIDE_HPP
#define VERNON_GEOMETRY_COLLISION_COLLIDE_HPP

#include "geometry/algorithm/convex_collision.hpp"
#include "geometry/collision/capsule_vs_capsule.hpp"
#include "geometry/collision/capsule_vs_sphere.hpp"
#include "geometry/collision/convex_core.hpp"
#include "geometry/collision/plane_vs_convex.hpp"
#include "geometry/collision/sphere_vs_sphere.hpp"

namespace vernon::geometry {

// `collide(a, pose_a, b, pose_b)` is A against B, each shape in its local frame placed by its pose; the result is in
// the world. `collide(a, b, b_in_a)` is the same in A's frame. Pairs of spheres and capsules, and a plane against any
// convex shape, have closed forms; any other convex pair runs GJK and EPA on the cores the shapes grow from, so its
// result names the polytope features.

template <typename A, typename B,
          typename = std::enable_if_t<is_convex_shape<A> && is_convex_shape<B> &&
                                      !(ConvexCore<A>::smooth && ConvexCore<B>::smooth)>>
CollisionResult<double, ConvexCore<A>::dim> collide(const A &a, const B &b,
                                                    const RelativePose<ConvexCore<A>::dim> &b_in_a) {
    constexpr int DIM = ConvexCore<A>::dim;
    static_assert(DIM == ConvexCore<B>::dim, "both shapes share one dimension");
    decltype(auto) core_a = ConvexCore<A>::core(a);
    decltype(auto) core_b = ConvexCore<B>::core(b);
    return convexCollision<DIM>(posed<typename ConvexCore<A>::Scalar, DIM>(core_a, RelativePose<DIM>::identity()),
                                posed<typename ConvexCore<B>::Scalar, DIM>(core_b, b_in_a),
                                static_cast<double>(ConvexCore<A>::margin(a)),
                                static_cast<double>(ConvexCore<B>::margin(b)));
}

template <typename A, typename B, typename P, int DIM>
auto collide(const A &a, const utils::RigidTransform<P, DIM> &pose_a, const B &b,
             const utils::RigidTransform<P, DIM> &pose_b)
    -> decltype(collide(a, b, RelativePose<DIM>{}), CollisionResult<P, DIM>{}) {
    return toWorld<P, DIM>(collide(a, b, RelativePose<DIM>::between(pose_a, pose_b)), pose_a);
}

} // namespace vernon::geometry

#endif
