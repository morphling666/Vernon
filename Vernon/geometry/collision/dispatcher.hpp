#ifndef VERNON_GEOMETRY_COLLISION_DISPATCHER_HPP
#define VERNON_GEOMETRY_COLLISION_DISPATCHER_HPP

#include "box_vs_box.hpp"
#include "box_vs_sphere.hpp"
#include "capsule_vs_box.hpp"
#include "capsule_vs_capsule.hpp"
#include "capsule_vs_sphere.hpp"
#include "convexhull_vs_box.hpp"
#include "convexhull_vs_capsule.hpp"
#include "convexhull_vs_convexhull.hpp"
#include "convexhull_vs_sphere.hpp"
#include "sphere_vs_sphere.hpp"

namespace vernon::geometry {

/// Trait mapping a concrete collider type to its `ColliderKind`. Add a
/// specialization for every collider that participates in dispatch; an
/// unspecialized type produces a compile error pointing right here, which
/// is the desired loud failure mode.
template <typename C> struct ColliderKindOf;

template <typename T, int DIM> struct ColliderKindOf<SphereCollider<T, DIM>> {
    static constexpr ColliderKind value = ColliderKind::Sphere;
};
template <typename T, int DIM> struct ColliderKindOf<BoxCollider<T, DIM>> {
    static constexpr ColliderKind value = ColliderKind::Box;
};
template <typename T, int DIM> struct ColliderKindOf<CapsuleCollider<T, DIM>> {
    static constexpr ColliderKind value = ColliderKind::Capsule;
};
template <typename T, int DIM> struct ColliderKindOf<ConvexHullCollider<T, DIM>> {
    static constexpr ColliderKind value = ColliderKind::ConvexHull;
};
// Mesh / Heightmap / ConvexHull intentionally not specialized yet — they
// will fail to compile when registered until the spec is added.

template <typename C> inline constexpr ColliderKind kColliderKind = ColliderKindOf<C>::value;

// ---- dispatch table ------------------------------------------------------

/// Type-erased pair function. The two `void *` arguments must point to the
/// concrete collider types associated with the table slot they live in;
/// callers go through `CollisionDispatcher::collisionDetection` which
/// guarantees this by construction (the kind tag drives the slot, the
/// concrete types are known at the call site via the trait).
template <typename T, int DIM> using PairFn = CollisionResult<T, DIM> (*)(const void *, const void *);

/// Wraps an `Impl(const CldTy1&, const CldTy2&)` into the uniform `PairFn`
/// signature. `forward` is for the registered `(A, B)` slot; `swapped` is
/// auto-generated for the mirrored `(B, A)` slot and patches up witness
/// points and the contact normal so the result is still expressed
/// "a relative to b" from the caller's point of view.
template <typename CldTy1, typename CldTy2, auto Impl> struct PairTrampoline {
    static auto forward(const void *cld_a, const void *cld_b) {
        return Impl(*static_cast<const CldTy1 *>(cld_a), *static_cast<const CldTy2 *>(cld_b));
    }
    static auto swapped(const void *cld_a, const void *cld_b) {
        // Slot is `(B, A)` in the table; caller passed `(b_obj, a_obj)`, but
        // the underlying `Impl` expects `(a_obj, b_obj)`.
        auto result = Impl(*static_cast<const CldTy1 *>(cld_b), *static_cast<const CldTy2 *>(cld_a));
        std::swap(result.witness_a, result.witness_b);
        if (result.collision()) {
            result.contact->normal = -result.contact->normal;
        }
        return result;
    }
};

template <typename T, int DIM> class CollisionDispatcher {
    using Fn = PairFn<T, DIM>;
    using Table = std::array<std::array<Fn, kColliderKindCount>, kColliderKindCount>;

public:
    /// Look up and invoke the collision pair function for the two colliders.
    /// Both kinds are resolved at compile time from the trait, so the lookup
    /// is one indirect call after a constant-indexed array load.
    template <typename CldTy1, typename CldTy2>
    static CollisionResult<T, DIM> collisionDetection(const CldTy1 &cld_a, const CldTy2 &cld_b) {
        constexpr auto k1 = static_cast<size_t>(kColliderKind<CldTy1>);
        constexpr auto k2 = static_cast<size_t>(kColliderKind<CldTy2>);
        Fn fn = instance().table_[k1][k2];
        return fn ? fn(&cld_a, &cld_b) : CollisionResult<T, DIM>{};
    }

    /// Register a pair function. Auto-mirrors the `(B, A)` slot when the
    /// two collider types differ. `Impl` is a non-type template parameter
    /// (a function pointer), so the trampoline stays stateless and the
    /// table holds plain function pointers — no `std::function`, no heap.
    template <typename CldTy1, typename CldTy2, CollisionResult<T, DIM> (*Impl)(const CldTy1 &, const CldTy2 &)>
    static void registerCollisionDetection() {
        instance().template registerInto<CldTy1, CldTy2, Impl>();
    }

private:
    // The explicit `Impl` signature here is load-bearing: callers pass
    // `&collisionDetectionImpl<T, DIM>`, which names an overload set of six
    // pair functions. The fully-typed function-pointer parameter forces
    // overload resolution to pick the one matching `(CldTy1, CldTy2)`.
    template <typename CldTy1, typename CldTy2, CollisionResult<T, DIM> (*Impl)(const CldTy1 &, const CldTy2 &)>
    void registerInto() {
        constexpr auto k1 = static_cast<size_t>(kColliderKind<CldTy1>);
        constexpr auto k2 = static_cast<size_t>(kColliderKind<CldTy2>);
        using Tr = PairTrampoline<CldTy1, CldTy2, Impl>;
        table_[k1][k2] = &Tr::forward;
        if constexpr (k1 != k2) {
            table_[k2][k1] = &Tr::swapped;
        }
    }

    static CollisionDispatcher &instance() {
        static CollisionDispatcher dispatcher;
        return dispatcher;
    }
    CollisionDispatcher() {
        registerInto<SphereCollider<T, DIM>, SphereCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
        registerInto<BoxCollider<T, DIM>, BoxCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
        registerInto<CapsuleCollider<T, DIM>, CapsuleCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
        registerInto<BoxCollider<T, DIM>, SphereCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
        registerInto<CapsuleCollider<T, DIM>, SphereCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
        registerInto<CapsuleCollider<T, DIM>, BoxCollider<T, DIM>, &collisionDetectionImpl<T, DIM>>();
    }
    Table table_{};
};

} // namespace vernon::geometry

#endif