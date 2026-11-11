#ifndef VERNON_PHYSICS_TRAITS_H
#define VERNON_PHYSICS_TRAITS_H

#include "articulation.h"
#include "physics_components.h"
#include "utils/typed_transform.hpp"
#include "world/access.h"
#include "world/trait.h"
#include "world/transform_hierarchy.h"

#include <string>

namespace vernon {
namespace physics {

using ColliderPose = utils::RigidTransform<f64, 3>;

/// Whether a shape bounds a volume and so may move with a body.
bool movable(const ColliderShape &shape);

/// An entity the simulation moves: one with a `RigidMotion`, a `PointMotion` or an `Articulation`. Which one, and
/// whether the rest of it is right, is `FreeBody`'s or `ArticulationRoot`'s to say, so an entity with two of them is
/// still a body and fails there.
class Body
    : public world::Trait<Body, world::Reads<world::AnyOf<const RigidMotion, const PointMotion, const Articulation>>> {
public:
    using Trait::Trait;
};

/// What finds a collider's body.
using BodyLookup =
    world::Access<world::Reads<const RigidMotion, const PointMotion, const Articulation, const ParentFromLocal>>;

/// The body `collider` moves with: its nearest spatial ancestor, itself included, that is a `Body`. None for a static
/// collider. An articulation's links are one body, so they never collide with one another.
Option<world::Entity> colliderBody(BodyLookup world, world::Entity collider);

/// A rigid body or a particle: a body with a positive mass, and as a rigid body a positive definite rotational inertia,
/// placed in world space by a rigid `ParentFromLocal`.
class FreeBody : public world::Trait<FreeBody, world::Reads<const BodyInertia, const ParentFromLocal>, Body> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access);

    bool rigid() const { return has<RigidMotion>(); }
    const BodyInertia &inertia() const { return get<BodyInertia>(); }
    const ColliderPose &worldFromBody() const;
};

/// The root of an articulation: a body whose `Articulation` matches its model, placed by a rigid world transform with
/// +z up.
class ArticulationRoot
    : public world::Trait<ArticulationRoot, world::Reads<const Articulation, const WorldFromLocal>, Body> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access);

    const Articulation &state() const { return get<Articulation>(); }
    const ColliderPose &worldFromRoot() const;
};

/// A collider with a world transform. Placing it by a transform that is not rigid makes it no less a collider, so
/// iterating them finds that error rather than skipping it.
class PlacedCollider : public world::Trait<PlacedCollider, world::Reads<const Collider, const WorldFromLocal>> {
public:
    using Trait::Trait;

    const Collider &collider() const { return get<Collider>(); }
    Result<ColliderPose, std::string> worldFromCollider() const;
};

} // namespace physics
} // namespace vernon

#endif
