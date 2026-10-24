#ifndef VERNON_PHYSICS_COLLISION_DETECTOR_H
#define VERNON_PHYSICS_COLLISION_DETECTOR_H

#include "articulation.h"
#include "geometry/common/capsule_collider.hpp"
#include "physics_components.h"
#include "scene/transform_hierarchy.h"
#include "utils/typed_transform.hpp"
#include "world/access.h"

#include <string>
#include <variant>
#include <vector>

namespace vernon {
namespace physics {

using ColliderPose = utils::RigidTransform<f64, 3>;

/// A collider's shape in world space.
using PlacedShape = std::variant<geometry::SphereCollider3f, geometry::BoxCollider3f, geometry::CapsuleCollider3f>;

PlacedShape placeShape(const Collider &collider, const ColliderPose &world_from_collider);

/// `a` against `b`; a contact's normal is the direction `a` must move to separate.
geometry::CollisionResult3f collide(const PlacedShape &a, const PlacedShape &b);

/// The body `collider` moves with: its nearest spatial ancestor, itself included, with a `RigidMotion`, a `PointMotion`
/// or an `Articulation`. None for a static collider. An articulation's links are one body, so they never collide with
/// one another.
/// What finds a collider's body.
using BodyLookup =
    world::Access<world::Reads<const RigidMotion, const PointMotion, const Articulation, const ParentFromLocal>>;

Option<world::Entity> colliderBody(BodyLookup world, world::Entity collider);

/// Two touching colliders. A body is none for a static collider; the contact's normal points from `collider_b` to
/// `collider_a`.
struct ColliderContact {
    world::Entity collider_a;
    world::Entity collider_b;
    Option<world::Entity> body_a;
    Option<world::Entity> body_b;
    geometry::CollisionResult3f result;
};

/// What contacts are found from.
using ContactScan = world::Access<world::Reads<const Collider, const WorldFromLocal, const RigidMotion,
                                               const PointMotion, const Articulation, const ParentFromLocal>>;

/// Every touching pair of placed colliders that belong to different bodies and are not both static. A placed collider
/// whose world transform is not rigid is an error.
Result<std::vector<ColliderContact>, std::string> detectContacts(ContactScan world);

} // namespace physics
} // namespace vernon

#endif
