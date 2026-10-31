#ifndef VERNON_PHYSICS_COLLISION_DETECTOR_H
#define VERNON_PHYSICS_COLLISION_DETECTOR_H

#include "articulation.h"
#include "geometry/collision/contacts.hpp"
#include "physics_components.h"
#include "utils/typed_transform.hpp"
#include "world/access.h"
#include "world/transform_hierarchy.h"

#include <string>
#include <vector>

namespace vernon {
namespace physics {

using ColliderPose = utils::RigidTransform<f64, 3>;

/// The contact manifolds of two placed shapes closer than `margin`, in world space: none when they are farther apart
/// or neither shape bounds a volume.
std::vector<geometry::ContactManifoldd> contacts(const ColliderShape &a, const ColliderPose &world_from_a,
                                                 const ColliderShape &b, const ColliderPose &world_from_b,
                                                 f64 margin = 0.0);

/// Whether a shape bounds a volume and so may move with a body.
bool movable(const ColliderShape &shape);

/// The body `collider` moves with: its nearest spatial ancestor, itself included, with a `RigidMotion`, a `PointMotion`
/// or an `Articulation`. None for a static collider. An articulation's links are one body, so they never collide with
/// one another.
/// What finds a collider's body.
using BodyLookup =
    world::Access<world::Reads<const RigidMotion, const PointMotion, const Articulation, const ParentFromLocal>>;

Option<world::Entity> colliderBody(BodyLookup world, world::Entity collider);

/// Two colliders within the contact margin at one manifold of points. A body is none for a static collider; the
/// manifold's normal points from `collider_b` to `collider_a`, and its points are in world space.
struct ColliderContact {
    world::Entity collider_a;
    world::Entity collider_b;
    Option<world::Entity> body_a;
    Option<world::Entity> body_b;
    geometry::ContactManifoldd manifold;
};

/// What contacts are found from.
using ContactScan = world::Access<world::Reads<const Collider, const WorldFromLocal, const RigidMotion,
                                               const PointMotion, const Articulation, const ParentFromLocal>>;

/// Every pair of placed colliders closer than `margin` that belong to different bodies and are not both static; a
/// step needs the pairs its bodies may close within it, `contactMargin` of its time step. A placed collider whose world
/// transform is not rigid, or that moves with a body but bounds no volume, is an error.
Result<std::vector<ColliderContact>, std::string> detectContacts(ContactScan world, f64 margin);

} // namespace physics
} // namespace vernon

#endif
