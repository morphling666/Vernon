#ifndef VERNON_PHYSICS_COMPONENTS_H
#define VERNON_PHYSICS_COMPONENTS_H

#include "body_inertia.h"
#include "geometry/common/box.hpp"
#include "geometry/common/capsule.hpp"
#include "geometry/common/convex_hull.hpp"
#include "geometry/common/cylinder.hpp"
#include "geometry/common/heightmap.hpp"
#include "geometry/common/plane.hpp"
#include "geometry/common/sdf_shape.h"
#include "geometry/common/sphere.hpp"
#include "geometry/common/triangle_mesh.hpp"
#include "physics_material.h"
#include "utils/types.h"

#include <Eigen/Eigen>
#include <variant>

namespace vernon {
namespace physics {

/// Every shape sits in its collider's local space. The convex ones (sphere, box, capsule, cylinder, convex hull) and a
/// signed distance shape, which samples the field of a closed mesh, may move with a body; a plane, whose solid side is
/// below it, a triangle mesh and a heightmap bound no volume and must be static.
using ColliderShape =
    std::variant<geometry::Sphere3f, geometry::Box3f, geometry::Capsule3f, geometry::Cylinderf, geometry::ConvexHullf,
                 geometry::PlaneSurface3f, geometry::TriangleMeshf, geometry::Heightmapf, geometry::SdfShape>;

/// A collision shape in its entity's local space, which a rigid transform must place. It moves with its entity's
/// nearest spatial ancestor that is a body, itself included; with no such ancestor it is static.
struct Collider {
    ColliderShape shape;
    ContactMaterial material;
};

/// Makes an entity with a `BodyInertia` a rigid body, which turns about its center of mass. A body sits in world space:
/// its `ParentFromLocal` has no parent and is rigid. Velocities are along world axes, the linear one the center of
/// mass's. `torque` and `force` act for one step, which clears them.
struct RigidMotion {
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d torque{Eigen::Vector3d::Zero()};
    Eigen::Vector3d force{Eigen::Vector3d::Zero()};
};

/// Makes an entity with a `BodyInertia` a particle: a point mass at its origin that keeps its orientation. It sits in
/// world space as a rigid body does, and `force` likewise acts for one step.
struct PointMotion {
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d force{Eigen::Vector3d::Zero()};
};

/// How long a free body has been still, which the physics System keeps: a group of touching bodies, each still for
/// `rest_time`, sleeps until a moving body joins it, or one of them is pushed or given a velocity. Removing it wakes
/// the body. An articulation never sleeps and has none.
struct Rest {
    f64 still_for{0.0};
};

} // namespace physics
} // namespace vernon

#endif
