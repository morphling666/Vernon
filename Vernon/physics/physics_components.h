#ifndef VERNON_PHYSICS_COMPONENTS_H
#define VERNON_PHYSICS_COMPONENTS_H

#include "body_inertia.h"
#include "geometry/common/box.hpp"
#include "geometry/common/capsule.hpp"
#include "geometry/common/convex_hull.hpp"
#include "geometry/common/cylinder.hpp"
#include "geometry/common/heightmap.hpp"
#include "geometry/common/mesh_embedding.hpp"
#include "geometry/common/plane.hpp"
#include "geometry/common/sdf_shape.h"
#include "geometry/common/sphere.hpp"
#include "geometry/common/triangle_mesh.hpp"
#include "physics_material.h"
#include "utils/types.h"
#include "world/entity.h"

#include <Eigen/Eigen>
#include <memory>
#include <string>
#include <variant>
#include <vector>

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

/// Cooked deformables (frontend/python/engine/physics/deformable_assets.py) the physics System steps with the bodies.
/// `asset` names the cooked asset, whose world file lies under `PhysicsOptions::deformable_files`. The entity's world
/// pose places the asset's rest mesh at its first step and nothing after. Each step the particles meet the colliders
/// near them, as many as the asset's capacity holds, nearest first, and the plane nearest them as their ground; a
/// collider on a free body takes the particles' reactions within the step, one on a link as its wrench over the next
/// step. Signed distance shapes are not met.
struct Deformable {
    std::string asset;
};

/// A cooked deformable's render mesh: per point its position in the rest mesh's world placement and its uv, triangles
/// over the points wound outward, three indices each, and how the particles carry the points.
struct DeformableRender {
    std::vector<Eigen::Vector3f> positions;
    std::vector<Eigen::Vector2f> uvs;
    std::vector<u32> triangles;
    geometry::MeshEmbedding embedding;
};

/// What the physics System last stepped a `Deformable` to, in the world: per particle its position and velocity, per
/// collider it met its entity and its impulse from the particles over the step (the torque about the collider's
/// origin where the step ends, then the force), and the asset's render mesh.
struct DeformableState {
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Vector3d> velocities;
    std::vector<world::Entity> colliders;
    std::vector<Eigen::Matrix<f64, 6, 1>> reactions;
    std::shared_ptr<const DeformableRender> render;
};

} // namespace physics
} // namespace vernon

#endif
