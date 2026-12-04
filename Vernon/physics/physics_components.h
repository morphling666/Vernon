#ifndef VERNON_PHYSICS_COMPONENTS_H
#define VERNON_PHYSICS_COMPONENTS_H

#include "asset/asset_handle.h"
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
#include "world/entity.h"

#include <Eigen/Eigen>
#include <memory>
#include <string>
#include <string_view>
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

/// Which colliders a collider meets: two meet when each one's `groups` share a bit with the other's `mask`. Two
/// colliders on one body never meet, nor two on one articulation's links unless it has `SelfCollision`.
struct CollisionFilter {
    u32 groups{1};
    u32 mask{~0U};
};

/// A collision shape in its entity's local space, which a rigid transform must place. It moves with its entity's
/// nearest spatial ancestor that is a body, itself included; with no such ancestor it is static.
struct Collider {
    ColliderShape shape;
    ContactMaterial material;
    CollisionFilter filter;
};

/// Makes the links of the articulation rooted at its entity meet each other as their filters let them, except a link
/// and its parent link, which never meet; without it an articulation's links never meet.
struct SelfCollision {};

/// Another collider that a reporting collider touches where a step ends: its points' mean and their mean normal, which
/// pushes the reporting collider away from `other`, and the force on the reporting collider over the step's last
/// substep, along world axes. `began` when the two did not touch where the step before ended.
struct ContactTouch {
    world::Entity other;
    bool began{false};
    u32 points{};
    Eigen::Vector3d point{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
    Eigen::Vector3d force{Eigen::Vector3d::Zero()};
};

/// Asks the physics System to report the contacts of the collider at its entity, which it writes as it stores each
/// step: the colliders it touches, ordered by entity, and those it touched where the step before ended but no longer
/// does. A held step writes none.
struct ContactReport {
    std::vector<ContactTouch> touches;
    std::vector<world::Entity> ended;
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

/// The physics world an entity and its spatial descendants belong to, which the System steps apart from every other
/// world, all of them in one step; the nearest ancestor's, itself included, holds. A body, an articulation, a
/// deformable or a continuum without one is in world 0, a static collider without one in every world. A world's bodies
/// meet only its own colliders and those of every world. The System sets it where it spawns a world's entities, so a
/// scene does not save it.
struct PhysicsWorld {
    u32 index{};
};

/// What a height scan reads where its ray meets no shape.
inline constexpr f64 height_scan_miss = -1e30;

/// A height scan of the articulation rooted at its entity, which the physics System casts at the end of every step:
/// per ray, straight down from `rays[k]`, an offset from link `link`'s origin turned by the link's heading (the yaw of
/// its x axis), the height where it first meets a shape of the articulation's world other than its own links, in
/// `heights[k]`; `height_scan_miss` past every shape. The System writes `heights` as it stores the step.
struct HeightScan {
    world::Entity link;
    std::vector<Eigen::Vector3d> rays;
    std::vector<f64> heights;
};

/// How the physics System steps every world, read off the one entity that has it; the defaults without one. A free
/// body is still while its speed stays under `still_speed` and its spin under `still_spin`, and a group of touching
/// bodies, each still for `rest_time`, sleeps (Box2D's thresholds); a `rest_time` of 0 never sleeps, and an
/// articulation never sleeps. The deformables step once per `deformable_step`, the continua once per `continuum_step`
/// (and the deformables with them while both are spawned, so that they meet over one step), and each at least once
/// per physics step: within the interval a body they hold up moves without their support, and
/// they take the bodies' motion over it at constant velocities, so a legged robot's continuum interval is short (at
/// 10 ms LittleDog tips over on sand). The continua's grid has `continuum_spacing` (m) about the world origin, and a
/// continuum spawns `continuum_per_axis` points per spacing along each axis; a change respawns every continuum.
struct PhysicsSettings {
    static constexpr std::string_view type_name = "vernon:PhysicsSettings";

    Eigen::Vector3d gravity{0.0, 0.0, -9.80665};
    f64 still_speed{0.01};
    f64 still_spin{0.035};
    f64 rest_time{0.5};
    f64 deformable_step{1.0 / 60.0};
    f64 continuum_step{0.005};
    f64 continuum_spacing{0.03};
    u32 continuum_per_axis{2};
};

/// The asset type of a deformable's simulation mesh, which is its model (world.md 2): a `.cooked.vmesh` is a cloth, a
/// `.cooked.vtetmesh` a soft solid and a `.cooked.vpolyline` a rod.
enum class SimulationMesh : u8 { Triangles, Tets, Polyline };

/// A deformable simulated by block descent, as `spawnPhysics` makes it from a prefab's entry at its node's entity,
/// whose world pose places the simulation mesh at rest when it spawns and nothing after. `derivation` names its
/// `DerivedDeformableAsset`, whose embeddings carry the entity's renderers in order; a member named `derived` would
/// mark the component derived (`world/type.h`). Its material has a density and
/// an elastic section, a cloth's a shell section too and a rod's a rod section; `mass` replaces the density's, and
/// `drag` (1/s) relaxes each particle's velocity toward rest. With `self_contact` its surface collides with itself and
/// with the surfaces of the world's other self-colliding deformables.
struct Deformable {
    SimulationMesh kind{SimulationMesh::Triangles};
    asset::AssetId mesh;
    asset::AssetId derivation;
    asset::AssetId material;
    Option<f64> mass;
    f64 drag{0.0};
    bool self_contact{false};
};

/// Holds the vertices of the entity's `Deformable` lying in the box from `low` to `high` at rest, in the entity's
/// space, to the entity `to`, or to the world where `to` is invalid, by springs of `stiffness` (N/m), 0 for a hard
/// pin. The deformable does not collide with the colliders moving with `to`.
struct DeformableAttachment {
    std::string name;
    Eigen::Vector3d low{Eigen::Vector3d::Zero()};
    Eigen::Vector3d high{Eigen::Vector3d::Zero()};
    world::Entity to;
    f64 stiffness{0.0};
};

/// The attachments holding the entity's `Deformable`, in the prefab's order.
struct DeformableAttachments {
    std::vector<DeformableAttachment> attachments;
};

/// What the physics System last stepped a `Deformable` to, in the world: per particle its position and velocity, and
/// per collider slot of its world its collider, invalid for an empty slot, and its impulse from the world's
/// deformables over the step (the torque about the collider's origin where the step ends, then the force).
struct DeformableState {
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Vector3d> velocities;
    std::vector<world::Entity> colliders;
    std::vector<Eigen::Matrix<f64, 6, 1>> reactions;
};

/// The region a continuum fills in its entity's space: a box, a sphere, or a capsule along its local z.
using ContinuumRegion = std::variant<geometry::Box3f, geometry::Sphere3f, geometry::Capsule3f>;

/// Granular material points filling `region`, as `spawnPhysics` makes it from a prefab's entry at its node's entity,
/// which the physics System steps with the bodies by Mixed MPM (frontend/python/engine/physics/continuum_pool.py). Its
/// `material` has a density, an elastic section and a granular section. The points fill the region on a lattice of
/// `PhysicsSettings::continuum_per_axis` points per grid spacing, each of the lattice cell's volume and mass, placed
/// by the entity's world pose when it spawns and moving at `velocity` (world axes) then; nothing after. A change
/// respawns it. Each step the points meet the colliders near them, as many as their pool's tier holds, nearest first,
/// and the plane nearest them as their ground, each with its material's friction; the contact solve takes a free
/// body's and an articulation's change of velocity as unknowns, which they take within the step.
///
/// A `bed` is its world's robot-local bed (continuum_pool.py `FollowBeds`): an upright box, at most one per world,
/// between frictionless walls through its outer points that stand for the sand beyond them; it starts at rest with its
/// bottom points' centers on its ground (its box half a pitch below it). Before each continuum interval its window
/// shifts a lattice cell along each of its axes where `follow`'s origin (a body or a link; none stays) lies more than
/// a cell from its center; the sand it leaves behind goes and the cells it enters fill as it spawned. Changing
/// `follow` does not respawn it.
struct Continuum {
    ContinuumRegion region{geometry::Box3f(Eigen::Vector3f::Ones())};
    asset::AssetId material;
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    bool bed{false};
    world::Entity follow{};
};

/// What the physics System last stepped a `Continuum` to, in the world: per point its position, velocity and its
/// material's kind (continuum.py `ELASTIC` ... `CLAY`), and per collider it met its entity and its impulse from the
/// points over the step (the torque about the collider's origin where the step ends, then the force).
struct ContinuumState {
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Vector3d> velocities;
    std::shared_ptr<const std::vector<i32>> kinds;
    std::vector<world::Entity> colliders;
    std::vector<Eigen::Matrix<f64, 6, 1>> reactions;
};

} // namespace physics
} // namespace vernon

#endif
