#ifndef VERNON_SCENE_MODEL_ASSETS_H
#define VERNON_SCENE_MODEL_ASSETS_H

#include "animation/animation.h"
#include "asset/asset_handle.h"
#include "geometry/common/polyline.hpp"
#include "geometry/volume_mesh/tet_mesh.h"
#include "model/import/imported_scene.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "render/scene/geometry_table.h"
#include "world/transform_hierarchy.h"

#include <map>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace vernon {

/// The bones a skinned mesh's `joint_indices` index, by name, and the inverse bind matrix of each. A skeleton the mesh
/// is bound to must have every one of them.
struct MeshSkin {
    std::vector<std::string> bones;
    std::vector<Eigen::Matrix4d> inverse_binds;
};

/// Geometry and the material instance each of its slots draws unless a renderer overrides it. A skinned mesh names its
/// bones rather than holding them, so it can be bound to any skeleton that has them.
struct MeshAsset {
    render::Geometry geometry;
    /// Material instance ids by slot; a slot without one draws the default lit material.
    std::map<u32, asset::AssetId> materials;
    /// Present exactly for a SkinnedMesh.
    Option<MeshSkin> skin;

    Result<Unit, std::string> validate() const;
};

/// A tetrahedral mesh, a soft solid's simulation mesh, cooked as `.cooked.vtetmesh`. It is none only before decoding,
/// which builds it through `geometry::TetMesh::create` and so holds it valid.
struct TetMeshAsset {
    Option<geometry::TetMesh> mesh;

    Result<Unit, std::string> validate() const;
};

/// Strands of points, a rod's or a cable's simulation mesh, cooked as `.cooked.vpolyline`. It is none only before
/// decoding, which builds it through `geometry::Polyline::create`.
struct PolylineAsset {
    Option<geometry::Polyline> line;

    Result<Unit, std::string> validate() const;
};

/// What a joint lets its bone do relative to the parent bone. An affine joint's state is the bone's whole local
/// transform (translation, rotation and scale), as a glTF node's; the others move the bone from the joint's origin,
/// a ball joint by turning it about the origin.
enum class JointType : u8 { Fixed, Revolute, Prismatic, Free, Affine, Ball };

/// A bone hierarchy in its rest pose and the joints moving it, which spawns as an entity per joint with its bone's
/// entity in it.
struct SkeletonAsset {
    /// A frame of the hierarchy (a URDF link); meshes are skinned to bones and bodies hang on them.
    struct Bone {
        /// Unique among the bones, so meshes and bodies can name it.
        std::string name;
        /// An index into `bones` that precedes the bone; none for a root.
        Option<usize> parent;
        /// The pose at its joint's rest state; a root's is in the space of what the skeleton is attached to.
        SpaceTransform parent_from_local;
    };
    /// The constraint moving one bone relative to its parent bone, with the passive dynamics acting on it without any
    /// actuator (MuJoCo's `damping`, `frictionloss`, `armature`, and `stiffness` toward `springref`, which only a
    /// revolute or prismatic joint has). Actuators' rotor inertias add to `armature`.
    struct Joint {
        /// Unique among the joints, so animations and actuators can name it; it may equal a bone's name.
        std::string name;
        JointType type{JointType::Affine};
        /// The unit axis of a revolute or prismatic joint, in the space of its origin.
        Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
        /// Position limits of a revolute joint in radians or a prismatic one in meters.
        Option<physics::Interval> range;
        f64 damping{0.0};
        f64 frictionloss{0.0};
        f64 stiffness{0.0};
        f64 springref{0.0};
        f64 armature{0.0};
    };
    std::vector<Bone> bones;
    /// `joints[i]` moves `bones[i]`; a root's joint attaches it to what the skeleton is attached to, so its type is
    /// the base (fixed or free for a robot).
    std::vector<Joint> joints;
    /// The closed loops, fixed tendons and couplings of the articulation its bodies make (MJCF `<equality>` and
    /// `<tendon>`, a URDF `<mimic>`), naming its bones as links and its joints; the articulation's root takes them.
    physics::ArticulationConstraints constraints;

    /// The index of the bone named `name`.
    Option<usize> find(std::string_view name) const;
    /// The index of the joint named `name`.
    Option<usize> findJoint(std::string_view name) const;
    /// The transform from the joint's origin to its parent bone's space: identity for an affine joint, whose state is
    /// the bone's rest pose, and the bone's rest pose for the others, which are at rest in their origin.
    SpaceTransform jointOrigin(usize index) const;
    Result<Unit, std::string> validate() const;

private:
    Result<Unit, std::string> validateConstraints() const;
};

/// Key frames of joints named rather than indexed, so the animation plays on every skeleton that has the joints.
struct AnimationAsset {
    struct Channel {
        std::string joint;
        /// Its `joint_index` is empty; binding to skeletons fills it.
        KeyFrame key_frame;
    };
    std::string name;
    std::vector<Channel> channels;

    Result<Unit, std::string> validate() const;
};

/// A placed hierarchy of nodes whose renderers draw mesh assets, with the skeletons posing them, the animations that
/// play on those skeletons, and the colliders, bodies and actuators simulating them.
struct PrefabAsset {
    /// A bone of one of the prefab's skeletons, by its index into `skeletons` and the bone's name.
    struct Bone {
        usize skeleton;
        std::string bone;
    };
    /// The prefab's parent, an earlier node, or a bone.
    using Parent = std::variant<std::monostate, usize, Bone>;

    struct Renderer {
        std::string name;
        asset::AssetId mesh;
        /// Material instance ids replacing the mesh's by slot.
        std::map<u32, asset::AssetId> materials;
        /// The skeleton posing a skinned mesh, an index into `skeletons`.
        Option<usize> skeleton;
    };
    struct Node {
        std::string name;
        Parent parent;
        SpaceTransform parent_from_local;
        std::vector<Renderer> renderers;
    };
    struct Skeleton {
        asset::AssetId skeleton;
        /// The node whose space the root bones are in, which precedes every node attached to the skeleton's bones;
        /// none for the prefab's parent.
        Option<usize> node;
        /// Whether the colliders on its articulation's links meet each other (`physics::SelfCollision`).
        bool self_collision{false};
    };

    /// Where a physics component sits: a node, an index into `nodes`, or a bone.
    using Place = std::variant<usize, Bone>;
    /// The shapes of a collider asset at a place, which move with the body at or above it and are static without one.
    struct Collision {
        std::string name;
        Place at;
        asset::AssetId collider;
        physics::CollisionFilter filter;
    };
    /// Makes a place a dynamic rigid body, of a body asset's explicit mass or else of its colliders filled with their
    /// materials' densities. A bone's body is a link of its skeleton's articulation; a node's body is free, so it
    /// leaves its parent for world space.
    struct Body {
        Place at;
        Option<asset::AssetId> body;
    };
    /// A motor asset driving a revolute or prismatic joint of a skeleton through `gear`, as `physics::Actuator`
    /// describes.
    struct Actuator {
        std::string name;
        /// An index into `skeletons`.
        usize skeleton{0};
        std::string joint;
        asset::AssetId motor;
        f64 gear{1.0};
        Option<physics::Interval> control_range;
    };
    /// Ids name no type, so the entry records its mesh's.
    using SimulationMesh = physics::SimulationMesh;
    /// A deformable simulated by block descent from its simulation mesh, placed in its node's space at rest. Its
    /// material needs a density and an elastic section, and a cloth's a shell section and a rod's a rod section too
    /// (checked when spawned). The node holds no collision and no body: the mesh is what collides.
    struct Deformable {
        std::string name;
        usize node{0};
        SimulationMesh kind{SimulationMesh::Triangles};
        asset::AssetId mesh;
        /// What block descent derives from the mesh and the node's renderers (`physics::DerivedDeformableAsset`),
        /// cooked with them; the cook that writes the mesh or a renderer writes it again.
        asset::AssetId derived;
        asset::AssetId material;
        /// A total mass replacing the material's density times the mesh's volume (a solid), area times thickness (a
        /// cloth) or length times cross-section (a rod).
        Option<f64> mass;
        /// Air drag, the rate (1/s) at which a particle's velocity relaxes toward rest.
        f64 drag{0.0};
        /// Whether its surface collides with itself, which spawns it on a tier with self-contact tables.
        bool self_contact{false};
    };
    /// Holds the vertices of a deformable lying in a box at rest, given in the deformable's node space, to a place, or
    /// to the world for none, by springs of `stiffness` (N/m), 0 for a hard pin.
    struct Attachment {
        std::string name;
        /// An index into `deformables`.
        usize deformable{0};
        Eigen::Vector3d low{Eigen::Vector3d::Zero()};
        Eigen::Vector3d high{Eigen::Vector3d::Zero()};
        Option<Place> to;
        f64 stiffness{0.0};
    };
    /// Granular material points filling a region in its node's space and moving at `velocity` (world axes) when they
    /// spawn, as `physics::Continuum` describes. Its material needs a density, an elastic and a granular section
    /// (checked when spawned). The node holds no collision, body or deformable.
    struct Continuum {
        std::string name;
        usize node{0};
        physics::ContinuumRegion region{geometry::Box3f(Eigen::Vector3f::Ones())};
        asset::AssetId material;
        Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
        bool bed{false};
    };

    std::vector<Node> nodes;
    std::vector<Skeleton> skeletons;
    std::vector<asset::AssetId> animations;
    /// The physics module simulates these when it spawns the prefab (`physics::spawnPhysics`).
    std::vector<Collision> collisions;
    std::vector<Body> bodies;
    std::vector<Actuator> actuators;
    std::vector<Deformable> deformables;
    std::vector<Attachment> attachments;
    std::vector<Continuum> continua;

    /// Indices are in range, every node follows what it is attached to, no two bodies share a place, and actuators
    /// are uniquely named with one per joint, a finite nonzero gear and an ordered finite control range; deformables
    /// and attachments are uniquely named, one deformable per node and none where a collision or body is, with a
    /// finite positive mass, finite non-negative drag and stiffness, and an ordered finite box held to another place;
    /// continua are uniquely named, none where a collision, body or deformable is, each of a region of finite positive
    /// extents and a finite velocity; bone and joint names are checked when spawned.
    Result<Unit, std::string> validate() const;
};

/// Adds `part`'s nodes, skeletons, animations and physics to `prefab`, what is attached to `part`'s parent attached to
/// node `at` of `prefab` instead; to `prefab`'s parent for none.
void appendPrefab(PrefabAsset &prefab, const PrefabAsset &part, Option<usize> at);

/// Leaves of the ids under one directory: names reduced to letters, digits, '_' and '-', which every file system and
/// id allows, then made unique.
class LeafNames {
public:
    std::string take(std::string_view name, std::string_view fallback);

private:
    std::set<std::string> taken_;
};

/// A mesh as an imported scene splits into it, before it is built: the mesh as the file gives it, the material
/// instance each slot draws unless a renderer overrides it, and the skin naming the bones it is weighted to.
struct MeshPart {
    geometry::SurfaceMesh mesh;
    std::map<u32, asset::AssetId> materials;
    Option<MeshSkin> skin;
};

/// The mesh assets `parts` build into with the default mesh operators, as a cook makes them.
Result<std::vector<std::pair<asset::AssetId, MeshAsset>>, std::string>
buildMeshes(std::vector<std::pair<asset::AssetId, MeshPart>> parts);

/// The material slots `mesh`'s faces draw in: the sections its geometry has once built.
std::set<u32> meshSlots(const geometry::SurfaceMesh &mesh);

/// The parts an imported scene splits into, as import keeps them (assets/design.md, "Layer rule"): meshes are not
/// built.
struct ModelSources {
    PrefabAsset prefab;
    std::vector<std::pair<asset::AssetId, MeshPart>> meshes;
    std::vector<std::pair<asset::AssetId, SkeletonAsset>> skeletons;
    std::vector<std::pair<asset::AssetId, AnimationAsset>> animations;
};

/// The assets an imported scene splits into. The prefab's id is the model's, and the parts are named under it.
struct ModelAssets {
    PrefabAsset prefab;
    std::vector<std::pair<asset::AssetId, MeshAsset>> meshes;
    std::vector<std::pair<asset::AssetId, SkeletonAsset>> skeletons;
    std::vector<std::pair<asset::AssetId, AnimationAsset>> animations;
};

/// Splits `scene` into assets named `<id>/meshes/<name>`, `<id>/skeletons/<name>` and `<id>/animations/<name>`, with
/// names reduced to letters, digits, '_' and '-' and made unique. `material_ids` holds the instance id of each of the
/// scene's materials. A skeleton's joint nodes become bones, each moved by an affine joint of its name, and stop being
/// nodes: what a joint node held is attached to its bone. Every skin's joints must be joints of one skeleton, and a
/// channel animating a node that is no joint is dropped, as animations pose only skeletons.
Result<ModelAssets, std::string> splitScene(const ImportedScene &scene, const asset::AssetId &id,
                                            const std::vector<asset::AssetId> &material_ids);
/// `splitScene` without building the meshes, which import writes as they are.
Result<ModelSources, std::string> splitSceneSources(const ImportedScene &scene, const asset::AssetId &id,
                                                    const std::vector<asset::AssetId> &material_ids);

} // namespace vernon

#endif
