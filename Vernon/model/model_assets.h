#ifndef VERNON_SCENE_MODEL_ASSETS_H
#define VERNON_SCENE_MODEL_ASSETS_H

#include "animation/animation.h"
#include "asset/asset_handle.h"
#include "model/import/imported_scene.h"
#include "physics/articulation.h"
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

/// What a joint lets its bone do relative to the parent bone. An affine joint's state is the bone's whole local
/// transform (translation, rotation and scale), as a glTF node's; the others move the bone from the joint's origin.
enum class JointType : u8 { Fixed, Revolute, Prismatic, Free, Affine };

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
    /// actuator (MuJoCo's `damping`, `frictionloss`, and `stiffness` toward `springref`, which only a revolute or
    /// prismatic joint has).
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
    };
    std::vector<Bone> bones;
    /// `joints[i]` moves `bones[i]`; a root's joint attaches it to what the skeleton is attached to, so its type is
    /// the base (fixed or free for a robot).
    std::vector<Joint> joints;

    /// The index of the bone named `name`.
    Option<usize> find(std::string_view name) const;
    /// The index of the joint named `name`.
    Option<usize> findJoint(std::string_view name) const;
    /// The transform from the joint's origin to its parent bone's space: identity for an affine joint, whose state is
    /// the bone's rest pose, and the bone's rest pose for the others, which are at rest in their origin.
    SpaceTransform jointOrigin(usize index) const;
    Result<Unit, std::string> validate() const;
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
    };

    /// Where a physics component sits: a node, an index into `nodes`, or a bone.
    using Place = std::variant<usize, Bone>;
    /// The shapes of a collider asset at a place, which move with the body at or above it and are static without one.
    struct Collision {
        std::string name;
        Place at;
        asset::AssetId collider;
    };
    /// Makes a place a dynamic rigid body with a body asset's mass. A bone's body is a link of its skeleton's
    /// articulation; a node's body is free, so it leaves its parent for world space.
    struct Body {
        Place at;
        asset::AssetId body;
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

    std::vector<Node> nodes;
    std::vector<Skeleton> skeletons;
    std::vector<asset::AssetId> animations;
    /// The physics module simulates these when it spawns the prefab (`physics::spawnPhysics`).
    std::vector<Collision> collisions;
    std::vector<Body> bodies;
    std::vector<Actuator> actuators;

    /// Indices are in range, every node follows what it is attached to, no two bodies share a place, and actuators
    /// are uniquely named with one per joint, a finite nonzero gear and an ordered finite control range; bone and
    /// joint names are checked when spawned.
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

} // namespace vernon

#endif
