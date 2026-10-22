#ifndef VERNON_SCENE_IMPORTED_SCENE_H
#define VERNON_SCENE_IMPORTED_SCENE_H

#include "animation/animation.h"
#include "animation/skeleton.h"
#include "scene/render_components.h"
#include "scene/transform_hierarchy.h"
#include "world/world.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vernon {

/// A mesh of an imported scene, as `render::makeGeometry` makes it.
struct ImportedGeometry {
    std::string name;
    render::Geometry geometry;
};

/// A mesh an imported node draws.
struct ImportedRenderer {
    std::string name;
    /// An index into `ImportedScene::meshes`.
    usize mesh{};
    /// Indices into `ImportedScene::materials` by material slot; a slot without one draws the default lit material.
    std::map<u32, usize> materials;
    /// The skin posing a SkinnedMesh, an index into `ImportedScene::skins`.
    Option<usize> skin;
};

struct ImportedNode {
    std::string name;
    /// The parent node, which precedes the node; none for a root.
    Option<usize> parent;
    SpaceTransform parent_from_local;
    std::vector<ImportedRenderer> renderers;
};

struct ImportedSkin {
    /// Node indices.
    std::vector<usize> joints;
    std::vector<Eigen::Matrix4d> inverse_binds;
};

/// A skeleton's joints, parents first; each is a node whose parent joint, if any, is its parent node.
struct ImportedSkeleton {
    struct Joint {
        usize node;
        /// Index into `joints`; none for the root.
        Option<usize> parent;
    };
    std::vector<Joint> joints;
};

/// A clip whose key frames animate nodes; `KeyFrame::joint_index` is filled when the clip is bound to skeletons.
struct ImportedClip {
    struct Channel {
        usize node;
        KeyFrame key_frame;
    };
    std::string name;
    std::vector<Channel> channels;
};

/// A model file read independently of the object model it is placed in.
struct ImportedScene {
    std::vector<ImportedGeometry> meshes;
    std::vector<MaterialRef> materials;
    std::vector<ImportedNode> nodes;
    std::vector<ImportedSkin> skins;
    std::vector<ImportedSkeleton> skeletons;
    std::vector<ImportedClip> clips;

    /// Maps node `node`'s space to the space of its root.
    SpaceTransform rootFromLocal(usize node) const;
};

/// What `spawn` placed: an entity per node, in node order, and the skeletons and clips animating them.
struct SpawnedScene {
    std::vector<world::Entity> nodes;
    std::vector<std::shared_ptr<Skeleton>> skeletons;
    std::vector<AnimationClip> clips;
};

/// An entity named `name` at `parent_from_local` in `parent`'s space, owned by `parent`; in world space for none.
/// `parent`, when given, must be alive.
world::Entity spawnPart(world::World &world, std::string name, world::Entity parent, SpaceTransform parent_from_local);

/// The records of an imported scene's meshes and materials, in its order.
struct SpawnedResources {
    std::vector<world::Entity> meshes;
    std::vector<world::Entity> materials;
};

/// A mesh record per mesh of `scene` and a material record per material, owned by `owner`; unowned for none.
Result<SpawnedResources, std::string> spawnResources(world::World &world, const ImportedScene &scene,
                                                     world::Entity owner);

/// Places `scene` in `world`: an entity per node with its name and transform, owned by its parent node, and per
/// renderer an entity at its node, owned by it, with a `MeshRenderer` naming `resources` and its `Skin`. The roots sit
/// in `parent`'s space and are owned by it; in world space for none. A renderer's mesh and material indices index
/// `resources`, which `spawnResources` makes of `scene`; scenes spawned from one set of resources share them.
Result<SpawnedScene, std::string> spawn(world::World &world, const ImportedScene &scene,
                                        const SpawnedResources &resources, world::Entity parent = world::Entity{});

/// Places `scene` with resources of its own, owned by `parent`; unowned for none.
Result<SpawnedScene, std::string> spawn(world::World &world, const ImportedScene &scene,
                                        world::Entity parent = world::Entity{});

/// `scene`'s clips, each channel bound to the joints `resolver` names in `skeletons`.
std::vector<AnimationClip> bindClips(const ImportedScene &scene,
                                     const std::vector<std::shared_ptr<Skeleton>> &skeletons,
                                     const JointNameResolver &resolver = {});

} // namespace vernon

#endif
