#ifndef VERNON_SCENE_MODEL_H
#define VERNON_SCENE_MODEL_H

#include "animation/animation.h"
#include "animation/skeleton.h"
#include "geometry/common/bound.hpp"
#include "model/import/imported_scene.h"
#include "model/model_assets.h"

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

/// The texture `texture` names: a cooked texture as it is, an image file or encoded image imported through the
/// `Texture2DProvider`.
Result<render::material::MaterialTexture, std::string> resolveTexture(const ImportedTexture &texture);
using TextureResolver = std::function<Result<render::material::MaterialTexture, std::string>(const ImportedTexture &)>;
/// `material`'s description with each map `resolve` gives it.
Result<render::material::LitMaterialDesc, std::string> resolveMaterial(const ImportedMaterial &material,
                                                                       const TextureResolver &resolve);
/// `material` with its maps imported (`resolveTexture`), as an instance whose id follows from its content.
Result<render::material::MaterialInstance, std::string> buildMaterial(const ImportedMaterial &material);

/// A skeleton asset in a world: an entity per joint and per bone, in the asset's order, and the kinematic skeleton over
/// the bones, whose joints are named as the asset's are.
struct SpawnedSkeleton {
    std::vector<world::Entity> joints;
    std::vector<world::Entity> bones;
    std::shared_ptr<Skeleton> skeleton;
};

/// Places `skeleton` in its rest pose: each joint at its origin in its parent bone's space, the roots' in `parent`'s
/// space (world space for none), and each bone in its joint, moved by the joint's rest state. Each is owned by the
/// entity whose space it is in.
Result<SpawnedSkeleton, std::string> spawnSkeleton(world::World &world, const SkeletonAsset &skeleton,
                                                   world::Entity parent = world::Entity{});

/// `animation` with each channel bound to the bone `resolver` names in each of `skeletons`; a channel no skeleton has
/// a bone for stays unbound.
AnimationClip bindAnimation(const AnimationAsset &animation, const std::vector<std::shared_ptr<Skeleton>> &skeletons,
                            const JointNameResolver &resolver = {});

/// The records a prefab's renderers draw: by asset id, and by node and renderer index for the renderers at a
/// deformable's node, whose DeformedMesh records hold their meshes as the deformable's derived asset embeds them.
struct SpawnedResources {
    std::unordered_map<std::string, world::Entity> meshes;
    std::map<std::pair<usize, usize>, world::Entity> deformed;
    std::unordered_map<std::string, world::Entity> materials;
    /// A material record every section draws instead, when given; `materials` is then unused.
    Option<world::Entity> material;
};

/// A mesh record per mesh `prefab`'s renderers name, a DeformedMesh record per renderer at a deformable's node instead,
/// and a material record per instance they or their meshes name, owned by `owner`; unowned for none. A given `material`
/// record is drawn by every section instead, so no material record is made.
Result<SpawnedResources, std::string> spawnResources(world::World &world, const PrefabAsset &prefab,
                                                     world::Entity owner, Option<world::Entity> material = none);
/// `resources` with each material record that a renderer of `prefab`'s nodes named `node` draws replaced by a new
/// record owned by `owner` (unowned for none), whose instance derives from the replaced one's with `overrides`
/// (`render::material::deriveContent`), such as `{"params": {"base_color": [r, g, b, a]}}`. The meshes and the other
/// materials stay shared, so prefabs spawned with either draw the same geometry; destroy what `owner` owns rather than
/// `destroyResources` of the result. An error if no node is named `node` or `resources` replace every material.
Result<SpawnedResources, std::string> deriveMaterials(world::World &world, const PrefabAsset &prefab,
                                                      const SpawnedResources &resources, std::string_view node,
                                                      const nlohmann::json &overrides, world::Entity owner);

/// What `spawn` placed: an entity per node, in node order, the prefab's skeletons in its order, its animations bound
/// to them, and the records its renderers draw.
struct SpawnedPrefab {
    std::vector<world::Entity> nodes;
    std::vector<SpawnedSkeleton> skeletons;
    std::vector<AnimationClip> clips;
    SpawnedResources resources;

    /// The skeletons as `SkinAnimationSystem` and `bindAnimation` take them, which the clips' joint indices index.
    std::vector<std::shared_ptr<Skeleton>> kinematicSkeletons() const;
};

/// Places `prefab` in `world`: its nodes and skeletons with their names and transforms, each owned by what it is
/// attached to, and per renderer an entity at its node, owned by it, with a `MeshRenderer` naming `resources` and, for
/// a skinned mesh with a skeleton, its `Skin`, or, at a deformable's node, the `Deformation` of the deformable's
/// particles at rest and `DeformedBy` the node. What is attached to the prefab's parent sits in `parent`'s space and is
/// owned by it; in world space for none. The prefab's assets load through the `AssetService`. A skinned mesh binds its
/// bones by name, and one whose skeleton lacks some fails, naming them; nothing is placed when spawning fails.
Result<SpawnedPrefab, std::string> spawn(world::World &world, const PrefabAsset &prefab,
                                         const SpawnedResources &resources, world::Entity parent = world::Entity{});

/// Places `prefab` with records of its own, owned by `parent`; unowned for none.
Result<SpawnedPrefab, std::string> spawn(world::World &world, const PrefabAsset &prefab,
                                         world::Entity parent = world::Entity{});

/// Destroys what `spawn` placed of `prefab`: what it attached to the prefab's parent, which owns the rest.
void despawn(world::World &world, const PrefabAsset &prefab, const SpawnedPrefab &spawned);
/// Destroys the records `spawnResources` made.
void destroyResources(world::World &world, const SpawnedResources &resources);

/// The bounds of what `prefab` draws in its rest pose, in the space of its parent; empty if it draws nothing.
Result<geometry::AxisAlignedBound3f, std::string> restBounds(const PrefabAsset &prefab);

} // namespace vernon

#endif
