#include "model/model.h"

#include "asset/asset_service.h"
#include "model/deformable_mesh.h"
#include "model/mesh_build.h"
#include "physics/deformable_derivation.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "scene/render_records.h"
#include "utils/format.hpp"

#include <algorithm>
#include <array>
#include <set>
#include <utility>

namespace vernon {

using render::material::MaterialInstance;
using render::material::MaterialTexture;

namespace {

/// The instance each slot of `mesh` draws under `renderer`.
std::map<u32, asset::AssetId> slotMaterials(const MeshAsset &mesh, const PrefabAsset::Renderer &renderer) {
    std::map<u32, asset::AssetId> materials = mesh.materials;
    for (const auto &[slot, material] : renderer.materials) {
        materials.insert_or_assign(slot, material);
    }
    return materials;
}

using MeshHandles = std::unordered_map<std::string, asset::AssetHandle<MeshAsset>>;

Result<MeshHandles, std::string> loadMeshes(const PrefabAsset &prefab) {
    MeshHandles meshes;
    for (const PrefabAsset::Node &node : prefab.nodes) {
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            if (meshes.count(renderer.mesh.string()) != 0) {
                continue;
            }
            auto mesh = asset::AssetService::load<MeshAsset>(renderer.mesh);
            if (!mesh) {
                return Err("renderer '" + renderer.name + "': " + mesh.unwrap_err());
            }
            meshes.emplace(renderer.mesh.string(), std::move(mesh).unwrap());
        }
    }
    return Ok(std::move(meshes));
}

using DerivedHandles = std::map<usize, asset::AssetHandle<physics::DerivedDeformableAsset>>;

/// The derived asset of each of `prefab`'s deformables by its node, which embeds a mesh per renderer at the node.
Result<DerivedHandles, std::string> loadDerived(const PrefabAsset &prefab) {
    DerivedHandles derived;
    for (const PrefabAsset::Deformable &deformable : prefab.deformables) {
        auto loaded = asset::AssetService::load<physics::DerivedDeformableAsset>(deformable.derived);
        if (!loaded) {
            return Err("deformable " + deformable.name + ": " + loaded.unwrap_err());
        }
        const usize renderers = prefab.nodes[deformable.node].renderers.size();
        if (loaded.unwrap()->embeddings.size() != renderers) {
            return Err(utils::format("deformable {}: its derived data embeds {} renderers, not the {} at its node; "
                                     "cook it again",
                                     deformable.name, loaded.unwrap()->embeddings.size(), renderers));
        }
        derived.emplace(deformable.node, std::move(loaded).unwrap());
    }
    return Ok(std::move(derived));
}

/// The assets a prefab uses, loaded before anything is placed so a missing one places nothing.
struct LoadedPrefab {
    MeshHandles meshes;
    std::vector<asset::AssetHandle<SkeletonAsset>> skeletons;
    std::vector<asset::AssetHandle<AnimationAsset>> animations;
};

Result<LoadedPrefab, std::string> loadPrefab(const PrefabAsset &prefab) {
    if (auto valid = prefab.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    LoadedPrefab loaded;
    auto meshes = loadMeshes(prefab);
    if (!meshes) {
        return Err(std::move(meshes).unwrap_err());
    }
    loaded.meshes = std::move(meshes).unwrap();
    for (const PrefabAsset::Skeleton &skeleton : prefab.skeletons) {
        auto asset = asset::AssetService::load<SkeletonAsset>(skeleton.skeleton);
        if (!asset) {
            return Err(std::move(asset).unwrap_err());
        }
        loaded.skeletons.push_back(std::move(asset).unwrap());
    }
    for (const asset::AssetId &animation : prefab.animations) {
        auto asset = asset::AssetService::load<AnimationAsset>(animation);
        if (!asset) {
            return Err(std::move(asset).unwrap_err());
        }
        loaded.animations.push_back(std::move(asset).unwrap());
    }
    return Ok(std::move(loaded));
}

/// The index of the bone `bone` names in its skeleton.
Result<usize, std::string> boneOf(const LoadedPrefab &loaded, const PrefabAsset::Bone &bone) {
    const asset::AssetHandle<SkeletonAsset> &skeleton = loaded.skeletons[bone.skeleton];
    if (auto found = skeleton->find(bone.bone)) {
        return Ok(*found);
    }
    return Err("skeleton " + skeleton.id().string() + " has no bone '" + bone.bone + "'");
}

/// The skeleton's index of each bone `skin` names; every one must exist.
Result<std::vector<usize>, std::string> skinBones(const MeshSkin &skin, const asset::AssetId &mesh,
                                                  const asset::AssetHandle<SkeletonAsset> &skeleton) {
    std::vector<usize> bones;
    std::string missing;
    for (const std::string &name : skin.bones) {
        if (auto found = skeleton->find(name)) {
            bones.push_back(*found);
        } else {
            missing += (missing.empty() ? "'" : ", '") + name + "'";
        }
    }
    if (!missing.empty()) {
        return Err(mesh.string() + " is bound to " + skeleton.id().string() + ", which lacks its bones " + missing);
    }
    return Ok(std::move(bones));
}

SpaceTransform identity() { return utils::RigidTransform<f64, 3>{}; }

} // namespace

Result<MaterialTexture, std::string> resolveTexture(const ImportedTexture &texture) {
    if (const auto *id = std::get_if<asset::AssetId>(&texture.source)) {
        return Ok(MaterialTexture{*id, texture.sampler});
    }
    auto provider = asset::AssetService::provider<render::Texture2DProvider>();
    if (!provider) {
        return Err("cannot import " + texture.describe() + ": " + provider.unwrap_err());
    }
    render::Texture2DProvider &textures = provider.unwrap().get();
    Result<asset::AssetHandle<render::Texture2D>, std::string> imported = Err(std::string("the image is null"));
    if (const auto *path = std::get_if<std::filesystem::path>(&texture.source)) {
        imported = textures.import(*path, texture.sampler, texture.options);
    } else if (const auto &image = std::get<ImportedTexture::EncodedImage>(texture.source)) {
        imported = textures.import(image->data(), image->size(), texture.sampler, texture.options);
    }
    if (!imported) {
        return Err("cannot import " + texture.describe() + ": " + imported.unwrap_err());
    }
    return Ok(MaterialTexture{imported.unwrap().id(), texture.sampler});
}

Result<render::material::LitMaterialDesc, std::string> resolveMaterial(const ImportedMaterial &material,
                                                                       const TextureResolver &resolve) {
    render::material::LitMaterialDesc desc = material.desc;
    const std::array<std::pair<const Option<ImportedTexture> *, Option<MaterialTexture> *>, 5> maps{{
        {&material.maps.base_color, &desc.base_color_map},
        {&material.maps.metallic_roughness, &desc.metallic_roughness_map},
        {&material.maps.normal, &desc.normal_map},
        {&material.maps.occlusion, &desc.occlusion_map},
        {&material.maps.emissive, &desc.emissive_map},
    }};
    for (const auto &[imported, map] : maps) {
        *map = none;
        if (!imported->has_value()) {
            continue;
        }
        auto resolved = resolve(**imported);
        if (!resolved) {
            return Err("material '" + material.name + "': " + resolved.unwrap_err());
        }
        *map = std::move(resolved).unwrap();
    }
    return Ok(std::move(desc));
}

Result<MaterialInstance, std::string> buildMaterial(const ImportedMaterial &material) {
    auto desc = resolveMaterial(material, resolveTexture);
    if (!desc) {
        return Err(std::move(desc).unwrap_err());
    }
    auto built = render::material::makeLitMaterial(desc.unwrap());
    if (!built) {
        return Err("material '" + material.name + "': " + built.unwrap_err());
    }
    return built;
}

Result<SpawnedSkeleton, std::string> spawnSkeleton(world::World &world, const SkeletonAsset &skeleton,
                                                   world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return Err("the parent " + world::describe(parent) + " of a spawned skeleton is not alive");
    }
    if (auto valid = skeleton.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    SpawnedSkeleton spawned;
    std::vector<Skeleton::Joint> joints;
    for (usize index = 0; index < skeleton.bones.size(); ++index) {
        const SkeletonAsset::Bone &bone = skeleton.bones[index];
        const SkeletonAsset::Joint &joint = skeleton.joints[index];
        spawned.joints.push_back(spawnPart(world, joint.name, bone.parent ? spawned.bones[*bone.parent] : parent,
                                           skeleton.jointOrigin(index)));
        const SpaceTransform rest = joint.type == JointType::Affine ? bone.parent_from_local : identity();
        spawned.bones.push_back(spawnPart(world, bone.name, spawned.joints.back(), rest));
        joints.push_back({joint.name, spawned.bones.back(), bone.parent});
    }
    spawned.skeleton = std::make_shared<Skeleton>();
    if (auto built = spawned.skeleton->build(world, joints); !built) {
        for (usize index = 0; index < skeleton.bones.size(); ++index) {
            if (!skeleton.bones[index].parent) {
                world.destroy(spawned.joints[index]).expect("a skeleton's joints live until its spawn returns");
            }
        }
        return Err(std::move(built).unwrap_err());
    }
    return Ok(std::move(spawned));
}

AnimationClip bindAnimation(const AnimationAsset &animation, const std::vector<std::shared_ptr<Skeleton>> &skeletons,
                            const JointNameResolver &resolver) {
    AnimationClip clip;
    clip.name = animation.name;
    for (const AnimationAsset::Channel &channel : animation.channels) {
        KeyFrame key_frame = channel.key_frame;
        for (i32 skeleton = 0; skeleton < static_cast<i32>(skeletons.size()); ++skeleton) {
            const int joint = resolver.resolve(channel.joint, *skeletons[skeleton]);
            if (joint != -1) {
                key_frame.joint_index[skeleton] = joint;
            }
        }
        clip.key_frames.push_back(std::move(key_frame));
    }
    return clip;
}

Result<SpawnedResources, std::string> spawnResources(world::World &world, const PrefabAsset &prefab,
                                                     world::Entity owner, Option<world::Entity> material) {
    if (owner.valid() && !world.alive(owner)) {
        return Err("the owner " + world::describe(owner) + " of a prefab's records is not alive");
    }
    if (material && !Material::cast(world, *material)) {
        return Err("the material " + world::describe(*material) + " that replaces a prefab's is no material record");
    }
    if (auto valid = prefab.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    auto meshes = loadMeshes(prefab);
    if (!meshes) {
        return Err(std::move(meshes).unwrap_err());
    }
    std::map<std::string, MaterialRef> instances;
    for (const PrefabAsset::Node &node : prefab.nodes) {
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            const std::map<u32, asset::AssetId> slots =
                material ? std::map<u32, asset::AssetId>{}
                         : slotMaterials(*meshes.unwrap().at(renderer.mesh.string()), renderer);
            for (const auto &[slot, id] : slots) {
                if (instances.count(id.string()) != 0) {
                    continue;
                }
                auto instance = asset::AssetService::load<MaterialInstance>(id);
                if (!instance) {
                    return Err("renderer '" + renderer.name + "' slot " + std::to_string(slot) + ": " +
                               instance.unwrap_err());
                }
                instances.emplace(id.string(), instance.unwrap().shared());
            }
        }
    }
    auto derived = loadDerived(prefab);
    if (!derived) {
        return Err(std::move(derived).unwrap_err());
    }
    std::set<std::string> drawn_static;
    std::map<std::pair<usize, usize>, render::Geometry> deformed;
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        const std::vector<PrefabAsset::Renderer> &renderers = prefab.nodes[index].renderers;
        const auto carried = derived.unwrap().find(index);
        for (usize slot = 0; slot < renderers.size(); ++slot) {
            const PrefabAsset::Renderer &renderer = renderers[slot];
            if (carried == derived.unwrap().end()) {
                drawn_static.insert(renderer.mesh.string());
                continue;
            }
            const std::shared_ptr<const geometry::SurfaceMesh> surface =
                render::geometryMesh(meshes.unwrap().at(renderer.mesh.string())->geometry);
            if (surface == nullptr) {
                return Err("renderer '" + renderer.name + "' draws " + renderer.mesh.string() +
                           ", which is not made of a surface mesh a deformable carries");
            }
            auto geometry = buildDeformedGeometry(*surface, carried->second->embeddings[slot]);
            if (!geometry) {
                return Err("renderer '" + renderer.name + "': " + geometry.unwrap_err());
            }
            deformed.emplace(std::make_pair(index, slot), std::move(geometry).unwrap());
        }
    }
    SpawnedResources spawned;
    spawned.material = material;
    for (const auto &[id, mesh] : meshes.unwrap()) {
        if (drawn_static.count(id) != 0) {
            spawned.meshes.emplace(id,
                                   Mesh::spawn(world, id, owner, mesh->geometry).expect("the owner is alive").entity());
        }
    }
    for (auto &[at, geometry] : deformed) {
        const std::string &id = prefab.nodes[at.first].renderers[at.second].mesh.string();
        spawned.deformed.emplace(
            at, Mesh::spawn(world, id, owner, std::move(geometry)).expect("the owner is alive").entity());
    }
    for (const auto &[id, instance] : instances) {
        spawned.materials.emplace(id, Material::spawn(world, id, owner, instance)
                                          .expect("the owner is alive and the instance is not null")
                                          .entity());
    }
    return Ok(std::move(spawned));
}

Result<SpawnedResources, std::string> deriveMaterials(world::World &world, const PrefabAsset &prefab,
                                                      const SpawnedResources &resources, std::string_view node,
                                                      const nlohmann::json &overrides, world::Entity owner) {
    if (owner.valid() && !world.alive(owner)) {
        return Err("the owner " + world::describe(owner) + " of derived material records is not alive");
    }
    if (resources.material) {
        return Err(std::string("resources drawing one material everywhere have no records per instance to derive"));
    }
    auto meshes = loadMeshes(prefab);
    if (!meshes) {
        return Err(std::move(meshes).unwrap_err());
    }
    std::set<std::string> drawn;
    bool named = false;
    for (const PrefabAsset::Node &candidate : prefab.nodes) {
        if (candidate.name != node) {
            continue;
        }
        named = true;
        for (const PrefabAsset::Renderer &renderer : candidate.renderers) {
            for (const auto &[slot, id] : slotMaterials(*meshes.unwrap().at(renderer.mesh.string()), renderer)) {
                drawn.insert(id.string());
            }
        }
    }
    if (!named) {
        return Err("the prefab has no node named '" + std::string(node) + "'");
    }
    SpawnedResources derived = resources;
    for (const std::string &id : drawn) {
        const auto record = resources.materials.find(id);
        if (record == resources.materials.end()) {
            return Err("material " + id + " has no record");
        }
        auto base = Material::cast(world, record->second);
        if (!base) {
            return Err(std::move(base).unwrap_err());
        }
        auto instance = render::material::deriveContent(*base.unwrap().instance(), overrides);
        if (!instance) {
            return Err(std::move(instance).unwrap_err());
        }
        derived.materials[id] =
            Material::spawn(world, id, owner, std::make_shared<const MaterialInstance>(std::move(instance).unwrap()))
                .expect("the owner is alive and the instance is not null")
                .entity();
    }
    return Ok(std::move(derived));
}

std::vector<std::shared_ptr<Skeleton>> SpawnedPrefab::kinematicSkeletons() const {
    std::vector<std::shared_ptr<Skeleton>> kinematic;
    for (const SpawnedSkeleton &spawned : skeletons) {
        kinematic.push_back(spawned.skeleton);
    }
    return kinematic;
}

Result<SpawnedPrefab, std::string> spawn(world::World &world, const PrefabAsset &prefab, world::Entity parent) {
    auto resources = spawnResources(world, prefab, parent);
    if (!resources) {
        return Err(std::move(resources).unwrap_err());
    }
    auto spawned = spawn(world, prefab, resources.unwrap(), parent);
    if (!spawned) {
        destroyResources(world, resources.unwrap());
    }
    return spawned;
}

void despawn(world::World &world, const PrefabAsset &prefab, const SpawnedPrefab &spawned) {
    // Roots are gathered before any is destroyed, which destroys what it owns.
    std::vector<world::Entity> roots;
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        if (std::holds_alternative<std::monostate>(prefab.nodes[index].parent)) {
            roots.push_back(spawned.nodes[index]);
        }
    }
    for (usize index = 0; index < prefab.skeletons.size(); ++index) {
        if (prefab.skeletons[index].node) {
            continue;
        }
        const SpawnedSkeleton &skeleton = spawned.skeletons[index];
        for (const world::Entity joint : skeleton.joints) {
            const auto local = world.get<ParentFromLocal>(joint);
            const world::Entity in = local ? local->get().parent : world::Entity{};
            if (std::find(skeleton.bones.begin(), skeleton.bones.end(), in) == skeleton.bones.end()) {
                roots.push_back(joint);
            }
        }
    }
    for (const world::Entity root : roots) {
        world.destroy(root).expect("a spawned prefab's roots are alive");
    }
}

void destroyResources(world::World &world, const SpawnedResources &resources) {
    for (const auto *records : {&resources.meshes, &resources.materials}) {
        for (const auto &[id, record] : *records) {
            world.destroy(record).expect("a prefab's records are alive");
        }
    }
    for (const auto &[at, record] : resources.deformed) {
        world.destroy(record).expect("a prefab's records are alive");
    }
}

Result<SpawnedPrefab, std::string> spawn(world::World &world, const PrefabAsset &prefab,
                                         const SpawnedResources &resources, world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return Err("the parent " + world::describe(parent) + " of a spawned prefab is not alive");
    }
    auto loading = loadPrefab(prefab);
    if (!loading) {
        return Err(std::move(loading).unwrap_err());
    }
    const LoadedPrefab &loaded = loading.unwrap();
    auto derived = loadDerived(prefab);
    if (!derived) {
        return Err(std::move(derived).unwrap_err());
    }

    // Everything that can fail is resolved first, so a failed spawn places nothing.
    struct Drawn {
        usize node;
        const PrefabAsset::Renderer *renderer;
        MeshRenderer drawing;
        const MeshSkin *skin;
        std::vector<usize> skin_bones;
        /// The deformable's particles at rest in its node's space, for a renderer at a deformable's node.
        std::shared_ptr<const render::DeformedPose> rest;
    };
    std::vector<Drawn> drawn;
    std::vector<Option<usize>> attached_bone(prefab.nodes.size());
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        const PrefabAsset::Node &node = prefab.nodes[index];
        if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            auto found = boneOf(loaded, *bone);
            if (!found) {
                return Err("node '" + node.name + "': " + found.unwrap_err());
            }
            attached_bone[index] = found.unwrap();
        }
        const auto carried = derived.unwrap().find(index);
        std::shared_ptr<const render::DeformedPose> rest;
        if (carried != derived.unwrap().end()) {
            std::vector<Eigen::Vector3f> particles;
            particles.reserve(carried->second->rest.size());
            for (const Eigen::Vector3d &point : carried->second->rest) {
                particles.push_back(point.cast<f32>());
            }
            rest = std::make_shared<const render::DeformedPose>(std::move(particles));
        }
        for (usize slot = 0; slot < node.renderers.size(); ++slot) {
            const PrefabAsset::Renderer &renderer = node.renderers[slot];
            const asset::AssetHandle<MeshAsset> &mesh = loaded.meshes.at(renderer.mesh.string());
            Option<world::Entity> record;
            if (rest != nullptr) {
                if (const auto found = resources.deformed.find({index, slot}); found != resources.deformed.end()) {
                    record = found->second;
                }
            } else if (const auto found = resources.meshes.find(renderer.mesh.string());
                       found != resources.meshes.end()) {
                record = found->second;
            }
            if (!record) {
                return Err("renderer '" + renderer.name + "' draws " + renderer.mesh.string() +
                           (rest != nullptr ? " carried by a deformable" : "") + ", which has no record");
            }
            Drawn entry{index, &renderer, MeshRenderer{*record, {}}, nullptr, {}, rest};
            if (resources.material) {
                for (const render::GeometrySection &section : mesh->geometry.sections) {
                    entry.drawing.materials.emplace(section.slot, *resources.material);
                }
            } else {
                for (const auto &[slot, id] : slotMaterials(*mesh, renderer)) {
                    const auto material = resources.materials.find(id.string());
                    if (material == resources.materials.end()) {
                        return Err("renderer '" + renderer.name + "' draws " + id.string() + ", which has no record");
                    }
                    entry.drawing.materials.emplace(slot, material->second);
                }
            }
            if (renderer.skeleton) {
                if (!mesh->skin) {
                    return Err("renderer '" + renderer.name + "' poses " + renderer.mesh.string() +
                               " with a skeleton, but the mesh names no bones");
                }
                auto bones = skinBones(*mesh->skin, renderer.mesh, loaded.skeletons[*renderer.skeleton]);
                if (!bones) {
                    return Err("renderer '" + renderer.name + "': " + bones.unwrap_err());
                }
                entry.skin = &*mesh->skin;
                entry.skin_bones = std::move(bones).unwrap();
            }
            drawn.push_back(std::move(entry));
        }
    }

    SpawnedPrefab spawned;
    spawned.resources = resources;
    spawned.skeletons.resize(prefab.skeletons.size());
    std::vector<world::Entity> roots;
    const auto destroyRoots = [&] {
        for (const world::Entity root : roots) {
            world.destroy(root).expect("a prefab's roots live until its spawn returns");
        }
    };
    // Skeletons are placed as soon as what they are attached to is, which precedes every node attached to them.
    const auto spawnSkeletonsAt = [&](Option<usize> node) -> Result<Unit, std::string> {
        for (usize index = 0; index < prefab.skeletons.size(); ++index) {
            const Option<usize> &at = prefab.skeletons[index].node;
            if (at.has_value() != node.has_value() || (at && *at != *node)) {
                continue;
            }
            auto skeleton = spawnSkeleton(world, *loaded.skeletons[index], node ? spawned.nodes[*node] : parent);
            if (!skeleton) {
                return Err(std::move(skeleton).unwrap_err());
            }
            spawned.skeletons[index] = std::move(skeleton).unwrap();
            if (!node) {
                const SkeletonAsset &asset = *loaded.skeletons[index];
                for (usize bone = 0; bone < asset.bones.size(); ++bone) {
                    if (!asset.bones[bone].parent) {
                        roots.push_back(spawned.skeletons[index].joints[bone]);
                    }
                }
            }
        }
        return Ok(unit);
    };
    if (auto placed = spawnSkeletonsAt(none); !placed) {
        destroyRoots();
        return Err(std::move(placed).unwrap_err());
    }
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        const PrefabAsset::Node &node = prefab.nodes[index];
        world::Entity at = parent;
        if (const auto *parent_node = std::get_if<usize>(&node.parent)) {
            at = spawned.nodes[*parent_node];
        } else if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            at = spawned.skeletons[bone->skeleton].bones[*attached_bone[index]];
        }
        spawned.nodes.push_back(spawnPart(world, node.name, at, node.parent_from_local));
        if (std::holds_alternative<std::monostate>(node.parent)) {
            roots.push_back(spawned.nodes.back());
        }
        if (auto placed = spawnSkeletonsAt(index); !placed) {
            destroyRoots();
            return Err(std::move(placed).unwrap_err());
        }
    }
    for (Drawn &entry : drawn) {
        const world::Entity part = spawnPart(world, entry.renderer->name, spawned.nodes[entry.node], identity());
        world.set(part, std::move(entry.drawing)).expect("a new part is alive");
        if (entry.rest != nullptr) {
            world.set(part, Deformation{entry.rest}).expect("a new part is alive");
            world.set(part, DeformedBy{spawned.nodes[entry.node]}).expect("a new part's node is alive");
        }
        if (entry.skin != nullptr) {
            Skin skin;
            const SpawnedSkeleton &skeleton = spawned.skeletons[*entry.renderer->skeleton];
            for (const usize bone : entry.skin_bones) {
                skin.joints.push_back(skeleton.bones[bone]);
            }
            skin.inverse_binds = entry.skin->inverse_binds;
            world.set(part, std::move(skin)).expect("a new part is alive");
        }
    }
    const std::vector<std::shared_ptr<Skeleton>> skeletons = spawned.kinematicSkeletons();
    for (const asset::AssetHandle<AnimationAsset> &animation : loaded.animations) {
        spawned.clips.push_back(bindAnimation(*animation, skeletons));
    }
    return Ok(std::move(spawned));
}

Result<geometry::AxisAlignedBound3f, std::string> restBounds(const PrefabAsset &prefab) {
    auto loading = loadPrefab(prefab);
    if (!loading) {
        return Err(std::move(loading).unwrap_err());
    }
    const LoadedPrefab &loaded = loading.unwrap();
    std::vector<SpaceTransform> node_placement;
    std::vector<std::vector<SpaceTransform>> bone_placement(prefab.skeletons.size());
    const auto placeSkeletonsAt = [&](Option<usize> node) {
        for (usize index = 0; index < prefab.skeletons.size(); ++index) {
            const Option<usize> &at = prefab.skeletons[index].node;
            if (at.has_value() != node.has_value() || (at && *at != *node)) {
                continue;
            }
            const SpaceTransform anchor = node ? node_placement[*node] : identity();
            for (const SkeletonAsset::Bone &bone : loaded.skeletons[index]->bones) {
                bone_placement[index].push_back(
                    utils::compose(bone.parent ? bone_placement[index][*bone.parent] : anchor, bone.parent_from_local));
            }
        }
    };
    placeSkeletonsAt(none);
    geometry::AxisAlignedBound3f bounds;
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        const PrefabAsset::Node &node = prefab.nodes[index];
        SpaceTransform at = identity();
        if (const auto *parent = std::get_if<usize>(&node.parent)) {
            at = node_placement[*parent];
        } else if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            auto found = boneOf(loaded, *bone);
            if (!found) {
                return Err("node '" + node.name + "': " + found.unwrap_err());
            }
            at = bone_placement[bone->skeleton][found.unwrap()];
        }
        node_placement.push_back(utils::compose(at, node.parent_from_local));
        placeSkeletonsAt(index);
        const Eigen::Matrix4f placement = utils::matrix(node_placement.back()).cast<f32>();
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            const geometry::AxisAlignedBound3f &local = loaded.meshes.at(renderer.mesh.string())->geometry.bounds;
            if (local.valid()) {
                bounds.Union(local.getTransformed(placement));
            }
        }
    }
    return Ok(bounds);
}

} // namespace vernon
