#include "scene/imported_scene.h"

#include "scene/render_records.h"
#include "world/name.h"
#include "world/owned_by.h"

#include <algorithm>

namespace vernon {

SpaceTransform ImportedScene::rootFromLocal(usize node) const {
    SpaceTransform transform = nodes[node].parent_from_local;
    for (Option<usize> parent = nodes[node].parent; parent; parent = nodes[*parent].parent) {
        transform = utils::compose(nodes[*parent].parent_from_local, transform);
    }
    return transform;
}

world::Entity spawnPart(world::World &world, std::string name, world::Entity parent, SpaceTransform parent_from_local) {
    const world::Entity entity = world.create();
    world.set(entity, world::Name{std::move(name)}).expect("a created entity is alive");
    if (parent.valid()) {
        world.set(entity, world::OwnedBy{parent}).expect("a new part's owner is alive");
    }
    world.set(entity, ParentFromLocal{parent, std::move(parent_from_local)}).expect("a new part's parent is alive");
    return entity;
}

Result<SpawnedResources, std::string> spawnResources(world::World &world, const ImportedScene &scene,
                                                     world::Entity owner) {
    if (owner.valid() && !world.alive(owner)) {
        return Err("the owner " + world::describe(owner) + " of a scene's resources is not alive");
    }
    if (std::find(scene.materials.begin(), scene.materials.end(), nullptr) != scene.materials.end()) {
        return Err(std::string("an imported scene has a null material"));
    }
    SpawnedResources spawned;
    for (const ImportedGeometry &mesh : scene.meshes) {
        spawned.meshes.push_back(
            Mesh::spawn(world, mesh.name, owner, mesh.geometry).expect("the owner is alive").entity());
    }
    for (usize index = 0; index < scene.materials.size(); ++index) {
        spawned.materials.push_back(
            Material::spawn(world, "material " + std::to_string(index), owner, scene.materials[index])
                .expect("the owner is alive and the material is not null")
                .entity());
    }
    return Ok(std::move(spawned));
}

Result<SpawnedScene, std::string> spawn(world::World &world, const ImportedScene &scene, world::Entity parent) {
    auto resources = spawnResources(world, scene, parent);
    if (!resources) {
        return Err(std::move(resources).unwrap_err());
    }
    auto spawned = spawn(world, scene, resources.unwrap(), parent);
    if (!spawned) {
        for (const auto *records : {&resources.unwrap().meshes, &resources.unwrap().materials}) {
            for (const world::Entity record : *records) {
                world.destroy(record).expect("a scene's records live until its spawn returns");
            }
        }
    }
    return spawned;
}

Result<SpawnedScene, std::string> spawn(world::World &world, const ImportedScene &scene,
                                        const SpawnedResources &resources, world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return Err("the parent " + world::describe(parent) + " of a spawned scene is not alive");
    }
    for (const ImportedNode &node : scene.nodes) {
        for (const ImportedRenderer &renderer : node.renderers) {
            const bool materials_exist =
                std::all_of(renderer.materials.begin(), renderer.materials.end(),
                            [&](const auto &slot) { return slot.second < resources.materials.size(); });
            if (renderer.mesh >= resources.meshes.size() || !materials_exist) {
                return Err("renderer '" + renderer.name + "' names a mesh or material without a record");
            }
        }
    }
    SpawnedScene spawned;
    for (const ImportedNode &node : scene.nodes) {
        spawned.nodes.push_back(
            spawnPart(world, node.name, node.parent ? spawned.nodes[*node.parent] : parent, node.parent_from_local));
    }
    for (usize index = 0; index < scene.nodes.size(); ++index) {
        for (const ImportedRenderer &renderer : scene.nodes[index].renderers) {
            const world::Entity drawn = spawnPart(world, renderer.name, spawned.nodes[index], {});
            MeshRenderer drawing{resources.meshes[renderer.mesh], {}};
            for (const auto &[slot, material] : renderer.materials) {
                drawing.materials.emplace(slot, resources.materials[material]);
            }
            world.set(drawn, std::move(drawing)).expect("a new part is alive");
            if (renderer.skin) {
                const ImportedSkin &imported = scene.skins[*renderer.skin];
                Skin skin;
                for (const usize joint : imported.joints) {
                    skin.joints.push_back(spawned.nodes[joint]);
                }
                skin.inverse_binds = imported.inverse_binds;
                world.set(drawn, std::move(skin)).expect("a new part is alive");
            }
        }
    }
    for (const ImportedSkeleton &imported : scene.skeletons) {
        std::vector<Skeleton::Joint> joints;
        for (const ImportedSkeleton::Joint &joint : imported.joints) {
            joints.push_back({scene.nodes[joint.node].name, spawned.nodes[joint.node], joint.parent});
        }
        auto skeleton = std::make_shared<Skeleton>();
        auto built = skeleton->build(world, joints);
        if (!built) {
            return Err(std::move(built).unwrap_err());
        }
        spawned.skeletons.push_back(std::move(skeleton));
    }
    spawned.clips = bindClips(scene, spawned.skeletons);
    return Ok(std::move(spawned));
}

std::vector<AnimationClip> bindClips(const ImportedScene &scene,
                                     const std::vector<std::shared_ptr<Skeleton>> &skeletons,
                                     const JointNameResolver &resolver) {
    std::vector<AnimationClip> clips;
    for (const ImportedClip &imported : scene.clips) {
        AnimationClip &clip = clips.emplace_back();
        clip.name = imported.name;
        for (const ImportedClip::Channel &channel : imported.channels) {
            KeyFrame key_frame = channel.key_frame;
            for (i32 skeleton = 0; skeleton < static_cast<i32>(skeletons.size()); ++skeleton) {
                const int joint = resolver.resolve(scene.nodes[channel.node].name, *skeletons[skeleton]);
                if (joint != -1) {
                    key_frame.joint_index[skeleton] = joint;
                }
            }
            clip.key_frames.push_back(std::move(key_frame));
        }
    }
    return clips;
}

} // namespace vernon
