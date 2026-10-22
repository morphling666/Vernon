#include "scene/imported_scene.h"

#include "world/name.h"
#include "world/owned_by.h"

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

Result<SpawnedScene, std::string> spawn(world::World &world, const ImportedScene &scene, world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return Err("the parent " + world::describe(parent) + " of a spawned scene is not alive");
    }
    SpawnedScene spawned;
    for (const ImportedNode &node : scene.nodes) {
        spawned.nodes.push_back(
            spawnPart(world, node.name, node.parent ? spawned.nodes[*node.parent] : parent, node.parent_from_local));
    }
    for (usize index = 0; index < scene.nodes.size(); ++index) {
        for (const ImportedRenderer &renderer : scene.nodes[index].renderers) {
            const world::Entity drawn = spawnPart(world, renderer.name, spawned.nodes[index], {});
            world.set(drawn, MeshRenderer{renderer.mesh, renderer.materials}).expect("a new part is alive");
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
