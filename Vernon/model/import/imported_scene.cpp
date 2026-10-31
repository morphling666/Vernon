#include "model/import/imported_scene.h"

#include "render/scene/mesh_geometry.h"
#include "world/name.h"
#include "world/owned_by.h"

#include <algorithm>

namespace vernon {

ImportedTexture ImportedTexture::file(std::filesystem::path path, render::TextureContent content) {
    return {std::move(path), {content, true}, {}};
}

std::string ImportedTexture::describe() const {
    if (const auto *id = std::get_if<asset::AssetId>(&source)) {
        return "texture " + id->string();
    }
    if (const auto *path = std::get_if<std::filesystem::path>(&source)) {
        return path->string();
    }
    return "an encoded image";
}

Result<Unit, std::string> ImportedScene::validate() const {
    for (const ImportedGeometry &mesh : meshes) {
        if (render::geometryMesh(mesh.geometry) == nullptr) {
            return Err("mesh '" + mesh.name + "' is not made of a surface mesh");
        }
    }
    for (usize index = 0; index < nodes.size(); ++index) {
        const ImportedNode &node = nodes[index];
        if (node.parent && *node.parent >= index) {
            return Err("node '" + node.name + "' does not follow its parent");
        }
        for (const ImportedRenderer &renderer : node.renderers) {
            const bool materials_exist = std::all_of(renderer.materials.begin(), renderer.materials.end(),
                                                     [&](const auto &slot) { return slot.second < materials.size(); });
            if (renderer.mesh >= meshes.size() || !materials_exist ||
                (renderer.skin && *renderer.skin >= skins.size())) {
                return Err("renderer '" + renderer.name + "' names a mesh, material or skin that does not exist");
            }
        }
    }
    const auto isNode = [&](usize node) { return node < nodes.size(); };
    for (const ImportedSkin &skin : skins) {
        if (!std::all_of(skin.joints.begin(), skin.joints.end(), isNode)) {
            return Err(std::string("a skin names a joint that is no node"));
        }
    }
    for (const ImportedSkeleton &skeleton : skeletons) {
        for (usize joint = 0; joint < skeleton.joints.size(); ++joint) {
            const ImportedSkeleton::Joint &entry = skeleton.joints[joint];
            if (!isNode(entry.node) || (entry.parent && *entry.parent >= joint)) {
                return Err(std::string("a skeleton joint is no node or does not follow its parent"));
            }
        }
    }
    for (const ImportedClip &clip : clips) {
        for (const ImportedClip::Channel &channel : clip.channels) {
            if (!isNode(channel.node)) {
                return Err("clip '" + clip.name + "' animates a node that does not exist");
            }
        }
    }
    return Ok(unit);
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

} // namespace vernon
