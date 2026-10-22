#ifndef VERNON_SCENE_RENDER_COMPONENTS_H
#define VERNON_SCENE_RENDER_COMPONENTS_H

#include "render/material/asset/material_asset.h"
#include "scene/mesh_registry.h"
#include "world/entity.h"

#include <Eigen/Core>

#include <map>
#include <memory>
#include <vector>

namespace vernon {

using MaterialRef = std::shared_ptr<const render::material::MaterialInstance>;
/// Materials by material slot; a slot without one draws the default lit material.
using SlotMaterials = std::map<u32, MaterialRef>;

/// Draws a resource of `MeshRegistry` where the entity's `WorldFromLocal` places it, with a material per slot. An
/// unplaced entity draws nothing.
struct MeshRenderer {
    MeshHandle mesh;
    SlotMaterials materials;
};

/// Poses the entity's SkinnedMesh renderer: joint i moves the vertices it weights by its world transform times
/// `inverse_binds[i]`, the identity when the list is shorter. Without a skin the mesh shows its bind pose.
struct Skin {
    std::vector<world::Entity> joints;
    std::vector<Eigen::Matrix4d> inverse_binds;
};

/// Selects the proxies of the entity and of the entities it owns (`world::OwnedBy`), transitively.
struct Selected {};

} // namespace vernon

#endif
