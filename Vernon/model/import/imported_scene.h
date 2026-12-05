#ifndef VERNON_SCENE_IMPORTED_SCENE_H
#define VERNON_SCENE_IMPORTED_SCENE_H

#include "animation/animation.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "render/material/asset/surface_material.h"
#include "render/texture/asset/texture_asset.h"
#include "scene/render_components.h"
#include "world/transform_hierarchy.h"
#include "world/world.h"

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace vernon {

/// A mesh of an imported scene as its file gives it, before `buildMesh` derives what drawing needs: it is the source
/// data a Layer 2 mesh keeps (assets/design.md, "Layer rule"), so derived corner normals, uv0 and tangents are
/// never part of it.
struct ImportedGeometry {
    std::string name;
    geometry::SurfaceMesh mesh;
};

/// An image a material samples: a cooked texture, an image file, or an encoded image such as one a glTF buffer holds.
struct ImportedTexture {
    using EncodedImage = std::shared_ptr<const std::vector<u8>>;

    std::variant<asset::AssetId, std::filesystem::path, EncodedImage> source;
    /// How an image file or encoded image becomes texels; a cooked texture was cooked with its own.
    render::TextureImportOptions options;
    render::SamplerDescriptor2D sampler;

    /// An image file whose rows run top to bottom, sampled with the default sampler.
    static ImportedTexture file(std::filesystem::path path, render::TextureContent content);

    /// The source for messages.
    std::string describe() const;
};

/// A metallic-roughness material whose maps are images not yet imported.
struct ImportedMaterial {
    struct Maps {
        Option<ImportedTexture> base_color;
        Option<ImportedTexture> metallic_roughness;
        Option<ImportedTexture> normal;
        Option<ImportedTexture> occlusion;
        Option<ImportedTexture> emissive;
    };

    std::string name;
    /// Everything but the maps, which `maps` replaces when the material is built.
    render::material::LitMaterialDesc desc;
    Maps maps;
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

/// A model file read independently of the object model it is placed in and of graphics; `splitScene` splits it into
/// model assets.
struct ImportedScene {
    std::vector<ImportedGeometry> meshes;
    std::vector<ImportedMaterial> materials;
    std::vector<ImportedNode> nodes;
    std::vector<ImportedSkin> skins;
    std::vector<ImportedSkeleton> skeletons;
    std::vector<ImportedClip> clips;

    /// Every index names an element that exists, every parent precedes its child, and every mesh is a mesh input.
    Result<Unit, std::string> validate() const;
};

/// An entity named `name` at `parent_from_local` in `parent`'s space, owned by `parent`; in world space for none.
/// `parent`, when given, must be alive.
world::Entity spawnPart(world::World &world, std::string name, world::Entity parent, SpaceTransform parent_from_local);

} // namespace vernon

#endif
