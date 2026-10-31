#ifndef VERNON_GLTF_ADAPTOR_H
#define VERNON_GLTF_ADAPTOR_H

#include "gltf.h"
#include "model/import/imported_scene.h"
#include "render/material/asset/surface_material.h"
#include "render/texture/asset/texture_asset.h"

#include <unordered_map>

namespace vernon {

/// Reads a parsed glTF file into an `ImportedScene`: its scenes' nodes, meshes with their materials, skins, the
/// skeletons the skins move and the animations.
class GLTFImporter {
public:
    explicit GLTFImporter(const GLTFData &data) : data_(data) {}

    Result<ImportedScene, std::string> import() &&;

private:
    /// None for texture id -1, glTF's absent texture.
    Result<Option<ImportedTexture>, std::string> importTexture(int texture_id, render::TextureContent content);
    /// The index of the material in `ImportedScene::materials`; material id -1 gives glTF's default material.
    Result<usize, std::string> importMaterial(int material_id);
    /// A renderer drawing mesh `mesh_id`, a material slot per primitive. Nodes drawing one mesh share its import.
    Result<ImportedRenderer, std::string> importMesh(int mesh_id);
    Result<ImportedGeometry, std::string> importGeometry(int mesh_id);

    Result<Unit, std::string> importNode(int node_id, Option<usize> parent);
    Result<Unit, std::string> importSkins();
    void importSkeletons();
    Result<Unit, std::string> importClips();

    int findClosestCommonRoot(const std::vector<int> &joints) const;
    int findSkinRoot(int skin_idx) const;

    const GLTFData &data_;
    ImportedScene scene_;
    // {glTF material, imported material}
    std::unordered_map<int, usize> materials_;
    // {glTF image, its bytes}, for images a buffer holds
    std::unordered_map<int, ImportedTexture::EncodedImage> images_;
    // {glTF mesh, imported mesh}
    std::unordered_map<int, usize> meshes_;
    // {glTF node, imported node}
    std::unordered_map<int, usize> nodes_;
    // {glTF node, glTF parent node}
    std::unordered_map<int, int> node_parent_;
    // {glTF skin, imported skin}
    std::unordered_map<int, usize> skins_;
};

} // namespace vernon

#endif
