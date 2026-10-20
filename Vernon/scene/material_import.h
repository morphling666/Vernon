#ifndef VERNON_SCENE_MATERIAL_IMPORT_H
#define VERNON_SCENE_MATERIAL_IMPORT_H

#include "render/material/asset/surface_material.h"
#include "render/texture/asset/texture_asset.h"
#include "render/texture/texture.h"
#include "scene/component/mesh_component.h"

#include <filesystem>
#include <string_view>

namespace vernon {

/// Importers panic when a material they read cannot be built, as they do for its geometry.
render::material::MaterialTexture importedTexture(Result<asset::AssetHandle<render::Texture2D>, std::string> imported,
                                                  const render::SamplerDescriptor2D &sampler, std::string_view source);
/// Imports an image file whose rows run top to bottom, sampled with the default sampler.
render::material::MaterialTexture importTextureFile(const std::filesystem::path &path, render::TextureContent content);
MaterialRef importedMaterial(Result<render::material::MaterialInstance, std::string> built, std::string_view source);

} // namespace vernon

#endif
