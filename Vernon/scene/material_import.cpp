#include "scene/material_import.h"

#include "asset/asset_service.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "utils/format.hpp"

namespace vernon {

render::material::MaterialTexture importedTexture(Result<asset::AssetHandle<render::Texture2D>, std::string> imported,
                                                  const render::SamplerDescriptor2D &sampler, std::string_view source) {
    if (!imported) {
        VERNON_PANIC("Failed to import texture '{}': {}", source, imported.unwrap_err());
    }
    return {imported.unwrap().id(), sampler};
}

render::material::MaterialTexture importTextureFile(const std::filesystem::path &path, render::TextureContent content) {
    auto provider = asset::AssetService::provider<render::Texture2DProvider>();
    if (!provider) {
        VERNON_PANIC("Failed to query Texture2DProvider: {}", provider.unwrap_err());
    }
    return importedTexture(provider.unwrap().get().import(path, {}, {content, true}), {}, path.string());
}

MaterialRef importedMaterial(Result<render::material::MaterialInstance, std::string> built, std::string_view source) {
    if (!built) {
        VERNON_PANIC("Failed to build material '{}': {}", source, built.unwrap_err());
    }
    return std::make_shared<const render::material::MaterialInstance>(std::move(built).unwrap());
}

} // namespace vernon
