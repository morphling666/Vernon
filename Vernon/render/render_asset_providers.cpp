#include "render_asset_providers.h"

#include "backends/runtime.h"
#include "render/material/asset/material_library_provider.h"
#include "render/material/asset/material_provider.h"
#include "render/shader/asset/shader_provider.h"
#include "render/texture/asset/texture_asset_provider.h"

namespace vernon::render {

Result<Unit, std::string> addRenderAssetProviders(asset::AssetServiceConfig &config) {
    if (!backend::Runtime::initialized()) {
        return Err("Render asset providers require an initialized backend::Runtime");
    }
    config.addProvider<Texture2DProvider>(defaultResidentStorage(), defaultVirtualStorage());
    config.addProvider<Texture3DProvider>(defaultResidentStorage(), defaultVirtualStorage());
    config.addProvider<TextureCubeMapProvider>(defaultResidentStorage(), defaultVirtualStorage());
    config.addProvider<Texture2DArrayProvider>(defaultResidentStorage(), defaultVirtualStorage());
    config.addProvider<TextureCubeArrayProvider>(defaultResidentStorage(), defaultVirtualStorage());
    config.addProvider<ShaderProvider>();
    config.addProvider<MaterialProvider>();
    return material::addMaterialAssetProviders(config);
}

} // namespace vernon::render
