#include "asset_bootstrap.h"

#include "env.h"
#include "render/asset/render_asset_provider.h"

namespace vernon {

Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig() {
    asset::AssetServiceConfig config;
    auto render_providers = render::addRenderAssetProviders(config);
    if (!render_providers) {
        return Err(std::move(render_providers).unwrap_err());
    }
    config.mounts.emplace_back(vernon_base_dir + "assets/builtin/");
    return Ok(std::move(config));
}

} // namespace vernon
