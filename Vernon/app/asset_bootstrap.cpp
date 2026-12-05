#include "asset_bootstrap.h"

#include "backends/runtime.h"
#include "env.h"
#include "model/asset_cook.h"
#include "model/model_asset_providers.h"
#include "physics/physics_assets.h"
#include "program/core/program_provider.h"
#include "render/material/asset/material_provider.h"
#include "render/render_asset_providers.h"

namespace vernon {

std::vector<std::filesystem::path> engineBuiltinAssetRoots(AssetLayout layout) {
    return {
        layout == AssetLayout::Packaged ? std::string(VERNON_COOKED_ASSET_DIR) + "builtin_documents/"
                                        : vernon_base_dir + "assets/builtin/",
        std::string(VERNON_COOKED_ASSET_DIR) + "builtin/",
        std::string(VERNON_COOKED_ASSET_DIR) + "builtin_models/",
#if defined(VERNON_COOKS_VULKAN_PROGRAMS)
        std::string(VERNON_COOKED_ASSET_DIR) + "vulkan/builtin/",
#endif
#if defined(VERNON_COOKS_DIRECTX_PROGRAMS)
        std::string(VERNON_COOKED_ASSET_DIR) + "directx/builtin/",
#endif
#if defined(VERNON_COOKS_METAL_PROGRAMS)
        std::string(VERNON_COOKED_ASSET_DIR) + "metal/builtin/",
#endif
#if defined(VERNON_HAS_CUDA_RUNTIME)
        std::string(VERNON_COOKED_ASSET_DIR) + "cuda/builtin/",
#endif
    };
}

Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig(AssetLayout layout) {
    asset::AssetServiceConfig config;
    auto render_providers = backend::Runtime::initialized() ? render::addRenderAssetProviders(config)
                                                            : render::material::addMaterialAssetProviders(config);
    if (!render_providers) {
        return Err(std::move(render_providers).unwrap_err());
    }
    if (auto program_providers = program::addProgramAssetProviders(config); !program_providers) {
        return Err(std::move(program_providers).unwrap_err());
    }
    if (auto scene_providers = addSceneAssetProviders(config); !scene_providers) {
        return Err(std::move(scene_providers).unwrap_err());
    }
    if (auto physics_providers = physics::addPhysicsAssetProviders(config); !physics_providers) {
        return Err(std::move(physics_providers).unwrap_err());
    }
    config.mounts = engineBuiltinAssetRoots(layout);
    return Ok(std::move(config));
}

Result<CookSummary, std::string> mountAuthoredRoots(const std::vector<std::filesystem::path> &roots,
                                                    const std::filesystem::path &derived) {
    auto summary = cookAssets(roots, derived, assetCookKinds());
    if (!summary) {
        return Err("cannot derive the assets of the authored roots: " + summary.unwrap_err());
    }
    // The derived root holds only cooked files and the authored roots only documents, so no id is declared twice.
    if (auto mounted = asset::AssetService::mount(derived); !mounted) {
        return Err(std::move(mounted).unwrap_err());
    }
    for (const std::filesystem::path &root : roots) {
        if (auto mounted = asset::AssetService::mount(root); !mounted) {
            return Err(std::move(mounted).unwrap_err());
        }
    }
    return summary;
}

Result<CookSummary, std::string>
reloadAuthoredRoots(const std::function<Result<asset::AssetServiceConfig, std::string>()> &config,
                    const std::vector<std::filesystem::path> &roots, const std::filesystem::path &derived) {
    auto made = config();
    if (!made) {
        return Err(std::move(made).unwrap_err());
    }
    asset::AssetService::destroy();
    if (auto initialized = asset::AssetService::init(std::move(made).unwrap()); !initialized) {
        return Err(std::move(initialized).unwrap_err());
    }
    return mountAuthoredRoots(roots, derived);
}

} // namespace vernon
