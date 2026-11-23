#include "asset_bootstrap.h"

#include "backends/runtime.h"
#include "env.h"
#include "model/model_asset_providers.h"
#include "physics/physics_assets.h"
#include "program/core/program_provider.h"
#include "render/material/asset/material_provider.h"
#include "render/render_asset_providers.h"

namespace vernon {

std::vector<std::filesystem::path> engineBuiltinAssetRoots() {
    return {
        vernon_base_dir + "assets/builtin/",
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

Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig() {
    asset::AssetServiceConfig config;
    auto render_providers = render::addRenderAssetProviders(config);
    if (!render_providers) {
        return Err(std::move(render_providers).unwrap_err());
    }
    auto program_providers =
        program::addProgramAssetProviders(config, []() -> Result<program::SharedProgramRuntime, std::string> {
            if (!backend::Runtime::initialized()) {
                return Err("Program graphics runtime is not initialized");
            }
            return Ok(backend::Runtime::programRuntimeState());
        });
    if (!program_providers) {
        return Err(std::move(program_providers).unwrap_err());
    }
    if (auto scene_providers = addSceneAssetProviders(config); !scene_providers) {
        return Err(std::move(scene_providers).unwrap_err());
    }
    if (auto physics_providers = physics::addPhysicsAssetProviders(config); !physics_providers) {
        return Err(std::move(physics_providers).unwrap_err());
    }
    config.mounts = engineBuiltinAssetRoots();
    return Ok(std::move(config));
}

Result<asset::AssetServiceConfig, std::string> createSimulationAssetConfig() {
    asset::AssetServiceConfig config;
    if (auto materials = render::material::addMaterialAssetProviders(config); !materials) {
        return Err(std::move(materials).unwrap_err());
    }
    auto program_providers =
        program::addProgramAssetProviders(config, []() -> Result<program::SharedProgramRuntime, std::string> {
            return Err("a simulation without a renderer has no graphics Program runtime");
        });
    if (!program_providers) {
        return Err(std::move(program_providers).unwrap_err());
    }
    if (auto scene_providers = addSceneAssetProviders(config); !scene_providers) {
        return Err(std::move(scene_providers).unwrap_err());
    }
    if (auto physics_providers = physics::addPhysicsAssetProviders(config); !physics_providers) {
        return Err(std::move(physics_providers).unwrap_err());
    }
    config.mounts = engineBuiltinAssetRoots();
    return Ok(std::move(config));
}

} // namespace vernon
