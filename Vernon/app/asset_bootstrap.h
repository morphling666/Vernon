#ifndef VERNON_ASSET_BOOTSTRAP_H
#define VERNON_ASSET_BOOTSTRAP_H

#include "asset/asset_service.h"

namespace vernon {

// Authored built-ins come from the source tree and cooked built-ins from the build tree, which mirrors assets/builtin/;
// the built-in models are cooked into a root of their own.
std::vector<std::filesystem::path> engineBuiltinAssetRoots();

Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig();

/// The built-ins a simulation without a renderer loads: scenes, physics, materials and compute Programs. Graphics
/// Programs fail to load.
Result<asset::AssetServiceConfig, std::string> createSimulationAssetConfig();

} // namespace vernon

#endif
