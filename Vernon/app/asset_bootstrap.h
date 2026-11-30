#ifndef VERNON_ASSET_BOOTSTRAP_H
#define VERNON_ASSET_BOOTSTRAP_H

#include "asset/asset_service.h"

namespace vernon {

// Authored built-ins come from the source tree and cooked built-ins from the build tree, which mirrors assets/builtin/;
// the built-in models are cooked into a root of their own.
std::vector<std::filesystem::path> engineBuiltinAssetRoots();

/// The engine's providers over its built-in roots, with Programs on the process's devices (`backend::Runtime`). Made
/// after the graphics device, if the process has one: textures live on it, so a process without one serves none.
Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig();

} // namespace vernon

#endif
