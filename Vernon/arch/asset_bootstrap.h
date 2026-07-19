#ifndef VERNON_ASSET_BOOTSTRAP_H
#define VERNON_ASSET_BOOTSTRAP_H

#include "asset/asset_service.h"

namespace vernon {

Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig();

} // namespace vernon

#endif
