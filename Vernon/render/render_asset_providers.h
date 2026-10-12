#ifndef VERNON_RENDER_ASSET_PROVIDERS_H
#define VERNON_RENDER_ASSET_PROVIDERS_H

#include "asset/asset_service.h"

namespace vernon::render {

Result<Unit, std::string> addRenderAssetProviders(asset::AssetServiceConfig &config);

} // namespace vernon::render

#endif
