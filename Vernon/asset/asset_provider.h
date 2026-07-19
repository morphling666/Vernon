#ifndef VERNON_ASSET_PROVIDER_H
#define VERNON_ASSET_PROVIDER_H

#include "asset/asset_handle.h"

#include <filesystem>
#include <typeindex>

namespace vernon::asset {

class IAssetProvider {
public:
    virtual std::type_index assetType() const = 0;
    virtual Result<Unit, std::string> initialize() { return Ok(unit); }
    virtual Result<Unit, std::string> mount(const std::filesystem::path &asset_root) = 0;
    virtual Result<Unit, std::string> validate() const = 0;
    virtual void clear() {}
    virtual void shutdown() {}
    virtual ~IAssetProvider() = default;
};

template <typename T> class TypedAssetProvider : public IAssetProvider {
public:
    using AssetType = T;

    std::type_index assetType() const final { return std::type_index(typeid(T)); }
    virtual Result<AssetHandle<T>, std::string> load(const AssetId &asset_id, const AssetLoadOptions &options) = 0;
};

} // namespace vernon::asset

#endif
