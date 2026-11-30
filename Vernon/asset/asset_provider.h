#ifndef VERNON_ASSET_PROVIDER_H
#define VERNON_ASSET_PROVIDER_H

#include "asset/asset_handle.h"

#include "utils/type_key.h"

#include <filesystem>

namespace vernon::asset {

class IAssetProvider {
public:
    virtual utils::TypeKey assetType() const = 0;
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

    utils::TypeKey assetType() const final { return utils::typeKey<T>(); }
    virtual Result<AssetHandle<T>, std::string> load(const AssetId &asset_id) = 0;
};

} // namespace vernon::asset

#endif
