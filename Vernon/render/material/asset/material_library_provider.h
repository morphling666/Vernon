#ifndef VERNON_RENDER_MATERIAL_LIBRARY_PROVIDER_H
#define VERNON_RENDER_MATERIAL_LIBRARY_PROVIDER_H

#include "asset/asset_service.h"
#include "render/material/material.h"

#include <memory>
#include <unordered_map>

namespace vernon::render {

class MaterialProvider final : public asset::TypedAssetProvider<MaterialCOW> {
public:
    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &) override { return Ok(unit); }
    Result<asset::AssetHandle<MaterialCOW>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

    MaterialLibrary &library();

private:
    std::unique_ptr<MaterialLibrary> library_;
    std::unordered_map<std::string, std::shared_ptr<MaterialCOW>> resources_;
};

} // namespace vernon::render

#endif
