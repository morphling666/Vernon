#ifndef VERNON_RENDER_ASSET_PROVIDER_H
#define VERNON_RENDER_ASSET_PROVIDER_H

#include "asset/asset_service.h"
#include "render/material/material.h"
#include "render/shader.h"

#include <memory>
#include <unordered_map>

namespace vernon::render {

class ShaderProvider final : public asset::TypedAssetProvider<Shader> {
public:
    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &) override { return Ok(unit); }
    Result<asset::AssetHandle<Shader>, std::string> load(const asset::AssetId &asset_id,
                                                         const asset::AssetLoadOptions &) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

    ShaderLibrary &library();

private:
    std::unique_ptr<ShaderLibrary> library_;
    std::unordered_map<std::string, std::shared_ptr<Shader>> resources_;
};

class MaterialProvider final : public asset::TypedAssetProvider<MaterialCOW> {
public:
    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &) override { return Ok(unit); }
    Result<asset::AssetHandle<MaterialCOW>, std::string> load(const asset::AssetId &asset_id,
                                                              const asset::AssetLoadOptions &) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

    MaterialLibrary &library();

private:
    std::unique_ptr<MaterialLibrary> library_;
    std::unordered_map<std::string, std::shared_ptr<MaterialCOW>> resources_;
};

Result<Unit, std::string> addRenderAssetProviders(asset::AssetServiceConfig &config);

} // namespace vernon::render

#endif
