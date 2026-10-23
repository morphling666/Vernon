#ifndef VERNON_RENDER_MATERIAL_PROVIDER_H
#define VERNON_RENDER_MATERIAL_PROVIDER_H

#include "asset/asset_service.h"
#include "render/material/asset/material_asset.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render::material {

/// Serves `*.material.json` assets, parsed and schema-checked at mount so a broken material fails at startup.
class MaterialAssetProvider final : public asset::TypedAssetProvider<Material> {
public:
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<Material>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override { materials_.clear(); }
    void shutdown() override { clear(); }

    bool contains(const asset::AssetId &asset_id) const { return materials_.count(asset_id.string()) != 0; }

private:
    std::unordered_map<std::string, std::shared_ptr<Material>> materials_;
};

/// Serves material instances: a `*.material_instance.json` id resolves through its parent chain, and a material id
/// resolves to that material without overrides, so a proxy can reference either. Instance and material ids share one
/// namespace.
class MaterialInstanceProvider final : public asset::TypedAssetProvider<MaterialInstance> {
public:
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<MaterialInstance>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override { clear(); }

    /// Makes an instance built in code loadable by its id until cleared, such as one an import derives. Its id may
    /// name no mounted material or instance; an instance already inserted under it is kept, as built instance ids
    /// follow from their content.
    Result<asset::AssetHandle<MaterialInstance>, std::string> insert(MaterialInstance instance);

private:
    Result<std::shared_ptr<MaterialInstance>, std::string> resolve(const asset::AssetId &asset_id,
                                                                   std::vector<std::string> &chain);

    std::unordered_map<std::string, MaterialInstanceDesc> descs_;
    std::unordered_map<std::string, std::shared_ptr<MaterialInstance>> instances_;
};

Result<Unit, std::string> addMaterialAssetProviders(asset::AssetServiceConfig &config);

} // namespace vernon::render::material

#endif
