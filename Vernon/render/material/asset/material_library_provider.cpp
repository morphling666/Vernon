#include "material_library_provider.h"

namespace vernon::render {

Result<Unit, std::string> MaterialProvider::initialize() {
    library_ = std::make_unique<MaterialLibrary>();
    return Ok(unit);
}

Result<asset::AssetHandle<MaterialCOW>, std::string> MaterialProvider::load(const asset::AssetId &asset_id) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    if (library_ == nullptr) {
        return Err("Material provider is not initialized");
    }
    const auto cached = resources_.find(asset_id.string());
    if (cached != resources_.end()) {
        return Ok(asset::AssetHandle<MaterialCOW>(asset_id, cached->second));
    }
    MaterialCOW material = library_->getMaterialByName(asset_id.string());
    if (!material.valid()) {
        return Err("Unknown Material asset id: " + asset_id.string());
    }
    auto resource = std::make_shared<MaterialCOW>(std::move(material));
    resources_[asset_id.string()] = resource;
    return Ok(asset::AssetHandle<MaterialCOW>(asset_id, std::move(resource)));
}

Result<Unit, std::string> MaterialProvider::validate() const {
    if (library_ == nullptr) {
        return Err("Material provider is not initialized");
    }
    for (const auto &[id, material] : resources_) {
        if (id.empty() || material == nullptr || !material->valid()) {
            return Err("Material provider contains an invalid cached resource");
        }
    }
    return Ok(unit);
}

void MaterialProvider::clear() {
    resources_.clear();
    if (library_ != nullptr) {
        library_->clear();
    }
}

void MaterialProvider::shutdown() {
    resources_.clear();
    library_.reset();
}

MaterialLibrary &MaterialProvider::library() { return *library_; }

} // namespace vernon::render
