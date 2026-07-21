#include "render_asset_provider.h"

#include "render/asset/shader/pipeline_asset.h"
#include "render/asset/texture/texture_asset_provider.h"
#include "render/graphics_runtime.h"

namespace vernon::render {

Result<Unit, std::string> ShaderProvider::initialize() {
    library_ = std::make_unique<ShaderLibrary>();
    return Ok(unit);
}

Result<Unit, std::string> ShaderProvider::mount(const std::filesystem::path &) { return Ok(unit); }

Result<asset::AssetHandle<Shader>, std::string> ShaderProvider::load(const asset::AssetId &asset_id,
                                                                     const asset::AssetLoadOptions &) {
    return loadVariant(asset_id, {});
}

Result<asset::AssetHandle<Shader>, std::string> ShaderProvider::loadVariant(const asset::AssetId &asset_id,
                                                                            const std::set<std::string> &features) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    if (library_ == nullptr) {
        return Err("Shader provider is not initialized");
    }
    std::string cache_key = asset_id.string();
    for (const std::string &feature : features) {
        cache_key += "#" + std::to_string(feature.size()) + ":" + feature;
    }
    const auto cached = resources_.find(cache_key);
    if (cached != resources_.end()) {
        return Ok(asset::AssetHandle<Shader>(asset_id, cached->second));
    }
    if (!features.empty()) {
        return Err("Legacy Shader assets do not support feature variants; load a Pipeline asset");
    }
    if (!library_->hasShader(cache_key)) {
        return Err("Unknown Shader asset id: " + asset_id.string());
    }
    auto shader = std::make_shared<Shader>(library_->getShaderByName(cache_key));
    resources_[cache_key] = shader;
    return Ok(asset::AssetHandle<Shader>(asset_id, std::move(shader)));
}

Result<Unit, std::string> ShaderProvider::registerShaderSource(const asset::AssetId &asset_id,
                                                               const std::string &vertex_source,
                                                               const std::string &fragment_source) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    if (library_ == nullptr) {
        return Err("Shader provider is not initialized");
    }
    auto registered = library_->registerShaderSource(asset_id.string(), vertex_source, fragment_source);
    if (!registered) {
        return Err(std::move(registered).unwrap_err());
    }
    // A newly compiled program must replace any previously loaded handle.
    resources_.erase(asset_id.string());
    return Ok(unit);
}

Result<Unit, std::string> ShaderProvider::validate() const {
    if (library_ == nullptr) {
        return Err("Shader provider is not initialized");
    }
    for (const auto &[id, shader] : resources_) {
        if (id.empty() || shader == nullptr) {
            return Err("Shader provider contains an invalid cached resource");
        }
    }
    return Ok(unit);
}

void ShaderProvider::clear() { resources_.clear(); }

void ShaderProvider::shutdown() {
    clear();
    library_.reset();
}

ShaderLibrary &ShaderProvider::library() { return *library_; }

Result<Unit, std::string> MaterialProvider::initialize() {
    library_ = std::make_unique<MaterialLibrary>();
    return Ok(unit);
}

Result<asset::AssetHandle<MaterialCOW>, std::string> MaterialProvider::load(const asset::AssetId &asset_id,
                                                                            const asset::AssetLoadOptions &) {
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

Result<Unit, std::string> addRenderAssetProviders(asset::AssetServiceConfig &config) {
    if (!GraphicsRuntime::initialized()) {
        return Err("Render asset providers require an initialized GraphicsRuntime");
    }
    config.addProvider<Texture2DProvider>(GraphicsRuntime::residentTextures(), GraphicsRuntime::virtualTextures());
    config.addProvider<CubeMapProvider>(GraphicsRuntime::residentTextures());
    config.addProvider<ShaderProvider>();
    config.addProvider<MaterialProvider>();
    config.addProvider<PipelineProvider>();
    return Ok(unit);
}

} // namespace vernon::render
