#include "asset_service.h"

#include "render/graphics_runtime.h"

#include <system_error>
#include <unordered_map>

namespace vernon::asset {
namespace {

class ShaderProvider final : public TypedAssetProvider<render::Shader> {
public:
    explicit ShaderProvider(render::ShaderLibrary &library) : library_(library) {}

    Result<Unit, std::string> mount(const std::filesystem::path &) override { return Ok(unit); }

    Result<AssetHandle<render::Shader>, std::string> load(const AssetId &asset_id, const AssetLoadOptions &) override {
        auto valid_id = asset_id.validate();
        if (!valid_id) {
            return Err(std::move(valid_id).unwrap_err());
        }
        const auto cached = resources_.find(asset_id.string());
        if (cached != resources_.end()) {
            return Ok(AssetHandle<render::Shader>(asset_id, cached->second));
        }
        if (!library_.hasShader(asset_id.string())) {
            return Err("Unknown Shader asset id: " + asset_id.string());
        }
        auto shader = std::make_shared<render::Shader>(library_.getShaderByName(asset_id.string()));
        resources_[asset_id.string()] = shader;
        return Ok(AssetHandle<render::Shader>(asset_id, std::move(shader)));
    }

    Result<Unit, std::string> validate() const override {
        for (const auto &[id, shader] : resources_) {
            if (id.empty() || shader == nullptr) {
                return Err("Shader provider contains an invalid cached resource");
            }
        }
        return Ok(unit);
    }

    void clearGpu() override { resources_.clear(); }

private:
    render::ShaderLibrary &library_;
    std::unordered_map<std::string, std::shared_ptr<render::Shader>> resources_;
};

std::filesystem::path normalizedRoot(const std::filesystem::path &path) {
    std::error_code error;
    auto canonical = std::filesystem::weakly_canonical(path, error);
    return error ? path.lexically_normal() : canonical;
}

} // namespace

std::unique_ptr<AssetService> AssetService::instance_;

AssetService::AssetService(render::TextureStorage &resident_storage, render::TextureStorage &virtual_storage) {
    providers_[std::type_index(typeid(render::Texture2D))] =
        std::make_unique<Texture2DProvider>(resident_storage, virtual_storage);
    providers_[std::type_index(typeid(render::TextureCubeMap))] = std::make_unique<CubeMapProvider>(resident_storage);
}

Result<Unit, std::string> AssetService::init() {
    if (instance_ != nullptr) {
        return Ok(unit);
    }
    if (!render::GraphicsRuntime::initialized()) {
        return Err("AssetService requires an initialized GraphicsRuntime");
    }
    instance_.reset(
        new AssetService(render::GraphicsRuntime::residentTextures(), render::GraphicsRuntime::virtualTextures()));
    auto initialized = instance_->initializeLibraries();
    if (!initialized) {
        instance_.reset();
        return initialized;
    }
    return Ok(unit);
}

Result<Unit, std::string> AssetService::initHeadless() {
    if (instance_ != nullptr) {
        return Err("AssetService is already initialized");
    }
    instance_.reset(new AssetService());
    return Ok(unit);
}

Result<Unit, std::string> AssetService::initializeLibraries() {
    shader_lib_ = std::make_unique<render::ShaderLibrary>();
    auto registered = registerProviderImpl<render::Shader>(std::make_unique<ShaderProvider>(*shader_lib_));
    if (!registered) {
        shader_lib_.reset();
        return registered;
    }
    material_lib_ = std::make_unique<render::MaterialLibrary>();
    return Ok(unit);
}

void AssetService::destroy() {
    if (instance_ == nullptr) {
        return;
    }
    instance_->material_lib_.reset();
    instance_->clearGpuImpl();
    instance_->providers_.clear();
    instance_->shader_lib_.reset();
    instance_.reset();
}

Result<Unit, std::string> AssetService::mount(const std::filesystem::path &asset_root) {
    if (instance_ == nullptr) {
        return Err("AssetService is not initialized");
    }
    return instance_->mountImpl(asset_root);
}

Result<Unit, std::string> AssetService::mountImpl(const std::filesystem::path &asset_root) {
    const auto root = normalizedRoot(asset_root);
    if (!std::filesystem::is_directory(root)) {
        return Err("Asset root does not exist: " + root.string());
    }
    for (const auto &mounted : mounted_roots_) {
        if (mounted == root) {
            return Err("Asset root is already mounted: " + root.string());
        }
    }
    for (auto &[type, provider] : providers_) {
        (void)type;
        auto result = provider->mount(root);
        if (!result) {
            return Err(std::move(result).unwrap_err());
        }
    }
    mounted_roots_.push_back(root);
    return Ok(unit);
}

Result<AssetHandle<render::Texture2D>, std::string>
AssetService::importTexture2D(const std::filesystem::path &source, const render::TextureSamplerDescriptor2D &sampler,
                              bool flip_y, TextureColorSpace color_space, bool generate_mips) {
    if (instance_ == nullptr) {
        return Err("AssetService is not initialized");
    }
    auto *texture_provider = dynamic_cast<Texture2DProvider *>(instance_->provider<render::Texture2D>());
    if (texture_provider == nullptr) {
        return Err("No Texture2D provider is registered");
    }
    return texture_provider->import(source, sampler, flip_y, color_space, generate_mips);
}

Result<AssetHandle<render::Texture2D>, std::string>
AssetService::importTexture2D(const u8 *encoded, usize byte_count, const render::TextureSamplerDescriptor2D &sampler,
                              bool flip_y, TextureColorSpace color_space, bool generate_mips) {
    if (instance_ == nullptr) {
        return Err("AssetService is not initialized");
    }
    auto *texture_provider = dynamic_cast<Texture2DProvider *>(instance_->provider<render::Texture2D>());
    if (texture_provider == nullptr) {
        return Err("No Texture2D provider is registered");
    }
    return texture_provider->import(encoded, byte_count, sampler, flip_y, color_space, generate_mips);
}

Result<Unit, std::string> AssetService::validate() {
    return instance_ == nullptr ? Err("AssetService is not initialized") : instance_->validateImpl();
}

Result<Unit, std::string> AssetService::validateImpl() const {
    for (const auto &[type, provider] : providers_) {
        if (type != provider->assetType()) {
            return Err("Asset provider registry key does not match provider type");
        }
        auto result = provider->validate();
        if (!result) {
            return result;
        }
    }
    return Ok(unit);
}

void AssetService::clearGpu() {
    if (instance_ != nullptr) {
        instance_->clearGpuImpl();
    }
}

void AssetService::clearGpuImpl() {
    for (auto &[type, provider] : providers_) {
        (void)type;
        provider->clearGpu();
    }
}

usize AssetService::mountCount() { return instance_ == nullptr ? 0 : instance_->mounted_roots_.size(); }

render::MaterialCOW AssetService::getMaterialByName(const std::string &name) {
    return instance_->material_lib_->getMaterialByName(name);
}

render::ShaderLibrary &AssetService::shaderLibrary() { return *instance_->shader_lib_; }

render::MaterialLibrary &AssetService::materialLibrary() { return *instance_->material_lib_; }

} // namespace vernon::asset
