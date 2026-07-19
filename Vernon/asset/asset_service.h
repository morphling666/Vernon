#ifndef VERNON_ASSET_SERVICE_H
#define VERNON_ASSET_SERVICE_H

#include "asset/asset_provider.h"
#include "asset/texture/texture_asset_provider.h"
#include "render/material/material.h"
#include "render/shader.h"

#include <filesystem>
#include <memory>
#include <typeindex>
#include <unordered_map>
#include <vector>

namespace vernon::asset {

class AssetService {
public:
    // The GUI owns the global service lifetime because its graphics context owns
    // every GPU-backed asset provider.
    static Result<Unit, std::string> init();
    // CPU-only tools and tests can install an empty provider registry explicitly.
    static Result<Unit, std::string> initHeadless();
    static void destroy();
    static bool initialized() { return instance_ != nullptr; }

    template <typename T>
    static Result<Unit, std::string> registerProvider(std::unique_ptr<TypedAssetProvider<T>> provider) {
        if (instance_ == nullptr) {
            return Err("AssetService is not initialized");
        }
        return instance_->registerProviderImpl<T>(std::move(provider));
    }

    template <typename T>
    static Result<AssetHandle<T>, std::string> load(const AssetId &asset_id, const AssetLoadOptions &options = {}) {
        if (instance_ == nullptr) {
            return Err("AssetService is not initialized");
        }
        return instance_->loadImpl<T>(asset_id, options);
    }

    template <typename T>
    static Result<AssetHandle<T>, std::string> load(const std::string &asset_id, const AssetLoadOptions &options = {}) {
        return load<T>(AssetId(asset_id), options);
    }

    static Result<Unit, std::string> mount(const std::filesystem::path &asset_root);
    static Result<AssetHandle<render::Texture2D>, std::string>
    importTexture2D(const std::filesystem::path &source, const render::TextureSamplerDescriptor2D &sampler = {},
                    bool flip_y = false, TextureColorSpace color_space = TextureColorSpace::SRGB,
                    bool generate_mips = true);
    static Result<AssetHandle<render::Texture2D>, std::string>
    importTexture2D(const u8 *encoded, usize byte_count, const render::TextureSamplerDescriptor2D &sampler = {},
                    bool flip_y = false, TextureColorSpace color_space = TextureColorSpace::SRGB,
                    bool generate_mips = true);
    static Result<Unit, std::string> validate();
    static void clearGpu();
    static usize mountCount();

    template <typename T, typename... Args> static render::MaterialCOW registerMaterial(Args &&...args) {
        return instance_->material_lib_->registerMaterial<T>(std::forward<Args>(args)...);
    }
    static render::MaterialCOW getMaterialByName(const std::string &name);
    static render::ShaderLibrary &shaderLibrary();
    static render::MaterialLibrary &materialLibrary();

private:
    AssetService() = default;
    AssetService(render::TextureStorage &resident_storage, render::TextureStorage &virtual_storage);

    template <typename T>
    Result<Unit, std::string> registerProviderImpl(std::unique_ptr<TypedAssetProvider<T>> provider) {
        if (provider == nullptr) {
            return Err("Cannot register a null asset provider");
        }
        const std::type_index type(typeid(T));
        if (providers_.count(type) != 0) {
            return Err("An asset provider is already registered for the requested type");
        }
        for (const auto &root : mounted_roots_) {
            auto mounted = provider->mount(root);
            if (!mounted) {
                return Err(std::move(mounted).unwrap_err());
            }
        }
        providers_[type] = std::move(provider);
        return Ok(unit);
    }

    template <typename T>
    Result<AssetHandle<T>, std::string> loadImpl(const AssetId &asset_id, const AssetLoadOptions &options) {
        const auto found = providers_.find(std::type_index(typeid(T)));
        if (found == providers_.end()) {
            return Err("No asset provider is registered for the requested type");
        }
        auto *provider = dynamic_cast<TypedAssetProvider<T> *>(found->second.get());
        if (provider == nullptr) {
            return Err("Registered asset provider type does not match its key");
        }
        return provider->load(asset_id, options);
    }

    template <typename T> TypedAssetProvider<T> *provider() {
        const auto found = providers_.find(std::type_index(typeid(T)));
        return found == providers_.end() ? nullptr : dynamic_cast<TypedAssetProvider<T> *>(found->second.get());
    }

    Result<Unit, std::string> initializeLibraries();
    Result<Unit, std::string> mountImpl(const std::filesystem::path &asset_root);
    Result<Unit, std::string> validateImpl() const;
    void clearGpuImpl();

    static std::unique_ptr<AssetService> instance_;
    std::unordered_map<std::type_index, std::unique_ptr<IAssetProvider>> providers_;
    std::vector<std::filesystem::path> mounted_roots_;
    std::unique_ptr<render::ShaderLibrary> shader_lib_;
    std::unique_ptr<render::MaterialLibrary> material_lib_;
};

} // namespace vernon::asset

#endif
