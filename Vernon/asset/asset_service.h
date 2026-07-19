#ifndef VERNON_ASSET_SERVICE_H
#define VERNON_ASSET_SERVICE_H

#include "asset/asset_provider.h"

#include <algorithm>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::asset {

struct AssetServiceConfig {
    AssetServiceConfig() = default;
    AssetServiceConfig(const AssetServiceConfig &) = delete;
    AssetServiceConfig &operator=(const AssetServiceConfig &) = delete;
    AssetServiceConfig(AssetServiceConfig &&) = default;
    AssetServiceConfig &operator=(AssetServiceConfig &&) = default;

    template <typename Provider, typename... Args> Provider &addProvider(Args &&...args) {
        auto provider = std::make_unique<Provider>(std::forward<Args>(args)...);
        Provider &result = *provider;
        providers.push_back(std::move(provider));
        return result;
    }

    template <typename Provider> Provider &addProvider(std::unique_ptr<Provider> provider) {
        Provider &result = *provider;
        providers.push_back(std::move(provider));
        return result;
    }

    std::vector<std::unique_ptr<IAssetProvider>> providers;
    std::vector<std::filesystem::path> mounts;
};

class AssetService {
public:
    static Result<Unit, std::string> init();
    static Result<Unit, std::string> init(AssetServiceConfig config);
    static void destroy();
    static bool initialized() { return instance_ != nullptr; }

    static Result<Unit, std::string> registerProvider(std::unique_ptr<IAssetProvider> provider);

    template <typename T>
    static Result<Unit, std::string> registerProvider(std::unique_ptr<TypedAssetProvider<T>> provider) {
        return registerProvider(std::unique_ptr<IAssetProvider>(std::move(provider)));
    }

    template <typename T> static Result<Unit, std::string> unregisterProvider() {
        if (instance_ == nullptr) {
            return Err("AssetService is not initialized");
        }
        return instance_->unregisterProviderImpl<T>();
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
    static Result<Unit, std::string> validate();
    static usize mountCount();
    static Result<Unit, std::string> clear();

    template <typename ConcreteProvider>
    static Result<std::reference_wrapper<ConcreteProvider>, std::string> provider() {
        if (instance_ == nullptr) {
            return Err("AssetService is not initialized");
        }
        using AssetType = typename ConcreteProvider::AssetType;
        const auto found = instance_->providers_.find(std::type_index(typeid(AssetType)));
        if (found == instance_->providers_.end()) {
            return Err("No asset provider is registered for the requested type");
        }
        auto *concrete = dynamic_cast<ConcreteProvider *>(found->second.get());
        if (concrete == nullptr) {
            return Err("Registered asset provider does not match the requested concrete provider");
        }
        return Ok(std::ref(*concrete));
    }

    template <typename T> static Result<Unit, std::string> clear() {
        if (instance_ == nullptr) {
            return Err("AssetService is not initialized");
        }
        return instance_->clearImpl<T>();
    }

private:
    AssetService() = default;

    Result<Unit, std::string> registerProviderImpl(std::unique_ptr<IAssetProvider> provider);

    template <typename T> Result<Unit, std::string> unregisterProviderImpl() {
        const auto found = providers_.find(std::type_index(typeid(T)));
        if (found == providers_.end()) {
            return Err("No asset provider is registered for the requested type");
        }
        found->second->shutdown();
        providers_.erase(found);
        provider_order_.erase(std::remove(provider_order_.begin(), provider_order_.end(), std::type_index(typeid(T))),
                              provider_order_.end());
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

    template <typename T> Result<Unit, std::string> clearImpl() {
        const auto found = providers_.find(std::type_index(typeid(T)));
        if (found == providers_.end()) {
            return Err("No asset provider is registered for the requested type");
        }
        found->second->clear();
        return Ok(unit);
    }

    Result<Unit, std::string> mountImpl(const std::filesystem::path &asset_root);
    Result<Unit, std::string> validateImpl() const;
    void clearImpl();
    void shutdownImpl();

    static std::unique_ptr<AssetService> instance_;
    std::unordered_map<std::type_index, std::unique_ptr<IAssetProvider>> providers_;
    std::vector<std::type_index> provider_order_;
    std::vector<std::filesystem::path> mounted_roots_;
};

} // namespace vernon::asset

#endif
