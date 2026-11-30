#include "asset_service.h"

#include <system_error>

namespace vernon::asset {
namespace {

std::filesystem::path normalizedRoot(const std::filesystem::path &path) {
    std::error_code error;
    auto canonical = std::filesystem::weakly_canonical(path, error);
    return error ? path.lexically_normal() : canonical;
}

} // namespace

AssetService *AssetService::instance_ = nullptr;

Result<Unit, std::string> AssetService::init() {
    if (instance_ != nullptr) {
        return Ok(unit);
    }
    return init(AssetServiceConfig{});
}

Result<Unit, std::string> AssetService::init(AssetServiceConfig config) {
    if (instance_ != nullptr) {
        return Err("AssetService is already initialized");
    }
    instance_ = new AssetService();
    for (auto &provider : config.providers) {
        auto registered = registerProvider(std::move(provider));
        if (!registered) {
            std::string error = std::move(registered).unwrap_err();
            destroy();
            return Err(std::move(error));
        }
    }
    for (const auto &root : config.mounts) {
        auto mounted = mount(root);
        if (!mounted) {
            std::string error = std::move(mounted).unwrap_err();
            destroy();
            return Err(std::move(error));
        }
    }
    return Ok(unit);
}

void AssetService::destroy() {
    if (instance_ == nullptr) {
        return;
    }
    instance_->shutdownImpl();
    delete instance_;
    instance_ = nullptr;
}

Result<Unit, std::string> AssetService::registerProvider(std::unique_ptr<IAssetProvider> provider) {
    if (instance_ == nullptr) {
        return Err("AssetService is not initialized");
    }
    return instance_->registerProviderImpl(std::move(provider));
}

Result<Unit, std::string> AssetService::registerProviderImpl(std::unique_ptr<IAssetProvider> provider) {
    if (provider == nullptr) {
        return Err("Cannot register a null asset provider");
    }
    const utils::TypeKey type = provider->assetType();
    if (providers_.count(type) != 0) {
        return Err("An asset provider is already registered for the requested type");
    }
    auto initialized = provider->initialize();
    if (!initialized) {
        provider->shutdown();
        return Err(std::move(initialized).unwrap_err());
    }
    for (const auto &root : mounted_roots_) {
        auto mounted = provider->mount(root);
        if (!mounted) {
            provider->shutdown();
            return Err(std::move(mounted).unwrap_err());
        }
    }
    provider_order_.push_back(type);
    providers_[type] = std::move(provider);
    return Ok(unit);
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
    for (const auto &type : provider_order_) {
        auto result = providers_.at(type)->mount(root);
        if (!result) {
            return Err(std::move(result).unwrap_err());
        }
    }
    mounted_roots_.push_back(root);
    return Ok(unit);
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

Result<Unit, std::string> AssetService::clear() {
    if (instance_ == nullptr) {
        return Err("AssetService is not initialized");
    }
    instance_->clearImpl();
    return Ok(unit);
}

void AssetService::clearImpl() {
    for (auto type = provider_order_.rbegin(); type != provider_order_.rend(); ++type) {
        providers_.at(*type)->clear();
    }
}

void AssetService::shutdownImpl() {
    for (auto type = provider_order_.rbegin(); type != provider_order_.rend(); ++type) {
        providers_.at(*type)->shutdown();
    }
    providers_.clear();
    provider_order_.clear();
    mounted_roots_.clear();
}

usize AssetService::mountCount() { return instance_ == nullptr ? 0 : instance_->mounted_roots_.size(); }

} // namespace vernon::asset
