#include "texture_asset_provider.h"

namespace vernon::render {

Texture2DProvider::Texture2DProvider(render::TextureStorage &resident_storage, render::TextureStorage &virtual_storage)
    : resident_storage_(resident_storage), virtual_storage_(virtual_storage),
      transient_manager_(std::make_unique<Texture2DAssetManager>(nullptr, resident_storage, virtual_storage)) {}

Result<Unit, std::string> Texture2DProvider::mount(const std::filesystem::path &asset_root) {
    auto registry = std::make_shared<Texture2DAssetRegistry>(asset_root);
    auto scanned = registry->scan();
    if (!scanned) {
        return Err(std::move(scanned).unwrap_err());
    }
    for (const auto &[id, descriptor] : registry->descriptors()) {
        (void)descriptor;
        if (ids_.count(id) != 0) {
            return Err("Duplicate Texture2D asset id across mounted roots: " + id);
        }
    }
    Mount mount;
    mount.registry = std::move(registry);
    mount.manager = std::make_unique<Texture2DAssetManager>(mount.registry, resident_storage_, virtual_storage_);
    for (const auto &[id, descriptor] : mount.registry->descriptors()) {
        (void)descriptor;
        ids_.insert(id);
    }
    mounts_.push_back(std::move(mount));
    return Ok(unit);
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::load(const asset::AssetId &asset_id,
                                                                           const asset::AssetLoadOptions &options) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    for (auto &mount : mounts_) {
        const Texture2DAssetDescriptor *descriptor = mount.registry->find(asset_id.string());
        if (descriptor == nullptr) {
            continue;
        }
        const u64 hash = texture2DContentHash(*descriptor);
        const auto cached = resources_.find(hash);
        if (cached != resources_.end()) {
            return Ok(asset::AssetHandle<Texture2D>(asset_id, cached->second, hash));
        }
        auto loaded = mount.manager->loadGpu(asset_id.string(), options.allow_compile);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        auto resource = std::make_shared<render::Texture2D>(std::move(loaded).unwrap());
        resources_[hash] = resource;
        return Ok(asset::AssetHandle<Texture2D>(asset_id, std::move(resource), hash));
    }
    return Err("Unknown Texture2D asset id: " + asset_id.string());
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::uploadTransient(Texture2DAssetData data,
                                                                                      asset::AssetId id) {
    const u64 hash = data.content_hash;
    const auto cached = resources_.find(hash);
    if (cached != resources_.end()) {
        return Ok(asset::AssetHandle<Texture2D>(std::move(id), cached->second, hash));
    }
    auto uploaded = transient_manager_->upload(data);
    if (!uploaded) {
        return Err(std::move(uploaded).unwrap_err());
    }
    auto resource = std::make_shared<render::Texture2D>(std::move(uploaded).unwrap());
    resources_[hash] = resource;
    return Ok(asset::AssetHandle<Texture2D>(std::move(id), std::move(resource), hash));
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::import(const std::filesystem::path &source,
                                                                             const render::SamplerDescriptor2D &sampler,
                                                                             bool flip_y, TextureColorSpace color_space,
                                                                             bool generate_mips) {
    auto compiled = transient_compiler_.compileFile(source, sampler, flip_y, color_space, generate_mips);
    if (!compiled) {
        return Err(std::move(compiled).unwrap_err());
    }
    Texture2DAssetData data = std::move(compiled).unwrap();
    asset::AssetId id("transient/texture2d/" + texture2DHashString(data.content_hash));
    return uploadTransient(std::move(data), std::move(id));
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::import(const u8 *encoded, usize byte_count,
                                                                             const render::SamplerDescriptor2D &sampler,
                                                                             bool flip_y, TextureColorSpace color_space,
                                                                             bool generate_mips) {
    auto compiled =
        transient_compiler_.compileEncoded(encoded, byte_count, sampler, flip_y, color_space, generate_mips);
    if (!compiled) {
        return Err(std::move(compiled).unwrap_err());
    }
    Texture2DAssetData data = std::move(compiled).unwrap();
    asset::AssetId id("transient/texture2d/" + texture2DHashString(data.content_hash));
    return uploadTransient(std::move(data), std::move(id));
}

Result<Unit, std::string> Texture2DProvider::validate() const {
    for (const auto &mount : mounts_) {
        auto result = mount.manager->validate();
        if (!result) {
            return result;
        }
    }
    for (const auto &[hash, resource] : resources_) {
        if (hash == 0 || resource == nullptr || !resource->valid()) {
            return Err("Texture2D provider contains an invalid cached resource");
        }
    }
    return Ok(unit);
}

void Texture2DProvider::clear() {
    resources_.clear();
    transient_manager_->clearGpu();
    for (auto &mount : mounts_) {
        mount.manager->clearGpu();
    }
}

CubeMapProvider::CubeMapProvider(render::TextureStorage &resident_storage) : resident_storage_(resident_storage) {}

Result<Unit, std::string> CubeMapProvider::mount(const std::filesystem::path &asset_root) {
    auto registry = std::make_shared<CubeMapAssetRegistry>(asset_root);
    auto scanned = registry->scan();
    if (!scanned) {
        return Err(std::move(scanned).unwrap_err());
    }
    for (const auto &[id, descriptor] : registry->descriptors()) {
        (void)descriptor;
        if (ids_.count(id) != 0) {
            return Err("Duplicate CubeMap asset id across mounted roots: " + id);
        }
    }
    Mount mount;
    mount.registry = std::move(registry);
    mount.manager = std::make_unique<CubeMapAssetManager>(mount.registry, resident_storage_);
    for (const auto &[id, descriptor] : mount.registry->descriptors()) {
        (void)descriptor;
        ids_.insert(id);
    }
    mounts_.push_back(std::move(mount));
    return Ok(unit);
}

Result<asset::AssetHandle<TextureCubeMap>, std::string> CubeMapProvider::load(const asset::AssetId &asset_id,
                                                                              const asset::AssetLoadOptions &options) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    for (auto &mount : mounts_) {
        const CubeMapAssetDescriptor *descriptor = mount.registry->find(asset_id.string());
        if (descriptor == nullptr) {
            continue;
        }
        const u64 hash = cubeMapContentHash(*descriptor);
        const auto cached = resources_.find(hash);
        if (cached != resources_.end()) {
            return Ok(asset::AssetHandle<TextureCubeMap>(asset_id, cached->second, hash));
        }
        auto loaded = mount.manager->loadGpu(asset_id.string(), options.allow_compile);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        auto resource = std::make_shared<render::TextureCubeMap>(std::move(loaded).unwrap());
        resources_[hash] = resource;
        return Ok(asset::AssetHandle<TextureCubeMap>(asset_id, std::move(resource), hash));
    }
    return Err("Unknown CubeMap asset id: " + asset_id.string());
}

Result<Unit, std::string> CubeMapProvider::validate() const {
    for (const auto &mount : mounts_) {
        auto result = mount.manager->validate();
        if (!result) {
            return result;
        }
    }
    for (const auto &[hash, resource] : resources_) {
        if (hash == 0 || resource == nullptr || !resource->valid()) {
            return Err("CubeMap provider contains an invalid cached resource");
        }
    }
    return Ok(unit);
}

void CubeMapProvider::clear() {
    resources_.clear();
    for (auto &mount : mounts_) {
        mount.manager->clearGpu();
    }
}

} // namespace vernon::render
