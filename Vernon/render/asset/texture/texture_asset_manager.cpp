#include "texture_asset_manager.h"

#include "render/graphics_runtime.h"

namespace vernon::render {

Texture2DAssetManager::Texture2DAssetManager(std::shared_ptr<Texture2DAssetRegistry> registry)
    : registry_(std::move(registry)) {}

Texture2DAssetManager::Texture2DAssetManager(std::shared_ptr<Texture2DAssetRegistry> registry,
                                             render::TextureStorage &resident_storage,
                                             render::TextureStorage &virtual_storage)
    : registry_(std::move(registry)), resident_storage_(&resident_storage), virtual_storage_(&virtual_storage) {}

render::TextureStorage &Texture2DAssetManager::residentStorage() const {
    if (resident_storage_ != nullptr) {
        return *resident_storage_;
    }
    return render::GraphicsRuntime::residentTextures();
}

render::TextureStorage &Texture2DAssetManager::virtualStorage() const {
    if (virtual_storage_ != nullptr) {
        return *virtual_storage_;
    }
    return render::GraphicsRuntime::virtualTextures();
}

Result<std::shared_ptr<const Texture2DAssetData>, std::string>
Texture2DAssetManager::loadCpu(const std::string &asset_id, bool allow_compile) {
    if (!registry_) {
        return Err("Texture asset manager has no registry");
    }
    const Texture2DAssetDescriptor *descriptor = registry_->find(asset_id);
    if (descriptor == nullptr) {
        return Err("Unknown texture asset id: " + asset_id);
    }
    const u64 hash = texture2DContentHash(*descriptor);
    const auto cached = cpu_cache_.find(hash);
    if (cached != cpu_cache_.end()) {
        return Ok(cached->second);
    }

    auto loaded = compiler_.loadOrCompile(*descriptor, allow_compile);
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    auto data = std::make_shared<const Texture2DAssetData>(std::move(loaded).unwrap());
    cpu_cache_[hash] = data;
    return Ok(std::move(data));
}

Result<render::Texture2D, std::string> Texture2DAssetManager::loadGpu(const std::string &asset_id, bool allow_compile) {
    if (!registry_) {
        return Err("Texture asset manager has no registry");
    }
    const Texture2DAssetDescriptor *asset_descriptor = registry_->find(asset_id);
    if (asset_descriptor == nullptr) {
        return Err("Unknown texture asset id: " + asset_id);
    }

    auto cpu_result = loadCpu(asset_id, allow_compile);
    if (!cpu_result) {
        return Err(std::move(cpu_result).unwrap_err());
    }
    const auto cpu = std::move(cpu_result).unwrap();

    return upload(*cpu, asset_descriptor->streaming);
}

Result<render::Texture2D, std::string> Texture2DAssetManager::upload(const Texture2DAssetData &data,
                                                                     TextureStreaming streaming) {
    render::TextureStorage *storage = nullptr;
    switch (streaming) {
    case TextureStreaming::Resident:
    case TextureStreaming::Auto:
        storage = &residentStorage();
        break;
    case TextureStreaming::Virtual:
        storage = &virtualStorage();
        break;
    }

    if (storage->kind() == render::TextureStorageKind::Resident) {
        const auto cached = gpu_cache_.find(data.content_hash);
        if (cached != gpu_cache_.end()) {
            return Ok(cached->second);
        }
    }

    std::vector<render::Texture2DUploadDescriptor> uploads;
    uploads.reserve(data.mips.size());
    for (u32 level = 0; level < data.mips.size(); ++level) {
        const Texture2DMipData &mip = data.mips[level];
        render::Texture2DUploadDescriptor upload;
        upload.mip_level = level;
        upload.size = {mip.width, mip.height};
        upload.data_format = data.data_format;
        upload.data_type = data.data_type;
        upload.data = mip.pixels.data();
        uploads.push_back(upload);
    }

    render::Texture2D texture;
    auto created =
        texture.createTexture(*storage, data.descriptor, {uploads.data(), uploads.size()}, data.default_sampler);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    if (storage->kind() == render::TextureStorageKind::Resident) {
        gpu_cache_[data.content_hash] = texture;
    }
    return Ok(std::move(texture));
}

Result<Unit, std::string> Texture2DAssetManager::validate() const {
    if (!registry_) {
        return Err("Texture asset manager has no registry");
    }
    auto registry_result = registry_->validate();
    if (!registry_result) {
        return registry_result;
    }
    for (const auto &[hash, data] : cpu_cache_) {
        if (hash == 0 || data == nullptr || data->content_hash != hash) {
            return Err("Texture CPU cache key does not match its payload");
        }
    }
    for (const auto &[hash, texture] : gpu_cache_) {
        if (hash == 0 || !texture.valid()) {
            return Err("Texture GPU cache contains an invalid texture");
        }
        if (texture.storageOwner() != &residentStorage() || !texture.storageHandle().valid()) {
            return Err("Texture GPU cache has an invalid storage owner or allocation generation");
        }
    }
    return Ok(unit);
}

void Texture2DAssetManager::clearGpu() { gpu_cache_.clear(); }

bool Texture2DAssetManager::unloadGpu(const std::string &asset_id) {
    if (!registry_) {
        return false;
    }
    const Texture2DAssetDescriptor *descriptor = registry_->find(asset_id);
    if (descriptor == nullptr) {
        return false;
    }
    return gpu_cache_.erase(texture2DContentHash(*descriptor)) != 0;
}

void Texture2DAssetManager::clearExpired() {}

} // namespace vernon::render
