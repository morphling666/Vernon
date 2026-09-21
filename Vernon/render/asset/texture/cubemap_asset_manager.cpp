#include "cubemap_asset_manager.h"

#include "render/graphics_runtime.h"

namespace vernon::render {

CubeMapAssetManager::CubeMapAssetManager(std::shared_ptr<CubeMapAssetRegistry> registry)
    : registry_(std::move(registry)) {}

CubeMapAssetManager::CubeMapAssetManager(std::shared_ptr<CubeMapAssetRegistry> registry,
                                         render::TextureStorage &resident_storage)
    : registry_(std::move(registry)), resident_storage_(&resident_storage) {}

render::TextureStorage &CubeMapAssetManager::residentStorage() const {
    return resident_storage_ != nullptr ? *resident_storage_ : render::GraphicsRuntime::residentTextures();
}

Result<std::shared_ptr<const CubeMapAssetData>, std::string> CubeMapAssetManager::loadCpu(const std::string &asset_id,
                                                                                          bool allow_compile) {
    if (!registry_) {
        return Err("CubeMap asset manager has no registry");
    }
    const CubeMapAssetDescriptor *descriptor = registry_->find(asset_id);
    if (descriptor == nullptr) {
        return Err("Unknown CubeMap asset id: " + asset_id);
    }
    const u64 hash = cubeMapContentHash(*descriptor);
    const auto cached = cpu_cache_.find(hash);
    if (cached != cpu_cache_.end()) {
        return Ok(cached->second);
    }
    auto loaded = compiler_.loadOrCompile(*descriptor, allow_compile);
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    auto data = std::make_shared<const CubeMapAssetData>(std::move(loaded).unwrap());
    cpu_cache_[hash] = data;
    return Ok(std::move(data));
}

Result<render::TextureCubeMap, std::string> CubeMapAssetManager::loadGpu(const std::string &asset_id,
                                                                         bool allow_compile) {
    auto cpu_result = loadCpu(asset_id, allow_compile);
    if (!cpu_result) {
        return Err(std::move(cpu_result).unwrap_err());
    }
    const auto cpu = std::move(cpu_result).unwrap();
    const auto cached = gpu_cache_.find(cpu->content_hash);
    if (cached != gpu_cache_.end()) {
        return Ok(cached->second);
    }
    std::vector<render::TextureCubeUploadDescriptor> uploads;
    uploads.reserve(cpu->mips.size() * cubemap_face_count);
    for (u32 level = 0; level < cpu->mips.size(); ++level) {
        for (usize face = 0; face < cubemap_face_count; ++face) {
            render::TextureCubeUploadDescriptor upload;
            upload.mip_level = level;
            upload.array_layer = static_cast<u32>(face);
            upload.size = {cpu->mips[level].size, cpu->mips[level].size};
            upload.data_format = cpu->data_format;
            upload.data_type = cpu->data_type;
            upload.data = cpu->mips[level].faces[face].data();
            uploads.push_back(upload);
        }
    }
    render::TextureCubeMap texture;
    auto created = texture.createTexture(residentStorage(), cpu->descriptor, {uploads.data(), uploads.size()},
                                         cpu->default_sampler);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    gpu_cache_[cpu->content_hash] = texture;
    return Ok(std::move(texture));
}

Result<Unit, std::string> CubeMapAssetManager::validate() const {
    if (!registry_) {
        return Err("CubeMap asset manager has no registry");
    }
    auto registry_result = registry_->validate();
    if (!registry_result) {
        return registry_result;
    }
    for (const auto &[hash, data] : cpu_cache_) {
        if (hash == 0 || data == nullptr || data->content_hash != hash || data->mips.empty()) {
            return Err("CubeMap CPU cache key does not match its payload");
        }
    }
    for (const auto &[hash, texture] : gpu_cache_) {
        if (hash == 0 || !texture.valid() || texture.storageOwner() != &residentStorage()) {
            return Err("CubeMap GPU cache contains an invalid texture");
        }
    }
    return Ok(unit);
}

void CubeMapAssetManager::clearGpu() { gpu_cache_.clear(); }

bool CubeMapAssetManager::unloadGpu(const std::string &asset_id) {
    if (!registry_) {
        return false;
    }
    const CubeMapAssetDescriptor *descriptor = registry_->find(asset_id);
    return descriptor != nullptr && gpu_cache_.erase(cubeMapContentHash(*descriptor)) != 0;
}

} // namespace vernon::render
