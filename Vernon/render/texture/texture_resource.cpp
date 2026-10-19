#include "render/texture/texture.h"

namespace vernon::render {

std::shared_ptr<TextureResource> storageTextureResource(TextureStorage &storage, StorageTextureHandle allocation) {
    auto resource = std::make_shared<TextureResource>();
    resource->owner = &storage;
    resource->allocation = allocation;
    return resource;
}

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const TextureCreateInfo &info, const SamplerDescriptor3D &sampler,
                      TextureUploads uploads, bool generate_mipmaps) {
    auto allocation = storage.create(info, sampler, uploads, generate_mipmaps);
    if (!allocation) {
        return Err(std::move(allocation).unwrap_err());
    }
    return Ok(storageTextureResource(storage, allocation.unwrap()));
}

Result<DeviceTextureHandle, std::string> TextureTrait::deviceHandle() const {
    if (resource_ == nullptr || resource_->owner == nullptr || !TextureStorage::isLive(resource_->owner)) {
        return Err("Texture is not backed by a live VernonRHI allocation");
    }
    return resource_->owner->deviceHandle(resource_->allocation);
}

Result<DeviceTextureViewHandle, std::string> TextureTrait::deviceViewHandle() const {
    if (resource_ == nullptr || resource_->owner == nullptr || !TextureStorage::isLive(resource_->owner)) {
        return Err("Texture is not backed by a live VernonRHI allocation");
    }
    return resource_->owner->deviceViewHandle(resource_->allocation);
}

Result<DeviceSamplerHandle, std::string> TextureTrait::deviceSamplerHandle() const {
    if (resource_ == nullptr || resource_->owner == nullptr || !TextureStorage::isLive(resource_->owner)) {
        return Err("Texture is not backed by a live VernonRHI allocation");
    }
    return resource_->owner->deviceSamplerHandle(resource_->allocation);
}

} // namespace vernon::render
