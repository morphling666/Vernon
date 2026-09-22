#include "render/texture.h"

namespace vernon::render {
namespace {

template <typename Descriptor, typename Sampler, typename Upload>
Result<std::shared_ptr<TextureResource>, std::string>
createResource(TextureStorage &storage, const Descriptor &descriptor, const Sampler &sampler,
               TextureUploadBatch<Upload> uploads, bool generate_mipmaps) {
    auto allocation = storage.create(descriptor, sampler, uploads, generate_mipmaps);
    if (!allocation) {
        return Err(std::move(allocation).unwrap_err());
    }
    auto resource = std::make_shared<TextureResource>();
    resource->owner = &storage;
    resource->allocation = std::move(allocation).unwrap();
    return Ok(std::move(resource));
}

} // namespace

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture2DDescriptor &descriptor,
                      const SamplerDescriptor2D &sampler, Texture2DUploadBatch uploads, bool generate_mipmaps) {
    return createResource(storage, descriptor, sampler, uploads, generate_mipmaps);
}

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture3DDescriptor &descriptor,
                      const SamplerDescriptor3D &sampler, Texture3DUploadBatch uploads, bool generate_mipmaps) {
    return createResource(storage, descriptor, sampler, uploads, generate_mipmaps);
}

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const TextureCubeMapDescriptor &descriptor,
                      const SamplerDescriptor3D &sampler, TextureCubeUploadBatch uploads, bool generate_mipmaps) {
    return createResource(storage, descriptor, sampler, uploads, generate_mipmaps);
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
