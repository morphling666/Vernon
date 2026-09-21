#include "texture.h"
#include "backends/OpenGL/opengl_graphics_device.h"
#include "render/graphics_runtime.h"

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

GLuint TextureTrait::textureId() const {
    if (resource_ == nullptr) {
        return 0;
    }
    if (resource_->owner == nullptr) {
        return static_cast<GLuint>(resource_->compatibility_native_handle);
    }
    if (!TextureStorage::isLive(resource_->owner)) {
        return 0;
    }
    auto native = resource_->owner->nativeHandle(resource_->allocation);
    return native ? static_cast<GLuint>(native.unwrap()) : 0;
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

void TextureTrait::bindTexture(GLenum texture_unit) const {
    if (!valid()) {
        return;
    }
    if (resource_->owner != nullptr) {
        const u32 unit =
            texture_unit >= GL_TEXTURE0 ? static_cast<u32>(texture_unit - GL_TEXTURE0) : static_cast<u32>(texture_unit);
        (void)resource_->owner->bind(resource_->allocation, unit);
        return;
    }
    glActiveTexture(texture_unit);
    glBindTexture(compatibility_target_, static_cast<GLuint>(resource_->compatibility_native_handle));
}

void TextureTrait::adoptCompatibilityTexture(GLuint texture_id, GLenum target) {
    auto resource = std::make_shared<TextureResource>();
    resource->compatibility_native_handle = texture_id;
    resource->compatibility_release = [](u64 native_handle) {
        const GLuint id = static_cast<GLuint>(native_handle);
        glDeleteTextures(1, &id);
    };
    compatibility_target_ = target;
    resource_ = std::move(resource);
}

template <> TextureStorage &Texture<2>::defaultStorage() { return GraphicsRuntime::residentTextures(); }

template <> TextureStorage &Texture<3>::defaultStorage() { return GraphicsRuntime::residentTextures(); }

TextureCubeMap::TextureCubeMap() {
    compatibility_target_ = GL_TEXTURE_CUBE_MAP;
    default_sampler_.address_modes.fill(SamplerAddressMode::ClampToEdge);
}

Result<Unit, std::string> TextureCubeMap::createTexture(TextureStorage &storage,
                                                        const TextureCubeMapDescriptor &descriptor,
                                                        TextureCubeUploadBatch uploads,
                                                        const SamplerDescriptor3D &sampler, bool generate_mipmaps) {
    auto created = createTextureResource(storage, descriptor, sampler, uploads, generate_mipmaps);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    descriptor_ = descriptor;
    default_sampler_ = sampler;
    resource_ = std::move(created).unwrap();
    return Ok(unit);
}

void TextureBuffer::create(GLuint buffer_id, GLenum internal_format) {
    GLuint texture_id = 0;
    glGenTextures(1, &texture_id);
    glBindTexture(GL_TEXTURE_BUFFER, texture_id);
    glTexBuffer(GL_TEXTURE_BUFFER, internal_format, buffer_id);
    glBindTexture(GL_TEXTURE_BUFFER, 0);
    adoptCompatibilityTexture(texture_id, GL_TEXTURE_BUFFER);
}

} // namespace vernon::render
