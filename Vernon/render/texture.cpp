#include "texture.h"

#include "backends/OpenGL/opengl_impl.h"

namespace vernon::render {
u32 TextureTrait::textureId() const {
    if (resource_ == nullptr) {
        return 0;
    }
    if (resource_->owner == nullptr) {
        return static_cast<u32>(resource_->compatibility_native_handle);
    }
    if (!TextureStorage::isLive(resource_->owner)) {
        return 0;
    }
    auto native = resource_->owner->nativeHandle(resource_->allocation);
    return native ? static_cast<u32>(native.unwrap()) : 0;
}

void TextureTrait::bindTexture(u32 texture_unit) const {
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

void TextureTrait::bindTexture(u32 texture_unit, u32 target_type, u32 texture_id) {
    glActiveTexture(texture_unit);
    glBindTexture(target_type, texture_id);
}

void TextureTrait::adoptCompatibilityTexture(u32 texture_id, u32 target) {
    auto resource = std::make_shared<TextureResource>();
    resource->compatibility_native_handle = texture_id;
    resource->compatibility_release = [](u64 native_handle) {
        const GLuint id = static_cast<GLuint>(native_handle);
        glDeleteTextures(1, &id);
    };
    compatibility_target_ = target;
    resource_ = std::move(resource);
}

template <> TextureStorage &Texture<2>::defaultStorage() { return defaultResidentStorage(); }

template <> TextureStorage &Texture<3>::defaultStorage() { return defaultResidentStorage(); }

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

void TextureBuffer::create(u32 buffer_id, u32 internal_format) {
    GLuint texture_id = 0;
    glGenTextures(1, &texture_id);
    glBindTexture(GL_TEXTURE_BUFFER, texture_id);
    glTexBuffer(GL_TEXTURE_BUFFER, internal_format, buffer_id);
    glBindTexture(GL_TEXTURE_BUFFER, 0);
    adoptCompatibilityTexture(texture_id, GL_TEXTURE_BUFFER);
}

} // namespace vernon::render
