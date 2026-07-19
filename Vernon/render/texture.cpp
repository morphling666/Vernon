#include "texture.h"
#include "backends/OpenGL/opengl_graphics_device.h"
#include "render/graphics_runtime.h"

namespace vernon::render {
namespace {

template <typename Descriptor, typename Upload>
Result<std::shared_ptr<TextureResource>, std::string>
createResource(TextureStorage &storage, const Descriptor &descriptor, TextureMipUploadBatch<Upload> uploads) {
    auto allocation = storage.create(descriptor, uploads);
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
createTextureResource(TextureStorage &storage, const Texture2DDescriptor &descriptor, Texture2DMipUploadBatch uploads) {
    return createResource(storage, descriptor, uploads);
}

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture3DDescriptor &descriptor, Texture3DMipUploadBatch uploads) {
    return createResource(storage, descriptor, uploads);
}

Result<std::shared_ptr<TextureResource>, std::string> createTextureResource(TextureStorage &storage,
                                                                            const TextureCubeMapDescriptor &descriptor,
                                                                            TextureCubeMapMipUploadBatch uploads) {
    return createResource(storage, descriptor, uploads);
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
    glBindTexture(OpenGLGraphicsDevice::nativeTarget(texture_target_),
                  static_cast<GLuint>(resource_->compatibility_native_handle));
}

void TextureTrait::adoptCompatibilityTexture(GLuint texture_id, TextureTarget target) {
    auto resource = std::make_shared<TextureResource>();
    resource->compatibility_native_handle = texture_id;
    resource->compatibility_release = [](u64 native_handle) {
        const GLuint id = static_cast<GLuint>(native_handle);
        glDeleteTextures(1, &id);
    };
    texture_target_ = target;
    resource_ = std::move(resource);
}

template <> TextureStorage &Texture<2>::defaultStorage() { return GraphicsRuntime::residentTextures(); }

template <> TextureStorage &Texture<3>::defaultStorage() { return GraphicsRuntime::residentTextures(); }

TextureCubeMap::TextureCubeMap() {
    texture_target_ = TextureTarget::TextureCubeMap;
    descriptor_.sampler.wrap.fill(TextureWrapMode::ClampToEdge);
    descriptor_.sampler.min_filter = TextureFilterMode::Linear;
    descriptor_.sampler.mag_filter = TextureFilterMode::Linear;
}

Result<Unit, std::string> TextureCubeMap::createTexture(TextureStorage &storage,
                                                        const TextureCubeMapDescriptor &descriptor,
                                                        TextureCubeMapMipUploadBatch uploads) {
    auto created = createTextureResource(storage, descriptor, uploads);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    descriptor_ = descriptor;
    resource_ = std::move(created).unwrap();
    return Ok(unit);
}

void TextureBuffer::create(GLuint buffer_id, GLenum internal_format) {
    GLuint texture_id = 0;
    glGenTextures(1, &texture_id);
    glBindTexture(GL_TEXTURE_BUFFER, texture_id);
    glTexBuffer(GL_TEXTURE_BUFFER, internal_format, buffer_id);
    glBindTexture(GL_TEXTURE_BUFFER, 0);
    adoptCompatibilityTexture(texture_id, TextureTarget::TextureBuffer);
}

} // namespace vernon::render
