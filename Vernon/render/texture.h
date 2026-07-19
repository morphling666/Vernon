#ifndef TEXTURE_H
#define TEXTURE_H

#include "backends/OpenGL/opengl_graphics_device.h"
#include "backends/OpenGL/opengl_impl.h"
#include "render/texture_storage.h"

#include <Eigen/Eigen>

#include <array>
#include <memory>
#include <string>

namespace vernon::render {

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture2DDescriptor &descriptor, Texture2DMipUploadBatch uploads);
Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture3DDescriptor &descriptor, Texture3DMipUploadBatch uploads);
Result<std::shared_ptr<TextureResource>, std::string> createTextureResource(TextureStorage &storage,
                                                                            const TextureCubeMapDescriptor &descriptor,
                                                                            TextureCubeMapMipUploadBatch uploads);

class TextureTrait {
public:
    bool valid() const { return resource_ != nullptr && resource_->valid(); }
    GLuint textureId() const;

    void bindTexture(GLenum texture_unit) const;
    void releaseTexture() { resource_.reset(); }

    TextureStorage *storageOwner() const { return resource_ != nullptr ? resource_->owner : nullptr; }
    StorageTextureHandle storageHandle() const {
        return resource_ != nullptr ? resource_->allocation : StorageTextureHandle{};
    }

    virtual ~TextureTrait() = default;

protected:
    TextureTrait() = default;
    TextureTrait(const TextureTrait &) = default;
    TextureTrait &operator=(const TextureTrait &) = default;
    TextureTrait(TextureTrait &&) noexcept = default;
    TextureTrait &operator=(TextureTrait &&) noexcept = default;

    void adoptCompatibilityTexture(GLuint texture_id, TextureTarget texture_target);

    std::shared_ptr<TextureResource> resource_;
    TextureTarget texture_target_{TextureTarget::Texture2D};
};

template <int DIM = 2> class Texture : public TextureTrait {
    static_assert(DIM == 2 || DIM == 3, "Only Texture2D and Texture3D are supported");

public:
    Texture() {
        if constexpr (DIM == 2) {
            texture_target_ = TextureTarget::Texture2D;
        } else {
            texture_target_ = TextureTarget::Texture3D;
        }
    }

    Texture(const Texture &) = default;
    Texture(Texture &&) noexcept = default;
    Texture &operator=(const Texture &) = default;
    Texture &operator=(Texture &&) noexcept = default;

    Result<Unit, std::string> createTexture(TextureStorage &storage, const TextureDescriptor<DIM, DIM> &descriptor,
                                            TextureMipUploadBatch<TextureMipUpload<DIM, 1>> uploads) {
        auto created = createTextureResource(storage, descriptor, uploads);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        descriptor_ = descriptor;
        resource_ = std::move(created).unwrap();
        return Ok(unit);
    }

    void createTexture(const TextureDescriptor<DIM, DIM> &descriptor, const void *data = nullptr) {
        TextureMipUpload<DIM, 1> upload{0, descriptor.size, {data}};
        auto result = createTexture(defaultStorage(), descriptor, {&upload, 1});
        if (!result) {
            utils::raw_panic(result.unwrap_err());
        }
    }

    void createTexture(const Eigen::Vector3f &color) {
        std::array<u8, 4> single_color = {static_cast<u8>(color.x() * 255), static_cast<u8>(color.y() * 255),
                                          static_cast<u8>(color.z() * 255), 255};
        TextureDescriptor<DIM, DIM> descriptor;
        descriptor.size[0] = 1;
        descriptor.size[1] = 1;
        if constexpr (DIM == 3) {
            descriptor.size[2] = 1;
        }
        descriptor.format = TextureFormat::RGBA;
        descriptor.pixel_format = TexturePixelFormat::RGBA;
        descriptor.sampler = descriptor_.sampler;
        createTexture(descriptor, single_color.data());
    }

    using TextureTrait::bindTexture;
    static void bindTexture(GLenum texture_unit, GLenum target_type, GLuint texture_id) {
        glActiveTexture(texture_unit);
        glBindTexture(target_type, texture_id);
    }
    static void releaseResource(GLuint texture_id) { glDeleteTextures(1, &texture_id); }

    const TextureDescriptor<DIM, DIM> &descriptor() const { return descriptor_; }

private:
    static TextureStorage &defaultStorage();

    TextureDescriptor<DIM, DIM> descriptor_;
};

using Texture2D = Texture<2>;
using Texture3D = Texture<3>;

class TextureCubeMap : public TextureTrait {
public:
    TextureCubeMap();
    TextureCubeMap(const TextureCubeMap &) = default;
    TextureCubeMap(TextureCubeMap &&) noexcept = default;
    TextureCubeMap &operator=(const TextureCubeMap &) = default;
    TextureCubeMap &operator=(TextureCubeMap &&) noexcept = default;

    Result<Unit, std::string> createTexture(TextureStorage &storage, const TextureCubeMapDescriptor &descriptor,
                                            TextureCubeMapMipUploadBatch uploads);
    const TextureCubeMapDescriptor &descriptor() const { return descriptor_; }

private:
    TextureCubeMapDescriptor descriptor_;
};

class TextureBuffer : public TextureTrait {
public:
    TextureBuffer() = default;
    TextureBuffer(const TextureBuffer &) = default;
    TextureBuffer(TextureBuffer &&) noexcept = default;
    TextureBuffer &operator=(const TextureBuffer &) = default;
    TextureBuffer &operator=(TextureBuffer &&) noexcept = default;

    void create(GLuint buffer_id, GLenum internal_format = GL_RGBA32F);
};

} // namespace vernon::render

#endif
