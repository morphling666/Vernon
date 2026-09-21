#ifndef VERNON_RENDER_TEXTURE_H
#define VERNON_RENDER_TEXTURE_H

#include "backends/OpenGL/opengl_impl.h"
#include "render/texture_storage.h"

#include <Eigen/Eigen>

#include <array>
#include <memory>
#include <string>

namespace vernon::render {

Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture2DDescriptor &descriptor,
                      const SamplerDescriptor2D &sampler, Texture2DUploadBatch uploads, bool generate_mipmaps);
Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const Texture3DDescriptor &descriptor,
                      const SamplerDescriptor3D &sampler, Texture3DUploadBatch uploads, bool generate_mipmaps);
Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const TextureCubeMapDescriptor &descriptor,
                      const SamplerDescriptor3D &sampler, TextureCubeUploadBatch uploads, bool generate_mipmaps);

class TextureTrait {
public:
    bool valid() const { return resource_ != nullptr && resource_->valid(); }
    GLuint textureId() const;
    Result<DeviceTextureHandle, std::string> deviceHandle() const;
    Result<DeviceTextureViewHandle, std::string> deviceViewHandle() const;
    Result<DeviceSamplerHandle, std::string> deviceSamplerHandle() const;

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

    void adoptCompatibilityTexture(GLuint texture_id, GLenum texture_target);

    std::shared_ptr<TextureResource> resource_;
    GLenum compatibility_target_{GL_TEXTURE_2D};
};

template <int DIM = 2> class Texture : public TextureTrait {
    static_assert(DIM == 2 || DIM == 3, "Only Texture2D and Texture3D are supported");

public:
    using UploadDescriptor = std::conditional_t<DIM == 2, Texture2DUploadDescriptor, Texture3DUploadDescriptor>;

    Texture() {
        if constexpr (DIM == 2) {
            compatibility_target_ = GL_TEXTURE_2D;
        } else {
            compatibility_target_ = GL_TEXTURE_3D;
        }
    }

    Texture(const Texture &) = default;
    Texture(Texture &&) noexcept = default;
    Texture &operator=(const Texture &) = default;
    Texture &operator=(Texture &&) noexcept = default;

    Result<Unit, std::string> createTexture(TextureStorage &storage, const TextureDescriptor<DIM> &descriptor,
                                            TextureUploadBatch<UploadDescriptor> uploads,
                                            const SamplerDescriptor<DIM> &sampler = {}, bool generate_mipmaps = false) {
        auto created = createTextureResource(storage, descriptor, sampler, uploads, generate_mipmaps);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        descriptor_ = descriptor;
        default_sampler_ = sampler;
        resource_ = std::move(created).unwrap();
        return Ok(unit);
    }

    void createTexture(const TextureDescriptor<DIM> &descriptor, const void *data = nullptr,
                       TextureDataFormat data_format = TextureDataFormat::RGBA,
                       TextureDataType data_type = TextureDataType::UInt8, const SamplerDescriptor<DIM> &sampler = {},
                       bool generate_mipmaps = false) {
        UploadDescriptor upload;
        upload.size = descriptor.size;
        upload.data_format = data_format;
        upload.data_type = data_type;
        upload.data = data;
        const TextureUploadBatch<UploadDescriptor> uploads =
            data != nullptr ? TextureUploadBatch<UploadDescriptor>{&upload, 1} : TextureUploadBatch<UploadDescriptor>{};
        auto result = createTexture(defaultStorage(), descriptor, uploads, sampler, generate_mipmaps);
        if (!result) {
            utils::raw_panic(result.unwrap_err());
        }
    }

    void createTexture(const TextureDescriptor<DIM> &descriptor, const SamplerDescriptor<DIM> &sampler,
                       bool generate_mipmaps = false) {
        auto result = createTexture(defaultStorage(), descriptor, {}, sampler, generate_mipmaps);
        if (!result) {
            utils::raw_panic(result.unwrap_err());
        }
    }

    void createTexture(const Eigen::Vector3f &color) {
        std::array<u8, 4> single_color = {static_cast<u8>(color.x() * 255), static_cast<u8>(color.y() * 255),
                                          static_cast<u8>(color.z() * 255), 255};
        TextureDescriptor<DIM> descriptor;
        descriptor.size[0] = 1;
        descriptor.size[1] = 1;
        if constexpr (DIM == 3) {
            descriptor.size[2] = 1;
        }
        descriptor.format = TextureFormat::RGBA8UNorm;
        createTexture(descriptor, single_color.data(), TextureDataFormat::RGBA, TextureDataType::UInt8,
                      default_sampler_);
    }

    using TextureTrait::bindTexture;
    static void bindTexture(GLenum texture_unit, GLenum target_type, GLuint texture_id) {
        glActiveTexture(texture_unit);
        glBindTexture(target_type, texture_id);
    }

    const TextureDescriptor<DIM> &descriptor() const { return descriptor_; }
    const SamplerDescriptor<DIM> &defaultSampler() const { return default_sampler_; }

private:
    static TextureStorage &defaultStorage();

    TextureDescriptor<DIM> descriptor_;
    SamplerDescriptor<DIM> default_sampler_;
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
                                            TextureCubeUploadBatch uploads, const SamplerDescriptor3D &sampler = {},
                                            bool generate_mipmaps = false);
    const TextureCubeMapDescriptor &descriptor() const { return descriptor_; }
    const SamplerDescriptor3D &defaultSampler() const { return default_sampler_; }

private:
    TextureCubeMapDescriptor descriptor_;
    SamplerDescriptor3D default_sampler_;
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
