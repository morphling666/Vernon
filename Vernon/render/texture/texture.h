#ifndef VERNON_RENDER_TEXTURE_H
#define VERNON_RENDER_TEXTURE_H

#include "render/texture/texture_storage.h"

#include <Eigen/Eigen>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

std::shared_ptr<TextureResource> storageTextureResource(TextureStorage &storage, StorageTextureHandle allocation);
Result<std::shared_ptr<TextureResource>, std::string>
createTextureResource(TextureStorage &storage, const TextureCreateInfo &info, const SamplerDescriptor3D &sampler,
                      TextureUploads uploads, bool generate_mipmaps);

class TextureTrait {
public:
    bool valid() const { return resource_ != nullptr && resource_->valid(); }
    u32 textureId() const;
    Result<DeviceTextureHandle, std::string> deviceHandle() const;
    Result<DeviceTextureViewHandle, std::string> deviceViewHandle() const;
    Result<DeviceSamplerHandle, std::string> deviceSamplerHandle() const;

    void bindTexture(u32 texture_unit) const;
    static void bindTexture(u32 texture_unit, u32 target_type, u32 texture_id);
    void releaseTexture() { resource_.reset(); }

    /// None for compatibility textures adopted from raw OpenGL objects, which have no storage view.
    Option<TextureDimension> dimension() const { return dimension_; }
    const std::shared_ptr<TextureResource> &resource() const { return resource_; }
    TextureStorage *storageOwner() const { return resource_ != nullptr ? resource_->owner : nullptr; }
    StorageTextureHandle storageHandle() const {
        return resource_ != nullptr ? resource_->allocation : StorageTextureHandle{};
    }

    virtual ~TextureTrait() = default;

protected:
    TextureTrait() = default;
    explicit TextureTrait(TextureDimension dimension) : dimension_(dimension) {}
    TextureTrait(const TextureTrait &) = default;
    TextureTrait &operator=(const TextureTrait &) = default;
    TextureTrait(TextureTrait &&) noexcept = default;
    TextureTrait &operator=(TextureTrait &&) noexcept = default;

    void adoptCompatibilityTexture(u32 texture_id, u32 texture_target);

    std::shared_ptr<TextureResource> resource_;
    u32 compatibility_target_{};

private:
    Option<TextureDimension> dimension_;
};

/// Storage-backed texture of one dimension. `Descriptor` and `Upload` are the user-facing shape and region types;
/// both convert to the storage-level `TextureCreateInfo` and `TextureUpload`.
template <typename Descriptor, typename Upload, typename Sampler> class TypedTexture : public TextureTrait {
public:
    using DescriptorType = Descriptor;
    using UploadDescriptor = Upload;
    using SamplerType = Sampler;
    static constexpr TextureDimension texture_dimension = Upload::dimension;

    TypedTexture() : TextureTrait(texture_dimension) {}

    static constexpr Sampler defaultTextureSampler() {
        Sampler sampler{};
        if (cubeTextureDimension(texture_dimension)) {
            for (SamplerAddressMode &mode : sampler.address_modes) {
                mode = SamplerAddressMode::ClampToEdge;
            }
        }
        return sampler;
    }

    Result<Unit, std::string> createTexture(TextureStorage &storage, const Descriptor &descriptor,
                                            TextureUploadBatch<Upload> uploads,
                                            const Sampler &sampler = defaultTextureSampler(),
                                            bool generate_mipmaps = false) {
        if (!validTextureDescriptor(descriptor)) {
            return Err("Texture descriptor is invalid");
        }
        auto converted = storageUploads(uploads);
        if (!converted) {
            return Err(std::move(converted).unwrap_err());
        }
        const std::vector<TextureUpload> &regions = converted.unwrap();
        auto created = createTextureResource(storage, textureCreateInfo(descriptor), samplerDescriptor3D(sampler),
                                             TextureUploads{regions.data(), regions.size()}, generate_mipmaps);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        descriptor_ = descriptor;
        default_sampler_ = sampler;
        resource_ = std::move(created).unwrap();
        return Ok(unit);
    }

    /// Creates from a storage-level request, such as a compiled texture asset of this type's dimension.
    Result<Unit, std::string> createTexture(TextureStorage &storage, const TextureCreateInfo &info,
                                            TextureUploads uploads, const SamplerDescriptor3D &sampler,
                                            bool generate_mipmaps = false) {
        if (info.dimension != texture_dimension) {
            return Err("Texture create info does not match the texture dimension");
        }
        Option<Descriptor> descriptor = typedTextureDescriptor<Descriptor>(info);
        if (!descriptor) {
            return Err("Texture create info is invalid");
        }
        auto created = createTextureResource(storage, info, sampler, uploads, generate_mipmaps);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        descriptor_ = std::move(descriptor).unwrap();
        default_sampler_ = typedSamplerDescriptor<Sampler>(sampler);
        resource_ = std::move(created).unwrap();
        return Ok(unit);
    }

    Result<Unit, std::string> uploadTexture(TextureUploadBatch<Upload> uploads) {
        if (resource_ == nullptr || resource_->owner == nullptr || !TextureStorage::isLive(resource_->owner)) {
            return Err("Texture is not backed by a live storage allocation");
        }
        auto converted = storageUploads(uploads);
        if (!converted) {
            return Err(std::move(converted).unwrap_err());
        }
        const std::vector<TextureUpload> &regions = converted.unwrap();
        return resource_->owner->upload(resource_->allocation, TextureUploads{regions.data(), regions.size()});
    }

    /// Adopts an image another owner created; `descriptor` must describe it, and the texture has no device sampler.
    Result<Unit, std::string> adoptTexture(ImportedTextureStorage &storage, const Descriptor &descriptor,
                                           DeviceTextureHandle image, DeviceTextureViewHandle view) {
        if (!validTextureDescriptor(descriptor)) {
            return Err("Texture descriptor is invalid");
        }
        auto adopted = storage.adopt(image, view);
        if (!adopted) {
            return Err(std::move(adopted).unwrap_err());
        }
        descriptor_ = descriptor;
        default_sampler_ = defaultTextureSampler();
        resource_ = storageTextureResource(storage, adopted.unwrap());
        return Ok(unit);
    }

    const Descriptor &descriptor() const { return descriptor_; }
    const Sampler &defaultSampler() const { return default_sampler_; }

protected:
    Descriptor descriptor_{};
    Sampler default_sampler_{defaultTextureSampler()};

private:
    static Result<std::vector<TextureUpload>, std::string> storageUploads(TextureUploadBatch<Upload> uploads) {
        if (uploads.count != 0 && uploads.uploads == nullptr) {
            return Err("Texture upload batch has a null data pointer");
        }
        std::vector<TextureUpload> converted;
        converted.reserve(uploads.count);
        for (usize index = 0; index < uploads.count; ++index) {
            converted.push_back(textureUpload(uploads.uploads[index]));
        }
        return Ok(std::move(converted));
    }
};

template <int DIM = 2>
class Texture : public TypedTexture<TextureDescriptor<DIM>,
                                    std::conditional_t<DIM == 2, Texture2DUploadDescriptor, Texture3DUploadDescriptor>,
                                    SamplerDescriptor<DIM>> {
    static_assert(DIM == 2 || DIM == 3, "Only Texture2D and Texture3D are supported");
    using Base = TypedTexture<TextureDescriptor<DIM>,
                              std::conditional_t<DIM == 2, Texture2DUploadDescriptor, Texture3DUploadDescriptor>,
                              SamplerDescriptor<DIM>>;

public:
    using Base::createTexture;
    using typename Base::UploadDescriptor;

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
                      this->default_sampler_);
    }

private:
    static TextureStorage &defaultStorage();
};

using Texture2D = Texture<2>;
using Texture3D = Texture<3>;
using TextureCubeMap = TypedTexture<TextureCubeMapDescriptor, TextureCubeUploadDescriptor, SamplerDescriptor3D>;
using Texture2DArray = TypedTexture<Texture2DArrayDescriptor, Texture2DArrayUploadDescriptor, SamplerDescriptor2D>;
using TextureCubeArray =
    TypedTexture<TextureCubeArrayDescriptor, TextureCubeArrayUploadDescriptor, SamplerDescriptor3D>;

class TextureBuffer : public TextureTrait {
public:
    TextureBuffer() = default;
    TextureBuffer(const TextureBuffer &) = default;
    TextureBuffer(TextureBuffer &&) noexcept = default;
    TextureBuffer &operator=(const TextureBuffer &) = default;
    TextureBuffer &operator=(TextureBuffer &&) noexcept = default;

    void create(u32 buffer_id, u32 internal_format);
};

} // namespace vernon::render

#endif
