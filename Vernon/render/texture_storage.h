#ifndef VERNON_RENDER_TEXTURE_STORAGE_H
#define VERNON_RENDER_TEXTURE_STORAGE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <string>

namespace vernon::render {

class GraphicsDevice;

enum class TextureTarget : u8 { Texture2D, Texture3D, TextureCubeMap, TextureBuffer, Count };
enum class TextureCubeFace : u8 { PositiveX, NegativeX, PositiveY, NegativeY, PositiveZ, NegativeZ, Count };
enum class TextureFormat : u8 {
    R,
    RG,
    RGB,
    RGBA,
    R8,
    RG8,
    RGB8,
    RGBA8,
    SRGB8Alpha8,
    RGBA16F,
    RGBA32F,
    R11G11B10F,
    Depth32F,
    Count,
};
enum class TexturePixelFormat : u8 { R, RG, RGB, BGR, RGBA, BGRA, Depth, DepthStencil, Count };
enum class TextureDataType : u8 { UInt8, Float32, Count };
enum class TextureUsage : u8 { Sampled, RenderTarget, SampledRenderTarget, Count };
enum class TextureWrapMode : u8 { Repeat, ClampToEdge, MirroredRepeat, Count };
enum class TextureFilterMode : u8 {
    Nearest,
    Linear,
    NearestMipmapNearest,
    LinearMipmapLinear,
    LinearMipmapNearest,
    NearestMipmapLinear,
    Count,
};

template <typename Enum> constexpr bool validTextureEnum(Enum value) {
    return static_cast<usize>(value) < static_cast<usize>(Enum::Count);
}

template <typename T, usize Size> constexpr std::array<T, Size> filledTextureArray(T value) {
    std::array<T, Size> result{};
    for (T &item : result) {
        item = value;
    }
    return result;
}

template <i32 SAMPLER_DIM> struct TextureSamplerDescriptor {
    static_assert(SAMPLER_DIM == 2 || SAMPLER_DIM == 3, "Dimension must be 2 or 3");
    std::array<TextureWrapMode, SAMPLER_DIM> wrap =
        filledTextureArray<TextureWrapMode, SAMPLER_DIM>(TextureWrapMode::Repeat);
    TextureFilterMode min_filter{TextureFilterMode::LinearMipmapLinear};
    TextureFilterMode mag_filter{TextureFilterMode::Linear};
};

template <i32 SIZE_DIM, i32 SAMPLER_DIM> struct TextureDescriptor {
    static_assert(SIZE_DIM > 0, "Size dimension must be positive");
    std::array<u32, SIZE_DIM> size = filledTextureArray<u32, SIZE_DIM>(1);
    TextureFormat format{TextureFormat::RGBA};
    TexturePixelFormat pixel_format{TexturePixelFormat::RGBA};
    TextureDataType data_type{TextureDataType::UInt8};
    TextureUsage usage{TextureUsage::Sampled};
    TextureSamplerDescriptor<SAMPLER_DIM> sampler;
    bool generate_mipmaps{true};
};

template <i32 SIZE_DIM, i32 SAMPLER_DIM>
constexpr bool validTextureDescriptorEnums(const TextureDescriptor<SIZE_DIM, SAMPLER_DIM> &descriptor) {
    if (!validTextureEnum(descriptor.format) || !validTextureEnum(descriptor.pixel_format) ||
        !validTextureEnum(descriptor.data_type) || !validTextureEnum(descriptor.usage) ||
        !validTextureEnum(descriptor.sampler.min_filter) || !validTextureEnum(descriptor.sampler.mag_filter)) {
        return false;
    }
    return std::all_of(descriptor.sampler.wrap.begin(), descriptor.sampler.wrap.end(),
                       [](TextureWrapMode mode) { return validTextureEnum(mode); });
}

template <i32 SIZE_DIM, i32 DATA_DIM> struct TextureMipUpload {
    static_assert(SIZE_DIM > 0 && DATA_DIM > 0, "Upload dimensions must be positive");
    u32 level{0};
    std::array<u32, SIZE_DIM> size = filledTextureArray<u32, SIZE_DIM>(1);
    std::array<const void *, DATA_DIM> data{};
};

template <typename Upload> struct TextureMipUploadBatch {
    const Upload *uploads{nullptr};
    usize count{0};
};

using TextureSamplerDescriptor2D = TextureSamplerDescriptor<2>;
using TextureSamplerDescriptor3D = TextureSamplerDescriptor<3>;
using Texture2DDescriptor = TextureDescriptor<2, 2>;
using Texture3DDescriptor = TextureDescriptor<3, 3>;
// CubeMap descriptors store the square face size once.
using TextureCubeMapDescriptor = TextureDescriptor<1, 3>;
using Texture2DMipUpload = TextureMipUpload<2, 1>;
using Texture3DMipUpload = TextureMipUpload<3, 1>;
inline constexpr usize texture_cube_face_count = 6;
using TextureCubeMapMipUpload = TextureMipUpload<1, texture_cube_face_count>;
using Texture2DMipUploadBatch = TextureMipUploadBatch<Texture2DMipUpload>;
using Texture3DMipUploadBatch = TextureMipUploadBatch<Texture3DMipUpload>;
using TextureCubeMapMipUploadBatch = TextureMipUploadBatch<TextureCubeMapMipUpload>;

struct StorageTextureHandle {
    u32 index{std::numeric_limits<u32>::max()};
    u32 generation{0};

    bool valid() const { return index != std::numeric_limits<u32>::max() && generation != 0; }
    friend bool operator==(const StorageTextureHandle &lhs, const StorageTextureHandle &rhs) {
        return lhs.index == rhs.index && lhs.generation == rhs.generation;
    }
};

enum class TextureStorageKind : u8 { Resident, Virtual };

class TextureStorage {
public:
    TextureStorage();
    TextureStorage(const TextureStorage &) = delete;
    TextureStorage &operator=(const TextureStorage &) = delete;
    TextureStorage(TextureStorage &&) = delete;
    TextureStorage &operator=(TextureStorage &&) = delete;

    virtual Result<StorageTextureHandle, std::string> create(const Texture2DDescriptor &descriptor,
                                                             Texture2DMipUploadBatch uploads) = 0;
    virtual Result<StorageTextureHandle, std::string> create(const Texture3DDescriptor &descriptor,
                                                             Texture3DMipUploadBatch uploads) = 0;
    virtual Result<StorageTextureHandle, std::string> create(const TextureCubeMapDescriptor &descriptor,
                                                             TextureCubeMapMipUploadBatch uploads) = 0;
    virtual void release(StorageTextureHandle handle) = 0;
    virtual Result<Unit, std::string> bind(StorageTextureHandle handle, u32 texture_unit) const = 0;
    virtual Result<u64, std::string> nativeHandle(StorageTextureHandle handle) const = 0;
    virtual bool valid(StorageTextureHandle handle) const = 0;
    virtual TextureStorageKind kind() const = 0;
    virtual void update() {}
    virtual void flush() = 0;
    virtual void clear() = 0;
    virtual usize activeResourceCount() const = 0;
    virtual ~TextureStorage();

    static bool isLive(const TextureStorage *storage);
};

struct TextureResource {
    TextureResource() = default;
    TextureResource(const TextureResource &) = delete;
    TextureResource &operator=(const TextureResource &) = delete;
    TextureResource(TextureResource &&) = delete;
    TextureResource &operator=(TextureResource &&) = delete;

    TextureStorage *owner{nullptr};
    StorageTextureHandle allocation;

    // Texture buffers remain an explicit OpenGL compatibility path.
    u64 compatibility_native_handle{0};
    std::function<void(u64)> compatibility_release;

    bool valid() const;
    ~TextureResource();
};

class ResidentTextureStorage final : public TextureStorage {
public:
    explicit ResidentTextureStorage(GraphicsDevice &device);
    ResidentTextureStorage(const ResidentTextureStorage &) = delete;
    ResidentTextureStorage &operator=(const ResidentTextureStorage &) = delete;
    ResidentTextureStorage(ResidentTextureStorage &&) = delete;
    ResidentTextureStorage &operator=(ResidentTextureStorage &&) = delete;
    ~ResidentTextureStorage() override;

    Result<StorageTextureHandle, std::string> create(const Texture2DDescriptor &descriptor,
                                                     Texture2DMipUploadBatch uploads) override;
    Result<StorageTextureHandle, std::string> create(const Texture3DDescriptor &descriptor,
                                                     Texture3DMipUploadBatch uploads) override;
    Result<StorageTextureHandle, std::string> create(const TextureCubeMapDescriptor &descriptor,
                                                     TextureCubeMapMipUploadBatch uploads) override;
    void release(StorageTextureHandle handle) override;
    Result<Unit, std::string> bind(StorageTextureHandle handle, u32 texture_unit) const override;
    Result<u64, std::string> nativeHandle(StorageTextureHandle handle) const override;
    bool valid(StorageTextureHandle handle) const override;
    TextureStorageKind kind() const override { return TextureStorageKind::Resident; }
    void flush() override;
    void clear() override;
    usize activeResourceCount() const override { return active_resource_count_; }

private:
    struct Slot;
    struct State;
    const Slot *slot(StorageTextureHandle handle) const;
    Slot *slot(StorageTextureHandle handle);
    template <typename Descriptor, typename Upload>
    Result<StorageTextureHandle, std::string> createTyped(const Descriptor &descriptor,
                                                          TextureMipUploadBatch<Upload> uploads);

    GraphicsDevice &device_;
    std::unique_ptr<State> state_;
    usize active_resource_count_{0};
};

class VirtualTextureStorage final : public TextureStorage {
public:
    explicit VirtualTextureStorage(GraphicsDevice &device) : device_(device) {}

    Result<StorageTextureHandle, std::string> create(const Texture2DDescriptor &descriptor,
                                                     Texture2DMipUploadBatch uploads) override;
    Result<StorageTextureHandle, std::string> create(const Texture3DDescriptor &descriptor,
                                                     Texture3DMipUploadBatch uploads) override;
    Result<StorageTextureHandle, std::string> create(const TextureCubeMapDescriptor &descriptor,
                                                     TextureCubeMapMipUploadBatch uploads) override;
    void release(StorageTextureHandle) override {}
    Result<Unit, std::string> bind(StorageTextureHandle, u32) const override;
    Result<u64, std::string> nativeHandle(StorageTextureHandle) const override;
    bool valid(StorageTextureHandle) const override { return false; }
    TextureStorageKind kind() const override { return TextureStorageKind::Virtual; }
    void update() override {}
    void flush() override {}
    void clear() override {}
    usize activeResourceCount() const override { return 0; }

private:
    GraphicsDevice &device_;
};

} // namespace vernon::render

#endif
