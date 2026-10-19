#ifndef VERNON_RENDER_TEXTURE_STORAGE_H
#define VERNON_RENDER_TEXTURE_STORAGE_H

#include "render/scene/generational_table.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRHI.h>

#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>

namespace vernon::render {

using DeviceTextureHandle = VernonRhiImage;
using DeviceTextureViewHandle = VernonRhiImageView;
using DeviceSamplerHandle = VernonRhiSampler;

inline bool operator==(DeviceTextureHandle lhs, DeviceTextureHandle rhs) {
    return lhs.index == rhs.index && lhs.generation == rhs.generation;
}

inline bool operator!=(DeviceTextureHandle lhs, DeviceTextureHandle rhs) { return !(lhs == rhs); }

enum class TextureDimension : u8 { Texture2D, Texture3D, Cube, Texture2DArray, CubeArray, Count };
enum class TextureCubeFace : u8 { PositiveX, NegativeX, PositiveY, NegativeY, PositiveZ, NegativeZ, Count };
enum class TextureFormat : u8 {
    R8UNorm,
    RG8UNorm,
    RGBA8UNorm,
    RGBA8SRGB,
    R16Float,
    RGBA16Float,
    R32Float,
    RGBA32Float,
    D32Float,
    RGB8UNorm,
    RG32Float,
    RGB32Float,
    R11G11B10Float,
    D32FloatS8UInt,
    R32UInt,
    Count,
};
enum class TextureDataFormat : u8 { R, RG, RGB, BGR, RGBA, BGRA, Depth, DepthStencil, Stencil, Count };
enum class TextureDataType : u8 { UInt8, Float16, Float32, UInt32, Count };
enum class TextureUsage : u32 {
    None = 0,
    TransferSource = 1U << 0U,
    TransferDestination = 1U << 1U,
    Sampled = 1U << 2U,
    Storage = 1U << 3U,
    ColorAttachment = 1U << 4U,
    DepthStencilAttachment = 1U << 5U,
};
enum class TextureAspect : u8 { Color = 1U << 0U, Depth = 1U << 1U, Stencil = 1U << 2U };
enum class SamplerAddressMode : u8 { Repeat, ClampToEdge, MirroredRepeat, Count };
enum class SamplerFilter : u8 { Nearest, Linear, Count };
enum class SamplerMipmapMode : u8 { Nearest, Linear, Count };

template <typename Enum> constexpr bool validTextureEnum(Enum value) {
    return static_cast<usize>(value) < static_cast<usize>(Enum::Count);
}

constexpr TextureUsage operator|(TextureUsage lhs, TextureUsage rhs) {
    return static_cast<TextureUsage>(static_cast<u32>(lhs) | static_cast<u32>(rhs));
}

constexpr TextureUsage operator&(TextureUsage lhs, TextureUsage rhs) {
    return static_cast<TextureUsage>(static_cast<u32>(lhs) & static_cast<u32>(rhs));
}

constexpr TextureAspect operator|(TextureAspect lhs, TextureAspect rhs) {
    return static_cast<TextureAspect>(static_cast<u8>(lhs) | static_cast<u8>(rhs));
}

constexpr TextureAspect operator&(TextureAspect lhs, TextureAspect rhs) {
    return static_cast<TextureAspect>(static_cast<u8>(lhs) & static_cast<u8>(rhs));
}

constexpr bool textureAspectContains(TextureAspect available, TextureAspect required) {
    return (available & required) == required;
}

constexpr bool validTextureAspect(TextureAspect aspect) {
    constexpr u8 valid_bits = static_cast<u8>(TextureAspect::Color) | static_cast<u8>(TextureAspect::Depth) |
                              static_cast<u8>(TextureAspect::Stencil);
    const u8 value = static_cast<u8>(aspect);
    return value != 0 && (value & ~valid_bits) == 0;
}

constexpr bool textureUsageContains(TextureUsage usage, TextureUsage required) {
    return (usage & required) == required;
}

constexpr bool validTextureUsage(TextureUsage usage) {
    constexpr u32 valid_bits =
        static_cast<u32>(TextureUsage::TransferSource) | static_cast<u32>(TextureUsage::TransferDestination) |
        static_cast<u32>(TextureUsage::Sampled) | static_cast<u32>(TextureUsage::Storage) |
        static_cast<u32>(TextureUsage::ColorAttachment) | static_cast<u32>(TextureUsage::DepthStencilAttachment);
    const u32 value = static_cast<u32>(usage);
    return value != 0 && (value & ~valid_bits) == 0;
}

constexpr bool isDepthTextureFormat(TextureFormat format) {
    return format == TextureFormat::D32Float || format == TextureFormat::D32FloatS8UInt;
}

constexpr u32 textureRhiAspect(TextureAspect aspect) {
    u32 result = 0;
    if ((static_cast<u8>(aspect) & static_cast<u8>(TextureAspect::Color)) != 0)
        result |= VERNON_RHI_IMAGE_ASPECT_COLOR;
    if ((static_cast<u8>(aspect) & static_cast<u8>(TextureAspect::Depth)) != 0)
        result |= VERNON_RHI_IMAGE_ASPECT_DEPTH;
    if ((static_cast<u8>(aspect) & static_cast<u8>(TextureAspect::Stencil)) != 0)
        result |= VERNON_RHI_IMAGE_ASPECT_STENCIL;
    return result;
}

constexpr TextureAspect textureAspects(TextureFormat format) {
    return format == TextureFormat::D32Float         ? TextureAspect::Depth
           : format == TextureFormat::D32FloatS8UInt ? TextureAspect::Depth | TextureAspect::Stencil
                                                     : TextureAspect::Color;
}

constexpr VernonRhiFormat textureRhiFormat(TextureFormat format) {
    switch (format) {
    case TextureFormat::R8UNorm:
        return VERNON_RHI_FORMAT_R8_UNORM;
    case TextureFormat::RG8UNorm:
        return VERNON_RHI_FORMAT_RG8_UNORM;
    case TextureFormat::RGBA8UNorm:
        return VERNON_RHI_FORMAT_RGBA8_UNORM;
    case TextureFormat::RGBA8SRGB:
        return VERNON_RHI_FORMAT_RGBA8_SRGB;
    case TextureFormat::R16Float:
        return VERNON_RHI_FORMAT_R16_FLOAT;
    case TextureFormat::RGBA16Float:
        return VERNON_RHI_FORMAT_RGBA16_FLOAT;
    case TextureFormat::R32Float:
        return VERNON_RHI_FORMAT_R32_FLOAT;
    case TextureFormat::RGBA32Float:
        return VERNON_RHI_FORMAT_RGBA32_FLOAT;
    case TextureFormat::D32Float:
        return VERNON_RHI_FORMAT_D32_FLOAT;
    case TextureFormat::RGB8UNorm:
        return VERNON_RHI_FORMAT_RGB8_UNORM;
    case TextureFormat::RG32Float:
        return VERNON_RHI_FORMAT_RG32_FLOAT;
    case TextureFormat::RGB32Float:
        return VERNON_RHI_FORMAT_RGB32_FLOAT;
    case TextureFormat::R11G11B10Float:
        return VERNON_RHI_FORMAT_R11G11B10_FLOAT;
    case TextureFormat::D32FloatS8UInt:
        return VERNON_RHI_FORMAT_D32_FLOAT_S8_UINT;
    case TextureFormat::R32UInt:
        return VERNON_RHI_FORMAT_R32_UINT;
    case TextureFormat::Count:
        return VERNON_RHI_FORMAT_UNDEFINED;
    }
    return VERNON_RHI_FORMAT_UNDEFINED;
}

constexpr VernonRhiImageDimension textureRhiDimension(TextureDimension dimension) {
    switch (dimension) {
    case TextureDimension::Texture2D:
        return VERNON_RHI_IMAGE_2D;
    case TextureDimension::Texture3D:
        return VERNON_RHI_IMAGE_3D;
    case TextureDimension::Cube:
        return VERNON_RHI_IMAGE_CUBE;
    case TextureDimension::Texture2DArray:
        return VERNON_RHI_IMAGE_2D_ARRAY;
    case TextureDimension::CubeArray:
        return VERNON_RHI_IMAGE_CUBE_ARRAY;
    case TextureDimension::Count:
        break;
    }
    return VERNON_RHI_IMAGE_2D;
}

constexpr bool cubeTextureDimension(TextureDimension dimension) {
    return dimension == TextureDimension::Cube || dimension == TextureDimension::CubeArray;
}

constexpr VernonRhiImageDataFormat textureRhiDataFormat(TextureDataFormat format) {
    switch (format) {
    case TextureDataFormat::R:
        return VERNON_RHI_IMAGE_DATA_RED;
    case TextureDataFormat::RG:
        return VERNON_RHI_IMAGE_DATA_RG;
    case TextureDataFormat::RGB:
        return VERNON_RHI_IMAGE_DATA_RGB;
    case TextureDataFormat::BGR:
        return VERNON_RHI_IMAGE_DATA_BGR;
    case TextureDataFormat::RGBA:
        return VERNON_RHI_IMAGE_DATA_RGBA;
    case TextureDataFormat::BGRA:
        return VERNON_RHI_IMAGE_DATA_BGRA;
    case TextureDataFormat::Depth:
        return VERNON_RHI_IMAGE_DATA_DEPTH;
    case TextureDataFormat::DepthStencil:
        return VERNON_RHI_IMAGE_DATA_DEPTH_STENCIL;
    case TextureDataFormat::Stencil:
        return VERNON_RHI_IMAGE_DATA_STENCIL;
    case TextureDataFormat::Count:
        return VERNON_RHI_IMAGE_DATA_RED;
    }
    return VERNON_RHI_IMAGE_DATA_RED;
}

constexpr VernonRhiImageDataType textureRhiDataType(TextureDataType type) {
    switch (type) {
    case TextureDataType::UInt8:
        return VERNON_RHI_IMAGE_DATA_UINT8;
    case TextureDataType::Float16:
        return VERNON_RHI_IMAGE_DATA_FLOAT16;
    case TextureDataType::Float32:
        return VERNON_RHI_IMAGE_DATA_FLOAT32;
    case TextureDataType::UInt32:
        return VERNON_RHI_IMAGE_DATA_UINT32;
    case TextureDataType::Count:
        return VERNON_RHI_IMAGE_DATA_UINT8;
    }
    return VERNON_RHI_IMAGE_DATA_UINT8;
}

constexpr u32 samplerRhiFilter(SamplerFilter filter) {
    return filter == SamplerFilter::Linear ? VERNON_RHI_FILTER_LINEAR : VERNON_RHI_FILTER_NEAREST;
}

constexpr u32 samplerRhiMipmapMode(SamplerMipmapMode mode) {
    return mode == SamplerMipmapMode::Linear ? VERNON_RHI_FILTER_LINEAR : VERNON_RHI_FILTER_NEAREST;
}

constexpr u32 samplerRhiMinFilter(SamplerFilter filter, SamplerMipmapMode mipmap_mode) {
    if (filter == SamplerFilter::Nearest) {
        return mipmap_mode == SamplerMipmapMode::Linear ? VERNON_RHI_FILTER_NEAREST_MIPMAP_LINEAR
                                                        : VERNON_RHI_FILTER_NEAREST_MIPMAP_NEAREST;
    }
    return mipmap_mode == SamplerMipmapMode::Linear ? VERNON_RHI_FILTER_LINEAR_MIPMAP_LINEAR
                                                    : VERNON_RHI_FILTER_LINEAR_MIPMAP_NEAREST;
}

constexpr u32 samplerRhiAddressMode(SamplerAddressMode mode) {
    switch (mode) {
    case SamplerAddressMode::Repeat:
        return VERNON_RHI_ADDRESS_REPEAT;
    case SamplerAddressMode::ClampToEdge:
        return VERNON_RHI_ADDRESS_CLAMP_TO_EDGE;
    case SamplerAddressMode::MirroredRepeat:
        return VERNON_RHI_ADDRESS_MIRRORED_REPEAT;
    case SamplerAddressMode::Count:
        return VERNON_RHI_ADDRESS_REPEAT;
    }
    return VERNON_RHI_ADDRESS_REPEAT;
}

constexpr u32 textureRhiUsage(TextureUsage usage) {
    u32 result = 0;
    if (textureUsageContains(usage, TextureUsage::TransferSource))
        result |= VERNON_RHI_IMAGE_TRANSFER_SOURCE;
    if (textureUsageContains(usage, TextureUsage::TransferDestination))
        result |= VERNON_RHI_IMAGE_TRANSFER_DESTINATION;
    if (textureUsageContains(usage, TextureUsage::Sampled))
        result |= VERNON_RHI_IMAGE_SAMPLED;
    if (textureUsageContains(usage, TextureUsage::Storage))
        result |= VERNON_RHI_IMAGE_STORAGE;
    if (textureUsageContains(usage, TextureUsage::ColorAttachment))
        result |= VERNON_RHI_IMAGE_COLOR_ATTACHMENT;
    if (textureUsageContains(usage, TextureUsage::DepthStencilAttachment))
        result |= VERNON_RHI_IMAGE_DEPTH_STENCIL_ATTACHMENT;
    return result;
}

template <usize Size> constexpr u32 maximumTextureMipLevels(const std::array<u32, Size> &extent) {
    u32 maximum_extent = 0;
    for (u32 dimension : extent) {
        maximum_extent = std::max(maximum_extent, dimension);
    }
    u32 levels = 1;
    while (maximum_extent > 1) {
        maximum_extent >>= 1U;
        ++levels;
    }
    return levels;
}

template <typename T, usize Size> constexpr std::array<T, Size> filledTextureArray(T value) {
    std::array<T, Size> result{};
    for (T &item : result) {
        item = value;
    }
    return result;
}

template <i32 SAMPLER_DIM> struct SamplerDescriptor {
    static_assert(SAMPLER_DIM == 2 || SAMPLER_DIM == 3, "Dimension must be 2 or 3");
    std::array<SamplerAddressMode, SAMPLER_DIM> address_modes =
        filledTextureArray<SamplerAddressMode, SAMPLER_DIM>(SamplerAddressMode::Repeat);
    SamplerFilter min_filter{SamplerFilter::Linear};
    SamplerFilter mag_filter{SamplerFilter::Linear};
    SamplerMipmapMode mipmap_mode{SamplerMipmapMode::Linear};
    f32 max_anisotropy{1.0F};

    friend constexpr bool operator==(const SamplerDescriptor &lhs, const SamplerDescriptor &rhs) {
        return lhs.address_modes == rhs.address_modes && lhs.min_filter == rhs.min_filter &&
               lhs.mag_filter == rhs.mag_filter && lhs.mipmap_mode == rhs.mipmap_mode &&
               lhs.max_anisotropy == rhs.max_anisotropy;
    }
    friend constexpr bool operator!=(const SamplerDescriptor &lhs, const SamplerDescriptor &rhs) {
        return !(lhs == rhs);
    }
};

template <i32 SAMPLER_DIM> constexpr bool validSamplerDescriptor(const SamplerDescriptor<SAMPLER_DIM> &sampler) {
    if (!validTextureEnum(sampler.min_filter) || !validTextureEnum(sampler.mag_filter) ||
        !validTextureEnum(sampler.mipmap_mode) ||
        !(sampler.max_anisotropy >= 1.0F && sampler.max_anisotropy <= 16.0F)) {
        return false;
    }
    return std::all_of(sampler.address_modes.begin(), sampler.address_modes.end(),
                       [](SamplerAddressMode mode) { return validTextureEnum(mode); });
}

template <i32 SAMPLER_DIM>
VernonRhiSamplerDescriptor rhiSamplerDescriptor(const SamplerDescriptor<SAMPLER_DIM> &sampler) {
    VernonRhiSamplerDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.min_filter = samplerRhiMinFilter(sampler.min_filter, sampler.mipmap_mode);
    descriptor.mag_filter = samplerRhiFilter(sampler.mag_filter);
    descriptor.mip_filter = samplerRhiMipmapMode(sampler.mipmap_mode);
    descriptor.address_u = samplerRhiAddressMode(sampler.address_modes[0]);
    descriptor.address_v = samplerRhiAddressMode(sampler.address_modes[1]);
    descriptor.address_w =
        samplerRhiAddressMode(SAMPLER_DIM == 3 ? sampler.address_modes[2] : SamplerAddressMode::Repeat);
    descriptor.max_anisotropy = sampler.max_anisotropy;
    return descriptor;
}

template <i32 SIZE_DIM> struct TextureDescriptor {
    static_assert(SIZE_DIM > 0, "Size dimension must be positive");
    std::array<u32, SIZE_DIM> size = filledTextureArray<u32, SIZE_DIM>(1);
    TextureFormat format{TextureFormat::RGBA8UNorm};
    TextureUsage usage{TextureUsage::Sampled | TextureUsage::TransferDestination};
    u32 mip_levels{1};
};

struct Texture2DArrayDescriptor {
    std::array<u32, 2> size{1, 1};
    u32 layers{1};
    TextureFormat format{TextureFormat::RGBA8UNorm};
    TextureUsage usage{TextureUsage::Sampled | TextureUsage::TransferDestination};
    u32 mip_levels{1};
};

/// `cubes` cube maps whose square faces are `size` texels wide; RHI layer `cube * 6 + face` holds one face.
struct TextureCubeArrayDescriptor {
    u32 size{1};
    u32 cubes{1};
    TextureFormat format{TextureFormat::RGBA8UNorm};
    TextureUsage usage{TextureUsage::Sampled | TextureUsage::TransferDestination};
    u32 mip_levels{1};
};

using SamplerDescriptor2D = SamplerDescriptor<2>;
using SamplerDescriptor3D = SamplerDescriptor<3>;
using Texture2DDescriptor = TextureDescriptor<2>;
using Texture3DDescriptor = TextureDescriptor<3>;
// CubeMap descriptors store the square face size once.
using TextureCubeMapDescriptor = TextureDescriptor<1>;
inline constexpr usize texture_cube_face_count = 6;

/// Storage-level request shared by every dimension. `extent` is width, height, depth, and only 3D textures have
/// depth > 1. `array_layers` counts RHI layers: 6 per cube, with cube-array layer `cube * 6 + face`.
struct TextureCreateInfo {
    TextureDimension dimension{TextureDimension::Texture2D};
    std::array<u32, 3> extent{1, 1, 1};
    u32 array_layers{1};
    TextureFormat format{TextureFormat::RGBA8UNorm};
    TextureUsage usage{TextureUsage::Sampled | TextureUsage::TransferDestination};
    u32 mip_levels{1};
};

constexpr bool validTextureShape(TextureDimension dimension, const std::array<u32, 3> &extent, u32 array_layers) {
    if (extent[0] == 0 || extent[1] == 0 || extent[2] == 0 || array_layers == 0) {
        return false;
    }
    const bool square_faces = extent[0] == extent[1] && extent[2] == 1;
    switch (dimension) {
    case TextureDimension::Texture2D:
        return extent[2] == 1 && array_layers == 1;
    case TextureDimension::Texture3D:
        return array_layers == 1;
    case TextureDimension::Cube:
        return square_faces && array_layers == texture_cube_face_count;
    case TextureDimension::Texture2DArray:
        return extent[2] == 1;
    case TextureDimension::CubeArray:
        return square_faces && array_layers % texture_cube_face_count == 0;
    case TextureDimension::Count:
        break;
    }
    return false;
}

constexpr bool validTextureCreateInfo(const TextureCreateInfo &info) {
    if (!validTextureEnum(info.dimension) || !validTextureEnum(info.format) || !validTextureUsage(info.usage) ||
        !validTextureShape(info.dimension, info.extent, info.array_layers)) {
        return false;
    }
    if (info.mip_levels == 0 || info.mip_levels > maximumTextureMipLevels(info.extent)) {
        return false;
    }
    const bool depth = isDepthTextureFormat(info.format);
    return !(depth && textureUsageContains(info.usage, TextureUsage::ColorAttachment)) &&
           !(!depth && textureUsageContains(info.usage, TextureUsage::DepthStencilAttachment));
}

constexpr TextureCreateInfo textureCreateInfo(const Texture2DDescriptor &descriptor) {
    return {TextureDimension::Texture2D,
            {descriptor.size[0], descriptor.size[1], 1},
            1,
            descriptor.format,
            descriptor.usage,
            descriptor.mip_levels};
}

constexpr TextureCreateInfo textureCreateInfo(const Texture3DDescriptor &descriptor) {
    return {TextureDimension::Texture3D, descriptor.size,  1,
            descriptor.format,           descriptor.usage, descriptor.mip_levels};
}

constexpr TextureCreateInfo textureCreateInfo(const TextureCubeMapDescriptor &descriptor) {
    return {TextureDimension::Cube,
            {descriptor.size[0], descriptor.size[0], 1},
            static_cast<u32>(texture_cube_face_count),
            descriptor.format,
            descriptor.usage,
            descriptor.mip_levels};
}

constexpr TextureCreateInfo textureCreateInfo(const Texture2DArrayDescriptor &descriptor) {
    return {TextureDimension::Texture2DArray,
            {descriptor.size[0], descriptor.size[1], 1},
            descriptor.layers,
            descriptor.format,
            descriptor.usage,
            descriptor.mip_levels};
}

constexpr bool validCubeCount(u32 cubes) {
    return cubes != 0 && cubes <= std::numeric_limits<u32>::max() / texture_cube_face_count;
}

/// Callers must check `validCubeCount(descriptor.cubes)` first; larger counts wrap the layer count.
constexpr TextureCreateInfo textureCreateInfo(const TextureCubeArrayDescriptor &descriptor) {
    return {TextureDimension::CubeArray,
            {descriptor.size, descriptor.size, 1},
            descriptor.cubes * static_cast<u32>(texture_cube_face_count),
            descriptor.format,
            descriptor.usage,
            descriptor.mip_levels};
}

constexpr bool validTextureDescriptor(const Texture2DDescriptor &descriptor) {
    return validTextureCreateInfo(textureCreateInfo(descriptor));
}

constexpr bool validTextureDescriptor(const Texture3DDescriptor &descriptor) {
    return validTextureCreateInfo(textureCreateInfo(descriptor));
}

constexpr bool validTextureDescriptor(const TextureCubeMapDescriptor &descriptor) {
    return validTextureCreateInfo(textureCreateInfo(descriptor));
}

constexpr bool validTextureDescriptor(const Texture2DArrayDescriptor &descriptor) {
    return validTextureCreateInfo(textureCreateInfo(descriptor));
}

constexpr bool validTextureDescriptor(const TextureCubeArrayDescriptor &descriptor) {
    return validCubeCount(descriptor.cubes) && validTextureCreateInfo(textureCreateInfo(descriptor));
}

constexpr SamplerDescriptor3D samplerDescriptor3D(const SamplerDescriptor2D &sampler) {
    SamplerDescriptor3D result{};
    result.address_modes = {sampler.address_modes[0], sampler.address_modes[1], SamplerAddressMode::Repeat};
    result.min_filter = sampler.min_filter;
    result.mag_filter = sampler.mag_filter;
    result.mipmap_mode = sampler.mipmap_mode;
    result.max_anisotropy = sampler.max_anisotropy;
    return result;
}

constexpr SamplerDescriptor3D samplerDescriptor3D(const SamplerDescriptor3D &sampler) { return sampler; }

/// Narrows a storage-level sampler to `Sampler`; a 2D sampler drops the w address mode.
template <typename Sampler> constexpr Sampler typedSamplerDescriptor(const SamplerDescriptor3D &sampler) {
    if constexpr (std::is_same_v<Sampler, SamplerDescriptor3D>) {
        return sampler;
    } else {
        static_assert(std::is_same_v<Sampler, SamplerDescriptor2D>, "Unsupported sampler descriptor");
        SamplerDescriptor2D result{};
        result.address_modes = {sampler.address_modes[0], sampler.address_modes[1]};
        result.min_filter = sampler.min_filter;
        result.mag_filter = sampler.mag_filter;
        result.mipmap_mode = sampler.mipmap_mode;
        result.max_anisotropy = sampler.max_anisotropy;
        return result;
    }
}

/// Inverse of `textureCreateInfo`; None when `info` is not a valid `Descriptor` of the matching dimension.
template <typename Descriptor> Option<Descriptor> typedTextureDescriptor(const TextureCreateInfo &info) {
    Descriptor descriptor{};
    if constexpr (std::is_same_v<Descriptor, Texture2DDescriptor>) {
        descriptor.size = {info.extent[0], info.extent[1]};
    } else if constexpr (std::is_same_v<Descriptor, Texture3DDescriptor>) {
        descriptor.size = info.extent;
    } else if constexpr (std::is_same_v<Descriptor, TextureCubeMapDescriptor>) {
        descriptor.size = {info.extent[0]};
    } else if constexpr (std::is_same_v<Descriptor, Texture2DArrayDescriptor>) {
        descriptor.size = {info.extent[0], info.extent[1]};
        descriptor.layers = info.array_layers;
    } else {
        static_assert(std::is_same_v<Descriptor, TextureCubeArrayDescriptor>, "Unsupported texture descriptor");
        descriptor.size = info.extent[0];
        descriptor.cubes = static_cast<u32>(info.array_layers / texture_cube_face_count);
    }
    descriptor.format = info.format;
    descriptor.usage = info.usage;
    descriptor.mip_levels = info.mip_levels;
    if (!validTextureDescriptor(descriptor)) {
        return none;
    }
    const TextureCreateInfo round_trip = textureCreateInfo(descriptor);
    if (round_trip.dimension != info.dimension || round_trip.extent != info.extent ||
        round_trip.array_layers != info.array_layers) {
        return none;
    }
    return descriptor;
}

struct TextureViewDescriptor {
    DeviceTextureHandle texture{};
    TextureDimension dimension{TextureDimension::Texture2D};
    TextureFormat format{TextureFormat::RGBA8UNorm};
    TextureAspect aspects{TextureAspect::Color};
    u32 base_mip_level{0};
    u32 mip_level_count{1};
    u32 base_array_layer{0};
    u32 array_layer_count{1};
};

template <i32 SIZE_DIM, TextureDimension DIMENSION> struct TextureUploadDescriptor {
    static_assert(SIZE_DIM > 0, "Upload dimension must be positive");
    static constexpr TextureDimension dimension = DIMENSION;
    u32 mip_level{0};
    u32 array_layer{0};
    TextureAspect aspect{TextureAspect::Color};
    std::array<u32, SIZE_DIM> offset{};
    std::array<u32, SIZE_DIM> size = filledTextureArray<u32, SIZE_DIM>(1);
    TextureDataFormat data_format{TextureDataFormat::RGBA};
    TextureDataType data_type{TextureDataType::UInt8};
    const void *data{nullptr};
};

template <typename Upload> struct TextureUploadBatch {
    const Upload *uploads{nullptr};
    usize count{0};
};

/// One region of one mip level of one RHI layer. `offset` and `size` are x, y, z; only 3D textures use z.
struct TextureUpload {
    u32 mip_level{0};
    u32 array_layer{0};
    TextureAspect aspect{TextureAspect::Color};
    std::array<u32, 3> offset{};
    std::array<u32, 3> size{1, 1, 1};
    TextureDataFormat data_format{TextureDataFormat::RGBA};
    TextureDataType data_type{TextureDataType::UInt8};
    const void *data{nullptr};
};

template <i32 SIZE_DIM, TextureDimension DIMENSION>
constexpr TextureUpload textureUpload(const TextureUploadDescriptor<SIZE_DIM, DIMENSION> &upload) {
    static_assert(SIZE_DIM <= 3, "Upload dimension must be at most 3");
    TextureUpload result{};
    result.mip_level = upload.mip_level;
    result.array_layer = upload.array_layer;
    result.aspect = upload.aspect;
    for (usize axis = 0; axis < static_cast<usize>(SIZE_DIM); ++axis) {
        result.offset[axis] = upload.offset[axis];
        result.size[axis] = upload.size[axis];
    }
    result.data_format = upload.data_format;
    result.data_type = upload.data_type;
    result.data = upload.data;
    return result;
}

using TextureUploads = TextureUploadBatch<TextureUpload>;
using Texture2DUploadDescriptor = TextureUploadDescriptor<2, TextureDimension::Texture2D>;
using Texture3DUploadDescriptor = TextureUploadDescriptor<3, TextureDimension::Texture3D>;
using TextureCubeUploadDescriptor = TextureUploadDescriptor<2, TextureDimension::Cube>;
using Texture2DArrayUploadDescriptor = TextureUploadDescriptor<2, TextureDimension::Texture2DArray>;
// `array_layer` is `cube * 6 + face`.
using TextureCubeArrayUploadDescriptor = TextureUploadDescriptor<2, TextureDimension::CubeArray>;
using Texture2DUploadBatch = TextureUploadBatch<Texture2DUploadDescriptor>;
using Texture3DUploadBatch = TextureUploadBatch<Texture3DUploadDescriptor>;
using TextureCubeUploadBatch = TextureUploadBatch<TextureCubeUploadDescriptor>;
using Texture2DArrayUploadBatch = TextureUploadBatch<Texture2DArrayUploadDescriptor>;
using TextureCubeArrayUploadBatch = TextureUploadBatch<TextureCubeArrayUploadDescriptor>;

struct StorageTextureHandle {
    u32 index{std::numeric_limits<u32>::max()};
    u32 generation{0};

    bool valid() const { return index != std::numeric_limits<u32>::max() && generation != 0; }
    friend bool operator==(const StorageTextureHandle &lhs, const StorageTextureHandle &rhs) {
        return lhs.index == rhs.index && lhs.generation == rhs.generation;
    }
};

enum class TextureStorageKind : u8 { Resident, Virtual, Imported };

class TextureStorage {
public:
    TextureStorage();
    TextureStorage(const TextureStorage &) = delete;
    TextureStorage &operator=(const TextureStorage &) = delete;
    TextureStorage(TextureStorage &&) = delete;
    TextureStorage &operator=(TextureStorage &&) = delete;

    virtual Result<StorageTextureHandle, std::string> create(const TextureCreateInfo &info,
                                                             const SamplerDescriptor3D &sampler, TextureUploads uploads,
                                                             bool generate_mipmaps) = 0;
    /// Writes regions of an existing allocation; mip levels are not regenerated.
    virtual Result<Unit, std::string> upload(StorageTextureHandle handle, TextureUploads uploads) = 0;
    virtual void release(StorageTextureHandle handle) = 0;
    virtual Result<Unit, std::string> bind(StorageTextureHandle handle, u32 texture_unit) const = 0;
    virtual Result<DeviceTextureHandle, std::string> deviceHandle(StorageTextureHandle handle) const = 0;
    virtual Result<DeviceTextureViewHandle, std::string> deviceViewHandle(StorageTextureHandle handle) const = 0;
    virtual Result<DeviceSamplerHandle, std::string> deviceSamplerHandle(StorageTextureHandle handle) const = 0;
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
    explicit ResidentTextureStorage(VernonRhiDevice device);
    ResidentTextureStorage(const ResidentTextureStorage &) = delete;
    ResidentTextureStorage &operator=(const ResidentTextureStorage &) = delete;
    ResidentTextureStorage(ResidentTextureStorage &&) = delete;
    ResidentTextureStorage &operator=(ResidentTextureStorage &&) = delete;
    ~ResidentTextureStorage() override;

    /// Releases the textures of every live storage created on `device`. The RHI refuses to destroy a device that
    /// still owns images, so this runs before Runtime shutdown destroys it; storages stay usable as empty objects.
    static void releaseDeviceStorages(VernonRhiDevice device);

    Result<StorageTextureHandle, std::string> create(const TextureCreateInfo &info, const SamplerDescriptor3D &sampler,
                                                     TextureUploads uploads, bool generate_mipmaps) override;
    Result<Unit, std::string> upload(StorageTextureHandle handle, TextureUploads uploads) override;
    void release(StorageTextureHandle handle) override;
    Result<Unit, std::string> bind(StorageTextureHandle handle, u32 texture_unit) const override;
    Result<DeviceTextureHandle, std::string> deviceHandle(StorageTextureHandle handle) const override;
    Result<DeviceTextureViewHandle, std::string> deviceViewHandle(StorageTextureHandle handle) const override;
    Result<DeviceSamplerHandle, std::string> deviceSamplerHandle(StorageTextureHandle handle) const override;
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

    VernonRhiDevice device_{};
    std::unique_ptr<State> state_;
    usize active_resource_count_{0};
};

class VirtualTextureStorage final : public TextureStorage {
public:
    VirtualTextureStorage() = default;

    Result<StorageTextureHandle, std::string> create(const TextureCreateInfo &info, const SamplerDescriptor3D &sampler,
                                                     TextureUploads uploads, bool generate_mipmaps) override;
    Result<Unit, std::string> upload(StorageTextureHandle, TextureUploads) override;
    void release(StorageTextureHandle) override {}
    Result<Unit, std::string> bind(StorageTextureHandle, u32) const override;
    Result<DeviceTextureHandle, std::string> deviceHandle(StorageTextureHandle) const override;
    Result<DeviceTextureViewHandle, std::string> deviceViewHandle(StorageTextureHandle) const override;
    Result<DeviceSamplerHandle, std::string> deviceSamplerHandle(StorageTextureHandle) const override;
    Result<u64, std::string> nativeHandle(StorageTextureHandle) const override;
    bool valid(StorageTextureHandle) const override { return false; }
    TextureStorageKind kind() const override { return TextureStorageKind::Virtual; }
    void update() override {}
    void flush() override {}
    void clear() override {}
    usize activeResourceCount() const override { return 0; }
};

/// Images and views another owner creates and destroys, such as acquired surface images. Releasing an allocation only
/// forgets the handles; an allocation stops being valid once its owner destroys the image.
class ImportedTextureStorage final : public TextureStorage {
public:
    explicit ImportedTextureStorage(VernonRhiDevice device) : device_(device) {}

    /// `view` must view the whole of `image`.
    Result<StorageTextureHandle, std::string> adopt(DeviceTextureHandle image, DeviceTextureViewHandle view);

    Result<StorageTextureHandle, std::string> create(const TextureCreateInfo &info, const SamplerDescriptor3D &sampler,
                                                     TextureUploads uploads, bool generate_mipmaps) override;
    Result<Unit, std::string> upload(StorageTextureHandle, TextureUploads) override;
    void release(StorageTextureHandle handle) override;
    Result<Unit, std::string> bind(StorageTextureHandle, u32) const override;
    Result<DeviceTextureHandle, std::string> deviceHandle(StorageTextureHandle handle) const override;
    Result<DeviceTextureViewHandle, std::string> deviceViewHandle(StorageTextureHandle handle) const override;
    Result<DeviceSamplerHandle, std::string> deviceSamplerHandle(StorageTextureHandle) const override;
    Result<u64, std::string> nativeHandle(StorageTextureHandle) const override;
    bool valid(StorageTextureHandle handle) const override;
    TextureStorageKind kind() const override { return TextureStorageKind::Imported; }
    void flush() override {}
    void clear() override;
    usize activeResourceCount() const override { return images_.size(); }
    Result<Unit, std::string> validate() const { return images_.validate(); }

private:
    struct Imported {
        DeviceTextureHandle image{};
        DeviceTextureViewHandle view{};
    };
    using Table = GenerationalTable<ImportedTextureStorage, Imported>;

    const Imported *find(StorageTextureHandle handle) const;

    VernonRhiDevice device_{};
    Table images_;
};

/// Process-local storages bound to `backend::Runtime`. Lazily created on first
/// use and released by a Runtime pre-shutdown hook. Frame deferred deletes run
/// through `backend::Runtime::flush()` via a frame-end hook.
ResidentTextureStorage &defaultResidentStorage();
VirtualTextureStorage &defaultVirtualStorage();
void flushDefaultTextureStorage();

} // namespace vernon::render

#endif
