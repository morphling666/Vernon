#include "render/readback.h"

#include "backends/hal_error.h"
#include "utils/format.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vernon::render {
namespace {

/// Mip 0 and layer 0 of `aspect`, `width` x `height` texels from (`column`, `row`).
VernonHalImageRegion imageRegion(u32 aspect, u32 column, u32 row, u32 width, u32 height,
                                 VernonHalImageDataFormat format, VernonHalImageDataType type) {
    VernonHalImageRegion region{};
    region.aspect = aspect;
    region.offset_x = column;
    region.offset_y = row;
    region.width = width;
    region.height = height;
    region.depth = 1;
    region.data_format = format;
    region.data_type = type;
    return region;
}

Result<Unit, std::string> downloadImage(DeviceTextureHandle handle, const VernonHalImageRegion &region,
                                        void *destination, usize size, const char *what) {
    const VernonHalImageRead read{region, destination, size};
    if (vernonHalImageRead(handle, &read, 1) != VERNON_HAL_OK) {
        const std::string detail = backend::halLastError({});
        return Err(detail.empty() ? std::string(what) : utils::format("{}: {}", what, detail));
    }
    return Ok(unit);
}

Result<std::vector<u32>, std::string> downloadUIntRegion(const Texture2D &texture, u32 column, u32 row, u32 width,
                                                         u32 height) {
    if (texture.descriptor().format != TextureFormat::R32UInt) {
        return Err("integer texel readback expects an R32UInt texture");
    }
    auto handle = texture.deviceHandle();
    if (!handle) {
        return Err(std::move(handle).unwrap_err());
    }
    const VernonHalImageRegion region = imageRegion(VERNON_IMAGE_ASPECT_COLOR, column, row, width, height,
                                                    VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_UINT32);
    std::vector<u32> texels(static_cast<usize>(width) * height);
    auto downloaded = downloadImage(handle.unwrap(), region, texels.data(), texels.size() * sizeof(u32),
                                    "VernonHal failed to download an integer texture");
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    return Ok(std::move(texels));
}

/// How a color format downloads: the HAL's data format and type, and channel count.
struct ColorLayout {
    VernonHalImageDataFormat data_format;
    VernonHalImageDataType data_type;
    u32 channels;
};

Result<ColorLayout, std::string> colorLayout(TextureFormat format) {
    switch (format) {
    case TextureFormat::R8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_UINT8, 1});
    case TextureFormat::RG8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_UINT8, 2});
    case TextureFormat::RGB8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGB, VERNON_HAL_IMAGE_DATA_UINT8, 3});
    case TextureFormat::RGBA8UNorm:
    case TextureFormat::RGBA8SRGB:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_UINT8, 4});
    case TextureFormat::R16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_FLOAT16, 1});
    case TextureFormat::RG16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_FLOAT16, 2});
    case TextureFormat::RGBA16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_FLOAT16, 4});
    case TextureFormat::R32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_FLOAT32, 1});
    case TextureFormat::RG32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_FLOAT32, 2});
    case TextureFormat::RGB32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGB, VERNON_HAL_IMAGE_DATA_FLOAT32, 3});
    case TextureFormat::RGBA32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_FLOAT32, 4});
    case TextureFormat::R11G11B10Float:
        return Err("captureTexture does not support R11G11B10Float yet");
    case TextureFormat::R32UInt:
        return Err("captureTexture shows colors; read R32UInt texels with captureUIntTexels");
    case TextureFormat::D32Float:
    case TextureFormat::D32FloatS8UInt:
    case TextureFormat::Count:
        break;
    }
    return Err("captureTexture expected a color texture format");
}

/// The texels in their channel order and storage row order; half floats widen to f32.
Result<Image, std::string> downloadColorTexture(DeviceTextureHandle handle, TextureFormat format, u32 width,
                                                u32 height) {
    auto layout = colorLayout(format);
    if (!layout) {
        return Err(std::move(layout).unwrap_err());
    }
    const ColorLayout info = layout.unwrap();
    const VernonHalImageRegion region =
        imageRegion(VERNON_IMAGE_ASPECT_COLOR, 0, 0, width, height, info.data_format, info.data_type);

    if (info.data_type == VERNON_HAL_IMAGE_DATA_UINT8) {
        Image image = Image::createU8(width, height, info.channels);
        auto downloaded = downloadImage(handle, region, image.dataU8(), image.valueCount(),
                                        "VernonHal failed to download a color texture");
        if (!downloaded) {
            return Err(std::move(downloaded).unwrap_err());
        }
        return Ok(std::move(image));
    }

    if (info.data_type == VERNON_HAL_IMAGE_DATA_FLOAT16) {
        const usize count = static_cast<usize>(width) * height * info.channels;
        std::vector<u16> halves(count);
        auto downloaded = downloadImage(handle, region, halves.data(), halves.size() * sizeof(u16),
                                        "VernonHal failed to download a color texture");
        if (!downloaded) {
            return Err(std::move(downloaded).unwrap_err());
        }
        Image image = Image::createF32(width, height, info.channels);
        f32 *dst = image.dataF32();
        for (usize i = 0; i < count; ++i) {
            dst[i] = halfToFloat(halves[i]);
        }
        return Ok(std::move(image));
    }

    Image image = Image::createF32(width, height, info.channels);
    auto downloaded = downloadImage(handle, region, image.dataF32(), image.valueCount() * sizeof(f32),
                                    "VernonHal failed to download a color texture");
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    return Ok(std::move(image));
}

u8 quantizeUnorm8(f32 value) {
    if (!std::isfinite(value)) {
        return value > 0.0F ? u8{255} : u8{0};
    }
    return static_cast<u8>(std::lround(std::clamp(value, 0.0F, 1.0F) * 255.0F));
}

/// 8-bit texels, or floating-point texels in [0, 1], in RGBA channel order; one channel is grey.
Result<Image, std::string> toRgba8(const Image &texels) {
    if (texels.channels() < 1 || texels.channels() > 4) {
        return Err("Unsupported color channel count for capture");
    }
    if (texels.isU8() && texels.channels() == 4) {
        return Ok(texels);
    }

    Image rgba = Image::createU8(texels.width(), texels.height(), 4);
    const usize pixels = texels.pixelCount();
    const u32 ch = texels.channels();
    u8 *dst = rgba.dataU8();

    if (texels.isU8()) {
        const u8 *src = texels.dataU8();
        for (usize i = 0; i < pixels; ++i) {
            const u8 *p = src + (i * ch);
            u8 *out = dst + (i * 4);
            if (ch == 1) {
                out[0] = p[0];
                out[1] = p[0];
                out[2] = p[0];
                out[3] = 255;
            } else if (ch == 2) {
                out[0] = p[0];
                out[1] = p[1];
                out[2] = 0;
                out[3] = 255;
            } else {
                out[0] = p[0];
                out[1] = p[1];
                out[2] = p[2];
                out[3] = 255;
            }
        }
    } else {
        const f32 *src = texels.dataF32();
        for (usize i = 0; i < pixels; ++i) {
            const f32 *p = src + (i * ch);
            u8 *out = dst + (i * 4);
            if (ch == 1) {
                const u8 g = quantizeUnorm8(p[0]);
                out[0] = g;
                out[1] = g;
                out[2] = g;
                out[3] = 255;
            } else if (ch == 2) {
                out[0] = quantizeUnorm8(p[0]);
                out[1] = quantizeUnorm8(p[1]);
                out[2] = 0;
                out[3] = 255;
            } else if (ch == 3) {
                out[0] = quantizeUnorm8(p[0]);
                out[1] = quantizeUnorm8(p[1]);
                out[2] = quantizeUnorm8(p[2]);
                out[3] = 255;
            } else {
                out[0] = quantizeUnorm8(p[0]);
                out[1] = quantizeUnorm8(p[1]);
                out[2] = quantizeUnorm8(p[2]);
                out[3] = quantizeUnorm8(p[3]);
            }
        }
    }
    return Ok(std::move(rgba));
}

} // namespace

Result<Image, std::string> captureTexture(const Texture2D &texture) {
    const auto &texture_descriptor = texture.descriptor();
    const u32 width = texture_descriptor.size[0];
    const u32 height = texture_descriptor.size[1];
    if (width == 0 || height == 0) {
        return Err("Texture extent must be positive for capture");
    }
    auto handle = texture.deviceHandle();
    if (!handle) {
        return Err(std::move(handle).unwrap_err());
    }
    if (!isDepthTextureFormat(texture_descriptor.format)) {
        auto downloaded = downloadColorTexture(handle.unwrap(), texture_descriptor.format, width, height);
        if (!downloaded) {
            return downloaded;
        }
        return toRgba8(downloaded.unwrap());
    }
    const VernonHalImageRegion region = imageRegion(VERNON_IMAGE_ASPECT_DEPTH, 0, 0, width, height,
                                                    VERNON_HAL_IMAGE_DATA_DEPTH, VERNON_HAL_IMAGE_DATA_FLOAT32);
    Image depth = Image::createF32(width, height, 1);
    auto downloaded = downloadImage(handle.unwrap(), region, depth.dataF32(), depth.valueCount() * sizeof(f32),
                                    "VernonHal failed to download a depth texture");
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    return toRgba8(depth);
}

Result<Image, std::string> captureFloatTexels(const Texture2D &texture) {
    const auto &texture_descriptor = texture.descriptor();
    const auto layout = colorLayout(texture_descriptor.format);
    if (!layout || layout.unwrap().data_type == VERNON_HAL_IMAGE_DATA_UINT8) {
        return Err("captureFloatTexels expects a floating-point color texture");
    }
    auto handle = texture.deviceHandle();
    if (!handle) {
        return Err(std::move(handle).unwrap_err());
    }
    return downloadColorTexture(handle.unwrap(), texture_descriptor.format, texture_descriptor.size[0],
                                texture_descriptor.size[1]);
}

Result<std::vector<u32>, std::string> captureUIntTexels(const Texture2D &texture) {
    const auto &size = texture.descriptor().size;
    return downloadUIntRegion(texture, 0, 0, size[0], size[1]);
}

Result<u32, std::string> captureUIntTexel(const Texture2D &texture, u32 column, u32 row) {
    const auto &size = texture.descriptor().size;
    if (column >= size[0] || row >= size[1]) {
        return Err(utils::format("texel ({}, {}) lies outside a {}x{} texture", column, row, size[0], size[1]));
    }
    auto texel = downloadUIntRegion(texture, column, row, 1, 1);
    if (!texel) {
        return Err(std::move(texel).unwrap_err());
    }
    return Ok(texel.unwrap().front());
}

} // namespace vernon::render
