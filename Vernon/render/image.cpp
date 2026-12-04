#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "render/image.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wconversion"
#elif defined(_MSC_VER)
#pragma warning(push, 0)
#endif

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#define STB_IMAGE_RESIZE_IMPLEMENTATION
#include <stb_image_resize2.h>

#define TINYEXR_USE_MINIZ 1
#define TINYEXR_IMPLEMENTATION
#include <tinyexr.h>

#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace vernon::render {
namespace {

constexpr std::array<u8, 4> exr_magic{0x76, 0x2F, 0x31, 0x01};

bool hasExrMagic(const u8 *bytes, usize byte_count) {
    return byte_count >= exr_magic.size() && std::memcmp(bytes, exr_magic.data(), exr_magic.size()) == 0;
}

Result<std::vector<u8>, std::string> readFileBytes(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
        return Err("Cannot open image file '" + path.string() + "'");
    }
    const std::streamoff size = input.tellg();
    if (size < 0) {
        return Err("Cannot determine size of image file '" + path.string() + "'");
    }
    std::vector<u8> bytes(static_cast<usize>(size));
    input.seekg(0);
    if (size > 0 && !input.read(reinterpret_cast<char *>(bytes.data()), size)) {
        return Err("Cannot read image file '" + path.string() + "'");
    }
    return Ok(std::move(bytes));
}

Result<Unit, std::string> writeFileBytes(const std::filesystem::path &path, const void *data, usize byte_count) {
    const std::filesystem::path parent = path.parent_path();
    if (!parent.empty()) {
        std::error_code error;
        std::filesystem::create_directories(parent, error);
        if (error) {
            return Err("Cannot create directory '" + parent.string() + "': " + error.message());
        }
    }
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output) {
        return Err("Cannot open '" + path.string() + "' for writing");
    }
    if (byte_count > 0) {
        output.write(static_cast<const char *>(data), static_cast<std::streamsize>(byte_count));
    }
    if (!output) {
        return Err("Cannot write image file '" + path.string() + "'");
    }
    return Ok(unit);
}

struct StreamWriteContext {
    std::vector<u8> bytes;
};

void appendStbBytes(void *context, void *data, int size) {
    if (size <= 0 || context == nullptr || data == nullptr) {
        return;
    }
    auto *buffer = static_cast<StreamWriteContext *>(context);
    const auto *src = static_cast<const u8 *>(data);
    buffer->bytes.insert(buffer->bytes.end(), src, src + static_cast<usize>(size));
}

Result<DecodedImage, std::string> decodeExrBytes(const u8 *bytes, usize byte_count) {
    EXRVersion version{};
    if (ParseEXRVersionFromMemory(&version, bytes, byte_count) != TINYEXR_SUCCESS) {
        return Err("Cannot parse OpenEXR version header");
    }
    if (version.multipart || version.non_image) {
        return Err("Multipart and deep OpenEXR images are not supported");
    }

    EXRHeader header{};
    InitEXRHeader(&header);
    const char *err = nullptr;
    if (ParseEXRHeaderFromMemory(&header, &version, bytes, byte_count, &err) != TINYEXR_SUCCESS) {
        const std::string message = err != nullptr ? err : "Cannot parse OpenEXR header";
        FreeEXRErrorMessage(err);
        FreeEXRHeader(&header);
        return Err(message);
    }

    for (int i = 0; i < header.num_channels; ++i) {
        if (header.pixel_types[i] == TINYEXR_PIXELTYPE_HALF) {
            header.requested_pixel_types[i] = TINYEXR_PIXELTYPE_FLOAT;
        }
    }

    EXRImage exr_image{};
    InitEXRImage(&exr_image);
    if (LoadEXRImageFromMemory(&exr_image, &header, bytes, byte_count, &err) != TINYEXR_SUCCESS) {
        const std::string message = err != nullptr ? err : "Cannot decode OpenEXR image";
        FreeEXRErrorMessage(err);
        FreeEXRImage(&exr_image);
        FreeEXRHeader(&header);
        return Err(message);
    }

    if (exr_image.width <= 0 || exr_image.height <= 0) {
        FreeEXRImage(&exr_image);
        FreeEXRHeader(&header);
        return Err("OpenEXR image has empty dimensions");
    }

    const u32 width = static_cast<u32>(exr_image.width);
    const u32 height = static_cast<u32>(exr_image.height);

    int idx_r = -1;
    int idx_g = -1;
    int idx_b = -1;
    int idx_a = -1;
    for (int c = 0; c < header.num_channels; ++c) {
        const char *name = header.channels[c].name;
        if (std::strcmp(name, "R") == 0) {
            idx_r = c;
        } else if (std::strcmp(name, "G") == 0) {
            idx_g = c;
        } else if (std::strcmp(name, "B") == 0) {
            idx_b = c;
        } else if (std::strcmp(name, "A") == 0) {
            idx_a = c;
        }
    }

    const auto readChannelValue = [&](int channel_index, u32 x, u32 y) -> f32 {
        if (channel_index < 0) {
            return 0.0F;
        }
        if (header.pixel_types[channel_index] == TINYEXR_PIXELTYPE_UINT) {
            return 0.0F;
        }
        if (!header.tiled) {
            const auto *plane = reinterpret_cast<const f32 *>(exr_image.images[channel_index]);
            return plane[(static_cast<usize>(y) * width) + x];
        }
        return 0.0F;
    };

    const u32 out_channels = header.num_channels == 1 ? 1U : (idx_a >= 0 ? 4U : 3U);
    Image result = Image::createF32(width, height, out_channels);
    f32 *dst = result.dataF32();

    if (header.tiled) {
        const usize tile_w = static_cast<usize>(header.tile_size_x);
        const usize tile_h = static_cast<usize>(header.tile_size_y);
        for (int t = 0; t < exr_image.num_tiles; ++t) {
            const EXRTile &tile = exr_image.tiles[t];
            if (tile.level_x != 0 || tile.level_y != 0) {
                continue;
            }
            for (usize ty = 0; ty < tile_h; ++ty) {
                const usize y = (static_cast<usize>(tile.offset_y) * tile_h) + ty;
                if (y >= height) {
                    continue;
                }
                for (usize tx = 0; tx < tile_w; ++tx) {
                    const usize x = (static_cast<usize>(tile.offset_x) * tile_w) + tx;
                    if (x >= width) {
                        continue;
                    }
                    const usize src_index = (ty * tile_w) + tx;
                    f32 *pixel = dst + (((y * width) + x) * out_channels);
                    if (out_channels == 1) {
                        const auto *plane = reinterpret_cast<const f32 *>(tile.images[0]);
                        pixel[0] = plane[src_index];
                    } else {
                        pixel[0] = idx_r >= 0 ? reinterpret_cast<const f32 *>(tile.images[idx_r])[src_index] : 0.0F;
                        pixel[1] = idx_g >= 0 ? reinterpret_cast<const f32 *>(tile.images[idx_g])[src_index] : 0.0F;
                        pixel[2] = idx_b >= 0 ? reinterpret_cast<const f32 *>(tile.images[idx_b])[src_index] : 0.0F;
                        if (out_channels == 4) {
                            pixel[3] = reinterpret_cast<const f32 *>(tile.images[idx_a])[src_index];
                        }
                    }
                }
            }
        }
    } else {
        for (u32 y = 0; y < height; ++y) {
            for (u32 x = 0; x < width; ++x) {
                f32 *pixel = dst + (((static_cast<usize>(y) * width) + x) * out_channels);
                if (out_channels == 1) {
                    pixel[0] = readChannelValue(0, x, y);
                } else {
                    pixel[0] = readChannelValue(idx_r, x, y);
                    pixel[1] = readChannelValue(idx_g, x, y);
                    pixel[2] = readChannelValue(idx_b, x, y);
                    if (out_channels == 4) {
                        pixel[3] = readChannelValue(idx_a, x, y);
                    }
                }
            }
        }
    }

    FreeEXRImage(&exr_image);
    FreeEXRHeader(&header);
    return Ok(DecodedImage{std::move(result), false});
}

stbir_pixel_layout stbirLayoutForChannels(u32 channels) {
    switch (channels) {
    case 1:
        return STBIR_1CHANNEL;
    case 2:
        return STBIR_2CHANNEL;
    case 3:
        return STBIR_RGB;
    case 4:
        return STBIR_4CHANNEL;
    default:
        return STBIR_4CHANNEL;
    }
}

} // namespace

Image Image::createU8(u32 width, u32 height, u32 channels, u8 fill) {
    Image image;
    image.width_ = width;
    image.height_ = height;
    image.channels_ = channels;
    image.type_ = ImagePixelType::UInt8;
    image.u8_pixels_.assign(static_cast<usize>(width) * height * channels, fill);
    return image;
}

Image Image::createU8(u32 width, u32 height, std::array<u8, 3> rgb) {
    Image image = createU8(width, height, 3);
    for (usize i = 0; i < image.pixelCount(); ++i) {
        std::memcpy(image.u8_pixels_.data() + (i * 3), rgb.data(), 3);
    }
    return image;
}

Image Image::createU8(u32 width, u32 height, std::array<u8, 4> rgba) {
    Image image = createU8(width, height, 4);
    for (usize i = 0; i < image.pixelCount(); ++i) {
        std::memcpy(image.u8_pixels_.data() + (i * 4), rgba.data(), 4);
    }
    return image;
}

Image Image::createF32(u32 width, u32 height, u32 channels, f32 fill) {
    Image image;
    image.width_ = width;
    image.height_ = height;
    image.channels_ = channels;
    image.type_ = ImagePixelType::Float32;
    image.f32_pixels_.assign(static_cast<usize>(width) * height * channels, fill);
    return image;
}

Image Image::createF32(u32 width, u32 height, std::array<f32, 3> rgb) {
    Image image = createF32(width, height, 3);
    for (usize i = 0; i < image.pixelCount(); ++i) {
        std::memcpy(image.f32_pixels_.data() + (i * 3), rgb.data(), 3 * sizeof(f32));
    }
    return image;
}

Image Image::createF32(u32 width, u32 height, std::array<f32, 4> rgba) {
    Image image = createF32(width, height, 4);
    for (usize i = 0; i < image.pixelCount(); ++i) {
        std::memcpy(image.f32_pixels_.data() + (i * 4), rgba.data(), 4 * sizeof(f32));
    }
    return image;
}

void Image::flipVertical() {
    if (height_ <= 1 || width_ == 0 || channels_ == 0) {
        return;
    }
    const usize row_values = static_cast<usize>(width_) * channels_;
    if (type_ == ImagePixelType::UInt8) {
        for (u32 row = 0; row < height_ / 2; ++row) {
            u8 *top = u8_pixels_.data() + (static_cast<usize>(row) * row_values);
            u8 *bottom = u8_pixels_.data() + (static_cast<usize>(height_ - 1 - row) * row_values);
            std::swap_ranges(top, top + row_values, bottom);
        }
    } else {
        for (u32 row = 0; row < height_ / 2; ++row) {
            f32 *top = f32_pixels_.data() + (static_cast<usize>(row) * row_values);
            f32 *bottom = f32_pixels_.data() + (static_cast<usize>(height_ - 1 - row) * row_values);
            std::swap_ranges(top, top + row_values, bottom);
        }
    }
}

Image Image::crop(u32 x, u32 y, u32 width, u32 height) const {
    if (width == 0 || height == 0 || x >= width_ || y >= height_) {
        return {};
    }
    const u32 clamped_w = std::min(width, width_ - x);
    const u32 clamped_h = std::min(height, height_ - y);
    if (type_ == ImagePixelType::UInt8) {
        Image out = createU8(clamped_w, clamped_h, channels_);
        const usize copy_bytes = static_cast<usize>(clamped_w) * channels_;
        for (u32 row = 0; row < clamped_h; ++row) {
            std::memcpy(out.pixelU8(row, 0), pixelU8(y + row, x), copy_bytes);
        }
        return out;
    }
    Image out = createF32(clamped_w, clamped_h, channels_);
    const usize copy_bytes = static_cast<usize>(clamped_w) * channels_ * sizeof(f32);
    for (u32 row = 0; row < clamped_h; ++row) {
        std::memcpy(out.pixelF32(row, 0), pixelF32(y + row, x), copy_bytes);
    }
    return out;
}

f32 halfToFloat(u16 half) {
    const u32 sign = static_cast<u32>(half & 0x8000U) << 16U;
    const u32 exponent = (half >> 10U) & 0x1FU;
    const u32 mantissa = half & 0x03FFU;

    u32 bits = 0;
    if (exponent == 0) {
        if (mantissa == 0) {
            bits = sign;
        } else {
            u32 normalized_mantissa = mantissa;
            u32 normalized_exponent = 127U - 14U;
            while ((normalized_mantissa & 0x0400U) == 0) {
                normalized_mantissa <<= 1U;
                --normalized_exponent;
            }
            normalized_mantissa &= 0x03FFU;
            bits = sign | (normalized_exponent << 23U) | (normalized_mantissa << 13U);
        }
    } else if (exponent == 31U) {
        bits = sign | 0x7F800000U | (mantissa << 13U);
    } else {
        bits = sign | ((exponent + (127U - 15U)) << 23U) | (mantissa << 13U);
    }

    f32 result = 0.0F;
    std::memcpy(&result, &bits, sizeof(result));
    return result;
}

u16 floatToHalf(f32 value) {
    u32 bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));

    const u32 sign = (bits >> 16U) & 0x8000U;
    const u32 exponent = (bits >> 23U) & 0xFFU;
    const u32 mantissa = bits & 0x007FFFFFU;

    if (exponent == 0xFFU) {
        if (mantissa == 0) {
            return static_cast<u16>(sign | 0x7C00U);
        }
        return static_cast<u16>(sign | 0x7E00U | (mantissa >> 13U));
    }

    const i32 half_exponent = static_cast<i32>(exponent) - 127 + 15;
    if (half_exponent >= 31) {
        return static_cast<u16>(sign | 0x7C00U);
    }
    if (half_exponent <= 0) {
        if (half_exponent < -10) {
            return static_cast<u16>(sign);
        }
        const u32 shifted = (mantissa | 0x00800000U) >> static_cast<u32>(14 - half_exponent);
        const u32 round_bit = (mantissa | 0x00800000U) >> static_cast<u32>(13 - half_exponent);
        return static_cast<u16>(sign | (shifted + (round_bit & 1U)));
    }

    // Round to nearest even.
    const u32 half_mantissa = mantissa >> 13U;
    const u32 remainder = mantissa & 0x1FFFU;
    u32 rounded = (static_cast<u32>(half_exponent) << 10U) | half_mantissa;
    if (remainder > 0x1000U || (remainder == 0x1000U && (half_mantissa & 1U) != 0U)) {
        ++rounded;
    }
    return static_cast<u16>(sign | rounded);
}

Result<DecodedImage, std::string> decodeImageBytes(const u8 *encoded, usize byte_count, std::string_view label,
                                                   bool flip_y) {
    if (encoded == nullptr || byte_count == 0) {
        return Err("Cannot decode empty image '" + std::string(label) + "'");
    }

    if (hasExrMagic(encoded, byte_count)) {
        auto decoded = decodeExrBytes(encoded, byte_count);
        if (!decoded) {
            return Err("Cannot decode '" + std::string(label) + "': " + decoded.unwrap_err());
        }
        if (flip_y) {
            decoded.unwrap().pixels.flipVertical();
        }
        return decoded;
    }

    if (byte_count > static_cast<usize>(std::numeric_limits<int>::max())) {
        return Err("Image '" + std::string(label) + "' exceeds decoder size limit");
    }
    const int length = static_cast<int>(byte_count);

    int width = 0;
    int height = 0;
    int channels = 0;

    if (stbi_is_hdr_from_memory(encoded, length) != 0) {
        f32 *pixels = stbi_loadf_from_memory(encoded, length, &width, &height, &channels, 0);
        if (pixels == nullptr) {
            const char *reason = stbi_failure_reason();
            return Err("Cannot decode HDR image '" + std::string(label) +
                       "': " + (reason != nullptr ? reason : "unknown error"));
        }
        Image image = Image::createF32(static_cast<u32>(width), static_cast<u32>(height), static_cast<u32>(channels));
        std::memcpy(image.dataF32(), pixels, image.valueCount() * sizeof(f32));
        stbi_image_free(pixels);
        if (flip_y) {
            image.flipVertical();
        }
        return Ok(DecodedImage{std::move(image), false});
    }

    if (stbi_is_16_bit_from_memory(encoded, length) != 0) {
        u16 *pixels = stbi_load_16_from_memory(encoded, length, &width, &height, &channels, 0);
        if (pixels == nullptr) {
            const char *reason = stbi_failure_reason();
            return Err("Cannot decode 16-bit image '" + std::string(label) +
                       "': " + (reason != nullptr ? reason : "unknown error"));
        }
        Image image = Image::createF32(static_cast<u32>(width), static_cast<u32>(height), static_cast<u32>(channels));
        const usize count = image.valueCount();
        f32 *dst = image.dataF32();
        for (usize i = 0; i < count; ++i) {
            dst[i] = static_cast<f32>(pixels[i]) / 65535.0F;
        }
        stbi_image_free(pixels);
        if (flip_y) {
            image.flipVertical();
        }
        return Ok(DecodedImage{std::move(image), true});
    }

    u8 *pixels = stbi_load_from_memory(encoded, length, &width, &height, &channels, 0);
    if (pixels == nullptr) {
        const char *reason = stbi_failure_reason();
        return Err("Cannot decode image '" + std::string(label) +
                   "': " + (reason != nullptr ? reason : "unknown error"));
    }
    Image image = Image::createF32(static_cast<u32>(width), static_cast<u32>(height), static_cast<u32>(channels));
    const usize count = image.valueCount();
    f32 *dst = image.dataF32();
    for (usize i = 0; i < count; ++i) {
        dst[i] = static_cast<f32>(pixels[i]) / 255.0F;
    }
    stbi_image_free(pixels);
    if (flip_y) {
        image.flipVertical();
    }
    return Ok(DecodedImage{std::move(image), true});
}

Result<DecodedImage, std::string> decodeImageFile(const std::filesystem::path &path, bool flip_y) {
    auto bytes = readFileBytes(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    return decodeImageBytes(bytes.unwrap().data(), bytes.unwrap().size(), path.string(), flip_y);
}

Result<Image, std::string> readImageU8(const std::filesystem::path &path) {
    auto bytes = readFileBytes(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    if (bytes.unwrap().size() > static_cast<usize>(std::numeric_limits<int>::max())) {
        return Err("Image file '" + path.string() + "' exceeds decoder size limit");
    }
    int width = 0;
    int height = 0;
    int source_channels = 0;
    u8 *pixels = stbi_load_from_memory(bytes.unwrap().data(), static_cast<int>(bytes.unwrap().size()), &width, &height,
                                       &source_channels, 0);
    if (pixels == nullptr) {
        const char *reason = stbi_failure_reason();
        return Err("Cannot decode '" + path.string() + "': " + (reason != nullptr ? reason : "unknown error"));
    }
    Image image = Image::createU8(static_cast<u32>(width), static_cast<u32>(height), static_cast<u32>(source_channels));
    std::memcpy(image.dataU8(), pixels, image.valueCount());
    stbi_image_free(pixels);
    return Ok(std::move(image));
}

Result<Unit, std::string> writePng(const std::filesystem::path &path, const Image &image) {
    if (image.empty()) {
        return Err("Cannot write an empty image to '" + path.string() + "'");
    }
    if (image.type() != ImagePixelType::UInt8) {
        return Err("PNG output requires an 8-bit image");
    }
    if (image.channels() < 1 || image.channels() > 4) {
        return Err("PNG output supports 1..4 channels");
    }
    StreamWriteContext context;
    const int stride = static_cast<int>(image.width() * image.channels());
    if (stbi_write_png_to_func(&appendStbBytes, &context, static_cast<int>(image.width()),
                               static_cast<int>(image.height()), static_cast<int>(image.channels()), image.dataU8(),
                               stride) == 0) {
        return Err("Cannot encode PNG '" + path.string() + "'");
    }
    return writeFileBytes(path, context.bytes.data(), context.bytes.size());
}

Result<Unit, std::string> writeHdr(const std::filesystem::path &path, const Image &image) {
    if (image.empty()) {
        return Err("Cannot write an empty HDR image to '" + path.string() + "'");
    }
    if (image.type() != ImagePixelType::Float32) {
        return Err("HDR output requires a Float32 image");
    }
    if (image.channels() < 1 || image.channels() > 4) {
        return Err("HDR output supports 1..4 channels");
    }
    StreamWriteContext context;
    if (stbi_write_hdr_to_func(&appendStbBytes, &context, static_cast<int>(image.width()),
                               static_cast<int>(image.height()), static_cast<int>(image.channels()),
                               image.dataF32()) == 0) {
        return Err("Cannot encode HDR '" + path.string() + "'");
    }
    return writeFileBytes(path, context.bytes.data(), context.bytes.size());
}

Result<Unit, std::string> writeExr(const std::filesystem::path &path, const Image &image) {
    if (image.empty()) {
        return Err("Cannot write an empty EXR image to '" + path.string() + "'");
    }
    if (image.type() != ImagePixelType::Float32) {
        return Err("EXR output requires a Float32 image");
    }
    if (image.channels() != 1 && image.channels() != 3 && image.channels() != 4) {
        return Err("EXR output supports 1, 3, or 4 channels");
    }
    unsigned char *buffer = nullptr;
    const char *err = nullptr;
    const int written =
        SaveEXRToMemory(image.dataF32(), static_cast<int>(image.width()), static_cast<int>(image.height()),
                        static_cast<int>(image.channels()), 0, &buffer, &err);
    if (written <= 0 || buffer == nullptr) {
        const std::string message = err != nullptr ? err : "Cannot encode EXR '" + path.string() + "'";
        FreeEXRErrorMessage(err);
        if (buffer != nullptr) {
            std::free(buffer);
        }
        return Err(message);
    }
    auto result = writeFileBytes(path, buffer, static_cast<usize>(written));
    std::free(buffer);
    return result;
}

Result<Image, std::string> resizeImage(const Image &source, u32 width, u32 height) {
    if (source.empty() || width == 0 || height == 0) {
        return Err("Cannot resize an empty image or to zero dimensions");
    }
    if (source.channels() < 1 || source.channels() > 4) {
        return Err("Unsupported channel count for resizeImage");
    }
    if (source.width() == width && source.height() == height) {
        return Ok(source);
    }
    const stbir_pixel_layout layout = stbirLayoutForChannels(source.channels());
    if (source.type() == ImagePixelType::UInt8) {
        Image dst = Image::createU8(width, height, source.channels());
        if (stbir_resize(source.dataU8(), static_cast<int>(source.width()), static_cast<int>(source.height()),
                         static_cast<int>(source.width() * source.channels()), dst.dataU8(), static_cast<int>(width),
                         static_cast<int>(height), static_cast<int>(width * source.channels()), layout,
                         STBIR_TYPE_UINT8, STBIR_EDGE_CLAMP, STBIR_FILTER_BOX) == nullptr) {
            return Err("Failed to resize UInt8 image");
        }
        return Ok(std::move(dst));
    }
    Image dst = Image::createF32(width, height, source.channels());
    if (stbir_resize(source.dataF32(), static_cast<int>(source.width()), static_cast<int>(source.height()),
                     static_cast<int>(source.width() * source.channels() * sizeof(f32)), dst.dataF32(),
                     static_cast<int>(width), static_cast<int>(height),
                     static_cast<int>(width * source.channels() * sizeof(f32)), layout, STBIR_TYPE_FLOAT,
                     STBIR_EDGE_CLAMP, STBIR_FILTER_BOX) == nullptr) {
        return Err("Failed to resize Float32 image");
    }
    return Ok(std::move(dst));
}

} // namespace vernon::render
