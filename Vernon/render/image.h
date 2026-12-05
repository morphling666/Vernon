#ifndef VERNON_RENDER_IMAGE_H
#define VERNON_RENDER_IMAGE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render {

enum class ImagePixelType : u8 { UInt8, Float32 };

/// Lightweight CPU pixel buffer (row-major, top row first, R/RG/RGB/RGBA channel order).
class Image {
public:
    Image() = default;

    static Image createU8(u32 width, u32 height, u32 channels, u8 fill = 0);
    static Image createU8(u32 width, u32 height, std::array<u8, 3> rgb);
    static Image createU8(u32 width, u32 height, std::array<u8, 4> rgba);
    static Image createF32(u32 width, u32 height, u32 channels, f32 fill = 0.0F);
    static Image createF32(u32 width, u32 height, std::array<f32, 3> rgb);
    static Image createF32(u32 width, u32 height, std::array<f32, 4> rgba);

    bool empty() const { return width_ == 0 || height_ == 0 || channels_ == 0; }
    u32 width() const { return width_; }
    u32 height() const { return height_; }
    u32 channels() const { return channels_; }
    ImagePixelType type() const { return type_; }
    bool isU8() const { return type_ == ImagePixelType::UInt8; }
    bool isF32() const { return type_ == ImagePixelType::Float32; }
    usize pixelCount() const { return static_cast<usize>(width_) * height_; }
    usize valueCount() const { return pixelCount() * channels_; }

    u8 *dataU8() { return u8_pixels_.data(); }
    const u8 *dataU8() const { return u8_pixels_.data(); }
    f32 *dataF32() { return f32_pixels_.data(); }
    const f32 *dataF32() const { return f32_pixels_.data(); }

    u8 *pixelU8(u32 row, u32 col) {
        return u8_pixels_.data() + (((static_cast<usize>(row) * width_) + col) * channels_);
    }
    const u8 *pixelU8(u32 row, u32 col) const {
        return u8_pixels_.data() + (((static_cast<usize>(row) * width_) + col) * channels_);
    }
    f32 *pixelF32(u32 row, u32 col) {
        return f32_pixels_.data() + (((static_cast<usize>(row) * width_) + col) * channels_);
    }
    const f32 *pixelF32(u32 row, u32 col) const {
        return f32_pixels_.data() + (((static_cast<usize>(row) * width_) + col) * channels_);
    }

    template <usize N> std::array<u8, N> atU8(u32 row, u32 col) const {
        std::array<u8, N> out{};
        const u8 *src = pixelU8(row, col);
        for (usize i = 0; i < N; ++i) {
            out[i] = src[i];
        }
        return out;
    }

    template <usize N> void setU8(u32 row, u32 col, const std::array<u8, N> &value) {
        u8 *dst = pixelU8(row, col);
        for (usize i = 0; i < N; ++i) {
            dst[i] = value[i];
        }
    }

    template <usize N> std::array<f32, N> atF32(u32 row, u32 col) const {
        std::array<f32, N> out{};
        const f32 *src = pixelF32(row, col);
        for (usize i = 0; i < N; ++i) {
            out[i] = src[i];
        }
        return out;
    }

    template <usize N> void setF32(u32 row, u32 col, const std::array<f32, N> &value) {
        f32 *dst = pixelF32(row, col);
        for (usize i = 0; i < N; ++i) {
            dst[i] = value[i];
        }
    }

    /// Reverses row order in-place.
    void flipVertical();
    /// Extracts the sub-rectangle [x, x + w) x [y, y + h).
    Image crop(u32 x, u32 y, u32 w, u32 h) const;

private:
    u32 width_{0};
    u32 height_{0};
    u32 channels_{0};
    ImagePixelType type_{ImagePixelType::UInt8};
    std::vector<u8> u8_pixels_;
    std::vector<f32> f32_pixels_;
};

/// A decoded source as Float32 in RGB/RGBA channel order (1-4 channels). `display_encoded` marks 8- and 16-bit
/// integer sources, whose color channels are sRGB-encoded for color content.
struct DecodedImage {
    Image pixels;
    bool display_encoded{true};
};

/// IEEE-754 binary16 (half-float) conversions.
f32 halfToFloat(u16 bits);
u16 floatToHalf(f32 value);

/// Decodes PNG, JPEG, BMP, Radiance HDR, or OpenEXR bytes into a Float32 image.
Result<DecodedImage, std::string> decodeImageBytes(const u8 *encoded, usize byte_count, std::string_view label,
                                                   bool flip_y = false);
Result<DecodedImage, std::string> decodeImageFile(const std::filesystem::path &path, bool flip_y = false);

/// Reads an 8-bit image (PNG/JPEG/BMP) preserving its native 1-4 channels in R/RG/RGB/RGBA order.
Result<Image, std::string> readImageU8(const std::filesystem::path &path);

/// Writes a 1-4 channel UInt8 image to PNG (R/RG/RGB/RGBA channel order).
Result<Unit, std::string> writePng(const std::filesystem::path &path, const Image &image);

/// Writes a 1-4 channel Float32 image to Radiance HDR (.hdr).
Result<Unit, std::string> writeHdr(const std::filesystem::path &path, const Image &image);

/// Writes a 1-4 channel Float32 image to OpenEXR (.exr).
Result<Unit, std::string> writeExr(const std::filesystem::path &path, const Image &image);

/// Box-filtered resize (area downsampling) preserving pixel type and channel count.
Result<Image, std::string> resizeImage(const Image &source, u32 width, u32 height);

} // namespace vernon::render

#endif
