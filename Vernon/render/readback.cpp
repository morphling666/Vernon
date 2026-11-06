#include "render/readback.h"

#include "backends/hal_error.h"
#include "utils/format.hpp"

#include <opencv2/imgproc.hpp>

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

/// How a color format downloads: the HAL's data format and type, and the OpenCV type of the downloaded texels.
struct ColorLayout {
    VernonHalImageDataFormat data_format;
    VernonHalImageDataType data_type;
    int cv_type;
};

Result<ColorLayout, std::string> colorLayout(TextureFormat format) {
    switch (format) {
    case TextureFormat::R8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_UINT8, CV_8UC1});
    case TextureFormat::RG8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_UINT8, CV_8UC2});
    case TextureFormat::RGB8UNorm:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGB, VERNON_HAL_IMAGE_DATA_UINT8, CV_8UC3});
    case TextureFormat::RGBA8UNorm:
    case TextureFormat::RGBA8SRGB:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_UINT8, CV_8UC4});
    case TextureFormat::R16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_FLOAT16, CV_16FC1});
    case TextureFormat::RG16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_FLOAT16, CV_16FC2});
    case TextureFormat::RGBA16Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_FLOAT16, CV_16FC4});
    case TextureFormat::R32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RED, VERNON_HAL_IMAGE_DATA_FLOAT32, CV_32FC1});
    case TextureFormat::RG32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RG, VERNON_HAL_IMAGE_DATA_FLOAT32, CV_32FC2});
    case TextureFormat::RGB32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGB, VERNON_HAL_IMAGE_DATA_FLOAT32, CV_32FC3});
    case TextureFormat::RGBA32Float:
        return Ok(ColorLayout{VERNON_HAL_IMAGE_DATA_RGBA, VERNON_HAL_IMAGE_DATA_FLOAT32, CV_32FC4});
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
Result<cv::Mat, std::string> downloadColorTexture(DeviceTextureHandle handle, TextureFormat format, int width,
                                                  int height) {
    auto layout = colorLayout(format);
    if (!layout) {
        return Err(std::move(layout).unwrap_err());
    }
    const VernonHalImageRegion region =
        imageRegion(VERNON_IMAGE_ASPECT_COLOR, 0, 0, static_cast<u32>(width), static_cast<u32>(height),
                    layout.unwrap().data_format, layout.unwrap().data_type);
    const int cv_type = layout.unwrap().cv_type;
    std::vector<u8> pixels(static_cast<usize>(width) * static_cast<usize>(height) * CV_ELEM_SIZE(cv_type));
    auto downloaded =
        downloadImage(handle, region, pixels.data(), pixels.size(), "VernonHal failed to download a color texture");
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    const cv::Mat native(height, width, cv_type, pixels.data());
    cv::Mat texels;
    if (CV_MAT_DEPTH(cv_type) == CV_16F) {
        cv::convertFp16(native, texels);
    } else {
        texels = native.clone();
    }
    return Ok(std::move(texels));
}

/// 8-bit texels, or floating-point texels in [0, 1], in RGBA channel order as BGRA8; one channel is grey.
Result<cv::Mat, std::string> toBgra8(const cv::Mat &texels) {
    cv::Mat bytes = texels;
    if (texels.depth() != CV_8U) {
        texels.convertTo(bytes, CV_8UC(texels.channels()), 255.0);
    }
    cv::Mat bgra;
    switch (bytes.channels()) {
    case 1:
        cv::cvtColor(bytes, bgra, cv::COLOR_GRAY2BGRA);
        break;
    case 2: {
        std::vector<cv::Mat> planes(2);
        cv::split(bytes, planes);
        const cv::Mat zero = cv::Mat::zeros(bytes.size(), CV_8UC1);
        const cv::Mat opaque(bytes.size(), CV_8UC1, cv::Scalar(255));
        cv::merge(std::vector<cv::Mat>{zero, planes[1], planes[0], opaque}, bgra);
        break;
    }
    case 3:
        cv::cvtColor(bytes, bgra, cv::COLOR_RGB2BGRA);
        break;
    case 4:
        cv::cvtColor(bytes, bgra, cv::COLOR_RGBA2BGRA);
        break;
    default:
        return Err("Unsupported color channel count for capture");
    }
    return Ok(std::move(bgra));
}

} // namespace

Result<cv::Mat, std::string> captureTexture(const Texture2D &texture) {
    const auto &texture_descriptor = texture.descriptor();
    const int width = static_cast<int>(texture_descriptor.size[0]);
    const int height = static_cast<int>(texture_descriptor.size[1]);
    if (width <= 0 || height <= 0) {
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
        return toBgra8(downloaded.unwrap());
    }
    const VernonHalImageRegion region =
        imageRegion(VERNON_IMAGE_ASPECT_DEPTH, 0, 0, texture_descriptor.size[0], texture_descriptor.size[1],
                    VERNON_HAL_IMAGE_DATA_DEPTH, VERNON_HAL_IMAGE_DATA_FLOAT32);
    std::vector<f32> pixels(static_cast<usize>(width) * static_cast<usize>(height));
    auto downloaded = downloadImage(handle.unwrap(), region, pixels.data(), pixels.size() * sizeof(f32),
                                    "VernonHal failed to download a depth texture");
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    return toBgra8(cv::Mat(height, width, CV_32FC1, pixels.data()));
}

Result<cv::Mat, std::string> captureFloatTexels(const Texture2D &texture) {
    const auto &texture_descriptor = texture.descriptor();
    const auto layout = colorLayout(texture_descriptor.format);
    if (!layout || layout.unwrap().data_type == VERNON_HAL_IMAGE_DATA_UINT8) {
        return Err("captureFloatTexels expects a floating-point color texture");
    }
    auto handle = texture.deviceHandle();
    if (!handle) {
        return Err(std::move(handle).unwrap_err());
    }
    return downloadColorTexture(handle.unwrap(), texture_descriptor.format,
                                static_cast<int>(texture_descriptor.size[0]),
                                static_cast<int>(texture_descriptor.size[1]));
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
