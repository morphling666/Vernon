#include "render/readback.h"

#include "backends/runtime.h"
#include "utils/format.hpp"

#include <opencv2/imgproc.hpp>

#include <vector>

namespace vernon::render {
namespace {

std::string rhiLastError() {
    const VernonStringView error = vernonRhiDeviceGetLastError(backend::Runtime::rhiDevice());
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : std::string{};
}

Result<Unit, std::string> downloadImage(DeviceTextureHandle handle, const VernonRhiImageDownloadDescriptor &descriptor,
                                        void *destination, usize size, const char *what) {
    if (vernonRhiDeviceDownloadImage(backend::Runtime::rhiDevice(), handle, &descriptor, destination, size) !=
        VERNON_RHI_STATUS_OK) {
        const std::string detail = rhiLastError();
        return Err(detail.empty() ? std::string(what) : utils::format("{}: {}", what, detail));
    }
    return Ok(unit);
}

cv::Mat quantizeToBgra8(const cv::Mat &linear) {
    cv::Mat scaled;
    linear.convertTo(scaled, CV_8UC(linear.channels()), 255.0);
    cv::Mat bgra;
    switch (scaled.channels()) {
    case 1:
        cv::cvtColor(scaled, bgra, cv::COLOR_GRAY2BGRA);
        break;
    case 3:
        cv::cvtColor(scaled, bgra, cv::COLOR_RGB2BGRA);
        break;
    case 4:
        cv::cvtColor(scaled, bgra, cv::COLOR_RGBA2BGRA);
        break;
    default:
        bgra = scaled;
        break;
    }
    return bgra;
}

Result<cv::Mat, std::string> captureColorTexture(DeviceTextureHandle handle, TextureFormat format, int width,
                                                 int height) {
    VernonRhiImageDownloadDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.aspect = VERNON_RHI_IMAGE_ASPECT_COLOR;
    descriptor.width = static_cast<u32>(width);
    descriptor.height = static_cast<u32>(height);
    descriptor.depth = 1;

    const auto download_native = [&](VernonRhiImageDataFormat data_format, VernonRhiImageDataType data_type,
                                     int cv_type, usize bytes_per_pixel) -> Result<cv::Mat, std::string> {
        descriptor.destination_format = data_format;
        descriptor.destination_type = data_type;
        std::vector<u8> pixels(static_cast<usize>(width) * static_cast<usize>(height) * bytes_per_pixel);
        auto downloaded = downloadImage(handle, descriptor, pixels.data(), pixels.size(),
                                        "VernonRHI failed to download a color texture");
        if (!downloaded) {
            return Err(std::move(downloaded).unwrap_err());
        }
        return Ok(cv::Mat(height, width, cv_type, pixels.data()).clone());
    };

    cv::Mat native;
    switch (format) {
    case TextureFormat::R8UNorm: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RED, VERNON_RHI_IMAGE_DATA_UINT8, CV_8UC1, 1);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RG8UNorm: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RG, VERNON_RHI_IMAGE_DATA_UINT8, CV_8UC2, 2);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RGB8UNorm: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RGB, VERNON_RHI_IMAGE_DATA_UINT8, CV_8UC3, 3);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RGBA8UNorm:
    case TextureFormat::RGBA8SRGB: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RGBA, VERNON_RHI_IMAGE_DATA_UINT8, CV_8UC4, 4);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::R16Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RED, VERNON_RHI_IMAGE_DATA_FLOAT16, CV_16FC1, 2);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RGBA16Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RGBA, VERNON_RHI_IMAGE_DATA_FLOAT16, CV_16FC4, 8);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::R32Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RED, VERNON_RHI_IMAGE_DATA_FLOAT32, CV_32FC1, 4);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RG32Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RG, VERNON_RHI_IMAGE_DATA_FLOAT32, CV_32FC2, 8);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RGB32Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RGB, VERNON_RHI_IMAGE_DATA_FLOAT32, CV_32FC3, 12);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::RGBA32Float: {
        auto downloaded = download_native(VERNON_RHI_IMAGE_DATA_RGBA, VERNON_RHI_IMAGE_DATA_FLOAT32, CV_32FC4, 16);
        if (!downloaded) {
            return downloaded;
        }
        native = std::move(downloaded).unwrap();
        break;
    }
    case TextureFormat::R11G11B10Float:
        return Err("captureTexture does not support R11G11B10Float yet");
    case TextureFormat::D32Float:
    case TextureFormat::D32FloatS8UInt:
    case TextureFormat::Count:
        return Err("captureTexture expected a color texture format");
    }

    cv::Mat linear = std::move(native);
    if (linear.depth() == CV_16F) {
        cv::Mat full;
        cv::convertFp16(linear, full);
        linear = std::move(full);
    }
    if (linear.depth() == CV_8U) {
        cv::Mat bgra;
        switch (linear.channels()) {
        case 1:
            cv::cvtColor(linear, bgra, cv::COLOR_GRAY2BGRA);
            break;
        case 2: {
            std::vector<cv::Mat> planes(2);
            cv::split(linear, planes);
            cv::Mat zero = cv::Mat::zeros(linear.size(), CV_8UC1);
            cv::Mat ones(linear.size(), CV_8UC1, cv::Scalar(255));
            cv::merge(std::vector<cv::Mat>{planes[1], planes[0], zero, ones}, bgra);
            break;
        }
        case 3:
            cv::cvtColor(linear, bgra, cv::COLOR_RGB2BGRA);
            break;
        case 4:
            cv::cvtColor(linear, bgra, cv::COLOR_RGBA2BGRA);
            break;
        default:
            return Err("Unsupported color channel count for capture");
        }
        return Ok(std::move(bgra));
    }
    return Ok(quantizeToBgra8(linear));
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

    cv::Mat result;
    if (isDepthTextureFormat(texture_descriptor.format)) {
        VernonRhiImageDownloadDescriptor descriptor{};
        descriptor.struct_size = sizeof(descriptor);
        descriptor.width = texture_descriptor.size[0];
        descriptor.height = texture_descriptor.size[1];
        descriptor.depth = 1;
        descriptor.aspect = VERNON_RHI_IMAGE_ASPECT_DEPTH;
        descriptor.destination_format = VERNON_RHI_IMAGE_DATA_DEPTH;
        descriptor.destination_type = VERNON_RHI_IMAGE_DATA_FLOAT32;
        std::vector<f32> pixels(static_cast<usize>(width) * static_cast<usize>(height));
        auto downloaded = downloadImage(handle.unwrap(), descriptor, pixels.data(), pixels.size() * sizeof(f32),
                                        "VernonRHI failed to download a depth texture");
        if (!downloaded) {
            return Err(std::move(downloaded).unwrap_err());
        }
        cv::Mat depth(height, width, CV_32FC1, pixels.data());
        depth.convertTo(result, CV_8UC1, 255.0);
        cv::cvtColor(result, result, cv::COLOR_GRAY2BGRA);
    } else {
        auto captured = captureColorTexture(handle.unwrap(), texture_descriptor.format, width, height);
        if (!captured) {
            return captured;
        }
        result = std::move(captured).unwrap();
    }
    cv::flip(result, result, 0);
    return Ok(std::move(result));
}

Result<cv::Mat, std::string> captureRenderTarget(const RenderTarget &target, u32 color_location) {
    return captureTexture(target.color(color_location));
}

Result<cv::Mat, std::string> captureDefaultRenderSurface(u32 width, u32 height) {
    cv::Mat result(static_cast<int>(height), static_cast<int>(width), CV_8UC4);
    auto downloaded = backend::Runtime::immediate().downloadDefaultSurface(width, height, result.data,
                                                                           result.total() * result.elemSize());
    if (!downloaded) {
        return Err(std::move(downloaded).unwrap_err());
    }
    cv::flip(result, result, 0);
    return Ok(std::move(result));
}

} // namespace vernon::render
