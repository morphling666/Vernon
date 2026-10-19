#include "texture_compiler.h"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <sstream>

namespace vernon::render {
namespace {

std::atomic<u64> decode_invocations{0};
constexpr double pi = 3.14159265358979323846;
constexpr u32 maximum_lut_size = 256;

/// A decoded source as float32 in RGBA channel order (1-4 channels). `display_encoded` marks 8- and 16-bit
/// sources, whose color channels are sRGB-encoded for color content.
struct DecodedImage {
    cv::Mat pixels;
    bool display_encoded{true};
};

using Layers = std::vector<cv::Mat>;

Result<DecodedImage, std::string> normalizeDecoded(const cv::Mat &raw, const std::string &label, bool flip_y) {
    if (raw.empty()) {
        return Err("Failed to decode texture source: " + label);
    }
    if (raw.channels() < 1 || raw.channels() > 4) {
        return Err("Unsupported texture source channel count " + std::to_string(raw.channels()) + ": " + label);
    }
    DecodedImage image;
    switch (raw.depth()) {
    case CV_8U:
        raw.convertTo(image.pixels, CV_32F, 1.0 / 255.0);
        break;
    case CV_16U:
        raw.convertTo(image.pixels, CV_32F, 1.0 / 65535.0);
        break;
    case CV_16F:
    case CV_32F:
        raw.convertTo(image.pixels, CV_32F);
        image.display_encoded = false;
        break;
    default:
        return Err("Unsupported texture source bit depth: " + label);
    }
    if (image.pixels.channels() == 3) {
        cv::cvtColor(image.pixels, image.pixels, cv::COLOR_BGR2RGB);
    } else if (image.pixels.channels() == 4) {
        cv::cvtColor(image.pixels, image.pixels, cv::COLOR_BGRA2RGBA);
    }
    if (flip_y) {
        cv::flip(image.pixels, image.pixels, 0);
    }
    return Ok(std::move(image));
}

Result<DecodedImage, std::string> decodeBytes(const u8 *encoded, usize byte_count, const std::string &label,
                                              bool flip_y) {
    if (encoded == nullptr || byte_count == 0) {
        return Err("Texture source is empty: " + label);
    }
    ++decode_invocations;
    const cv::Mat buffer(1, static_cast<int>(byte_count), CV_8U, const_cast<u8 *>(encoded));
    return normalizeDecoded(cv::imdecode(buffer, cv::IMREAD_UNCHANGED), label, flip_y);
}

Result<std::vector<u8>, std::string> readBytes(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open texture source: " + path.string());
    }
    return Ok(std::vector<u8>((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>()));
}

Result<DecodedImage, std::string> decodeFile(const std::filesystem::path &path, bool flip_y) {
    auto bytes = readBytes(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    return decodeBytes(bytes.unwrap().data(), bytes.unwrap().size(), path.string(), flip_y);
}

/// Adobe `.cube` 3D LUT: red varies fastest, so entry `r + g * N + b * N * N` becomes texel (x=r, y=g, z=b).
Result<std::vector<DecodedImage>, std::string> decodeCubeLut(const std::filesystem::path &path) {
    ++decode_invocations;
    std::ifstream input(path);
    if (!input) {
        return Err("Cannot open LUT: " + path.string());
    }
    u32 size = 0;
    std::vector<f32> values;
    std::string line;
    while (std::getline(input, line)) {
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }
        std::istringstream tokens(line.substr(first));
        if (std::isalpha(static_cast<unsigned char>(line[first])) != 0) {
            std::string keyword;
            tokens >> keyword;
            if (keyword == "TITLE") {
                continue;
            }
            if (keyword == "LUT_3D_SIZE") {
                if (!(tokens >> size) || size < 2 || size > maximum_lut_size) {
                    return Err("LUT_3D_SIZE must be in [2, " + std::to_string(maximum_lut_size) +
                               "]: " + path.string());
                }
                values.reserve(static_cast<usize>(size) * size * size * 3);
                continue;
            }
            if (keyword == "DOMAIN_MIN" || keyword == "DOMAIN_MAX") {
                const f32 expected = keyword == "DOMAIN_MIN" ? 0.0F : 1.0F;
                f32 r = 0.0F;
                f32 g = 0.0F;
                f32 b = 0.0F;
                if (!(tokens >> r >> g >> b) || r != expected || g != expected || b != expected) {
                    return Err("Only the default LUT domain [0, 1] is supported: " + path.string());
                }
                continue;
            }
            return Err("Unsupported LUT keyword '" + keyword + "' (only 3D LUTs are supported): " + path.string());
        }
        f32 r = 0.0F;
        f32 g = 0.0F;
        f32 b = 0.0F;
        if (!(tokens >> r >> g >> b)) {
            return Err("Malformed LUT entry '" + line + "': " + path.string());
        }
        values.insert(values.end(), {r, g, b});
    }
    if (size == 0 || values.size() != static_cast<usize>(size) * size * size * 3) {
        return Err("LUT must declare LUT_3D_SIZE and exactly size^3 entries: " + path.string());
    }
    std::vector<DecodedImage> slices;
    const int side = static_cast<int>(size);
    for (int blue = 0; blue < side; ++blue) {
        DecodedImage slice{cv::Mat(side, side, CV_32FC3), false};
        for (int green = 0; green < side; ++green) {
            for (int red = 0; red < side; ++red) {
                const usize index = 3 * (static_cast<usize>(red) + static_cast<usize>(green) * size +
                                         static_cast<usize>(blue) * size * size);
                slice.pixels.at<cv::Vec3f>(green, red) = {values[index], values[index + 1], values[index + 2]};
            }
        }
        slices.push_back(std::move(slice));
    }
    return Ok(std::move(slices));
}

Result<std::vector<DecodedImage>, std::string> splitAtlas(const DecodedImage &atlas, std::array<u32, 2> tiles) {
    const int columns = static_cast<int>(tiles[0]);
    const int rows = static_cast<int>(tiles[1]);
    if (atlas.pixels.cols % columns != 0 || atlas.pixels.rows % rows != 0) {
        return Err("3d atlas size must divide evenly into its tiles");
    }
    const int width = atlas.pixels.cols / columns;
    const int height = atlas.pixels.rows / rows;
    std::vector<DecodedImage> slices;
    for (int row = 0; row < rows; ++row) {
        for (int column = 0; column < columns; ++column) {
            slices.push_back(
                {atlas.pixels(cv::Rect(column * width, row * height, width, height)).clone(), atlas.display_encoded});
        }
    }
    return Ok(std::move(slices));
}

cv::Mat srgbToLinear(const cv::Mat &plane) {
    cv::Mat high;
    cv::pow((cv::max(plane, 0.0F) + 0.055F) / 1.055F, 2.4, high);
    const cv::Mat low = plane / 12.92F;
    low.copyTo(high, plane <= 0.04045F);
    return high;
}

cv::Mat linearToSrgb(const cv::Mat &plane) {
    const cv::Mat clamped = cv::min(cv::max(plane, 0.0F), 1.0F);
    cv::Mat high;
    cv::pow(clamped, 1.0 / 2.4, high);
    high = high * 1.055F - 0.055F;
    const cv::Mat low = clamped * 12.92F;
    low.copyTo(high, clamped <= 0.0031308F);
    return high;
}

/// Sources expand to RGBA (gray replicates, missing alpha is opaque); the texture keeps the leading `channels`.
cv::Mat toWorking(const DecodedImage &image, u32 channels, bool decode_srgb) {
    std::vector<cv::Mat> planes;
    cv::split(image.pixels, planes);
    const bool has_alpha = planes.size() == 2 || planes.size() == 4;
    std::vector<cv::Mat> rgba;
    if (planes.size() <= 2) {
        rgba = {planes[0], planes[0].clone(), planes[0].clone()};
    } else {
        rgba = {planes[0], planes[1], planes[2]};
    }
    if (decode_srgb) {
        for (cv::Mat &plane : rgba) {
            plane = srgbToLinear(plane);
        }
    }
    rgba.push_back(has_alpha ? planes.back() : cv::Mat::ones(image.pixels.size(), CV_32F));
    rgba.resize(channels);
    cv::Mat working;
    cv::merge(rgba, working);
    return working;
}

cv::Mat renormalized(const cv::Mat &working) {
    std::vector<cv::Mat> planes;
    cv::split(working, planes);
    for (usize axis = 0; axis < 3; ++axis) {
        planes[axis] = planes[axis] * 2.0F - 1.0F;
    }
    cv::Mat length;
    cv::sqrt(planes[0].mul(planes[0]) + planes[1].mul(planes[1]) + planes[2].mul(planes[2]), length);
    length = cv::max(length, 1e-8F);
    for (usize axis = 0; axis < 3; ++axis) {
        planes[axis] = planes[axis] / length * 0.5F + 0.5F;
    }
    cv::Mat result;
    cv::merge(planes, result);
    return result;
}

/// Face directions follow the cube-map convention shared by OpenGL, Vulkan, and Direct3D: face pixel (s, t) in
/// [-1, 1] with t growing downwards maps to the direction below. Equirect longitude 0 (the image center) faces -Z.
cv::Mat projectEquirectFace(const cv::Mat &equirect, usize face, u32 size) {
    const int side = static_cast<int>(size);
    cv::Mat map_x(side, side, CV_32F);
    cv::Mat map_y(side, side, CV_32F);
    const double width = equirect.cols;
    const double height = equirect.rows;
    for (int y = 0; y < side; ++y) {
        const double t = 2.0 * (y + 0.5) / side - 1.0;
        for (int x = 0; x < side; ++x) {
            const double s = 2.0 * (x + 0.5) / side - 1.0;
            std::array<double, 3> direction{};
            switch (face) {
            case 0:
                direction = {1.0, -t, -s};
                break;
            case 1:
                direction = {-1.0, -t, s};
                break;
            case 2:
                direction = {s, 1.0, t};
                break;
            case 3:
                direction = {s, -1.0, -t};
                break;
            case 4:
                direction = {s, -t, 1.0};
                break;
            default:
                direction = {-s, -t, -1.0};
                break;
            }
            const double length =
                std::sqrt(direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2]);
            const double longitude = std::atan2(direction[0] / length, -direction[2] / length);
            const double latitude = std::acos(std::clamp(direction[1] / length, -1.0, 1.0));
            map_x.at<f32>(y, x) = static_cast<f32>((longitude / (2.0 * pi) + 0.5) * width - 0.5);
            map_y.at<f32>(y, x) = static_cast<f32>(std::clamp(latitude / pi * height - 0.5, 0.0, height - 1.0));
        }
    }
    cv::Mat projected;
    cv::remap(equirect, projected, map_x, map_y, cv::INTER_LINEAR, cv::BORDER_WRAP);
    return projected;
}

Layers nextMipLevel(const Layers &layers, bool volume, bool normal) {
    Layers next;
    next.reserve(layers.size());
    for (const cv::Mat &layer : layers) {
        cv::Mat reduced;
        cv::resize(layer, reduced, {std::max(1, layer.cols / 2), std::max(1, layer.rows / 2)}, 0.0, 0.0,
                   cv::INTER_AREA);
        next.push_back(std::move(reduced));
    }
    if (volume) {
        // Slice j of the next level averages the source slices [j * d / d', (j + 1) * d / d'), which matches the
        // RHI rule depth' = max(1, depth / 2) for odd depths too.
        const usize depth = next.size();
        const usize next_depth = std::max<usize>(1, depth / 2);
        Layers merged;
        for (usize slice = 0; slice < next_depth; ++slice) {
            const usize begin = slice * depth / next_depth;
            const usize end = (slice + 1) * depth / next_depth;
            cv::Mat sum = next[begin].clone();
            for (usize source = begin + 1; source < end; ++source) {
                sum += next[source];
            }
            merged.push_back(sum / static_cast<double>(end - begin));
        }
        next = std::move(merged);
    }
    if (normal) {
        for (cv::Mat &layer : next) {
            layer = renormalized(layer);
        }
    }
    return next;
}

void appendEncoded(const cv::Mat &working, TextureFormat format, const TextureTexelLayout &layout,
                   std::vector<u8> &payload) {
    // `value` must not share `working`'s buffer before the merge: the caller downsamples `working` into the next
    // mip level afterwards, so an in-place encode would compound the sRGB curve once per level.
    cv::Mat value;
    if (format == TextureFormat::RGBA8SRGB) {
        std::vector<cv::Mat> planes;
        cv::split(working, planes);
        for (usize channel = 0; channel < 3; ++channel) {
            planes[channel] = linearToSrgb(planes[channel]);
        }
        cv::merge(planes, value);
    } else {
        value = working;
    }
    cv::Mat encoded;
    switch (layout.data_type) {
    case TextureDataType::UInt8:
        value.convertTo(encoded, CV_8U, 255.0);
        break;
    case TextureDataType::Float16:
        value.convertTo(encoded, CV_16F);
        break;
    default:
        encoded = value.isContinuous() ? value : value.clone();
        break;
    }
    const auto *bytes = encoded.ptr<u8>();
    payload.insert(payload.end(), bytes, bytes + encoded.total() * encoded.elemSize());
}

struct EncodePlan {
    TextureFormat format{TextureFormat::RGBA8SRGB};
    TextureTexelLayout layout;
    bool decode_srgb{false};
    bool normal{false};
};

Result<EncodePlan, std::string> planEncoding(TextureContent content, const Option<TextureFormat> &format,
                                             const std::vector<DecodedImage> &images) {
    int channels = 0;
    bool display_encoded = true;
    for (const DecodedImage &image : images) {
        channels = std::max(channels, image.pixels.channels());
        display_encoded = display_encoded && image.display_encoded;
    }
    EncodePlan plan;
    plan.normal = content == TextureContent::Normal;
    plan.decode_srgb = display_encoded && (content == TextureContent::Color || content == TextureContent::HDR);
    if (plan.normal && channels < 3) {
        return Err("Normal textures need RGB sources");
    }
    if (format) {
        plan.format = *format;
    } else {
        switch (content) {
        case TextureContent::Color:
            plan.format = TextureFormat::RGBA8SRGB;
            break;
        case TextureContent::Normal:
            plan.format = TextureFormat::RGBA8UNorm;
            break;
        case TextureContent::HDR:
            plan.format = TextureFormat::RGBA16Float;
            break;
        case TextureContent::Data:
            if (!display_encoded) {
                plan.format = channels == 1   ? TextureFormat::R32Float
                              : channels == 2 ? TextureFormat::RG32Float
                                              : TextureFormat::RGBA32Float;
                break;
            }
            [[fallthrough]];
        case TextureContent::Linear:
        case TextureContent::Count:
            plan.format = channels == 1   ? TextureFormat::R8UNorm
                          : channels == 2 ? TextureFormat::RG8UNorm
                                          : TextureFormat::RGBA8UNorm;
            break;
        }
    }
    if (plan.format == TextureFormat::RGBA8SRGB && content != TextureContent::Color) {
        return Err("Format rgba8_srgb requires usage 'color'");
    }
    const Option<TextureTexelLayout> layout = textureAssetTexelLayout(plan.format);
    if (!layout) {
        return Err("Unsupported texture asset format");
    }
    if (plan.normal && layout->channels < 3) {
        return Err("Normal textures need a format with at least three channels");
    }
    plan.layout = *layout;
    return Ok(plan);
}

Result<TextureAssetData, std::string> assemble(u64 content_hash, TextureDimension dimension, const EncodePlan &plan,
                                               Layers base, bool generate_mips, u32 min_mip_size) {
    if (base.empty()) {
        return Err("Texture has no layers");
    }
    const cv::Size size = base.front().size();
    for (const cv::Mat &layer : base) {
        if (layer.size() != size) {
            return Err("Every texture layer, face, and slice must have the same size");
        }
    }
    if (cubeTextureDimension(dimension) && size.width != size.height) {
        return Err("Cube faces must be square");
    }
    const bool volume = dimension == TextureDimension::Texture3D;
    if (static_cast<u32>(std::max(size.width, size.height)) > texture_asset_maximum_extent ||
        base.size() > (volume ? texture_asset_maximum_extent : texture_asset_maximum_layers)) {
        return Err("Texture exceeds the maximum asset extent or layer count");
    }

    TextureAssetData data;
    data.content_hash = content_hash;
    data.info.dimension = dimension;
    data.info.format = plan.format;
    data.info.extent = {static_cast<u32>(size.width), static_cast<u32>(size.height),
                        volume ? static_cast<u32>(base.size()) : 1U};
    data.info.array_layers = volume ? 1U : static_cast<u32>(base.size());

    Layers level = std::move(base);
    for (u32 mip = 0;; ++mip) {
        if (volume) {
            TextureSubresource subresource;
            subresource.mip_level = mip;
            subresource.extent = {static_cast<u32>(level.front().cols), static_cast<u32>(level.front().rows),
                                  static_cast<u32>(level.size())};
            data.payload.resize((data.payload.size() + texture_payload_alignment - 1) / texture_payload_alignment *
                                texture_payload_alignment);
            subresource.offset = data.payload.size();
            for (const cv::Mat &slice : level) {
                appendEncoded(slice, plan.format, plan.layout, data.payload);
            }
            subresource.size = data.payload.size() - subresource.offset;
            data.subresources.push_back(subresource);
        } else {
            for (usize layer = 0; layer < level.size(); ++layer) {
                TextureSubresource subresource;
                subresource.mip_level = mip;
                subresource.array_layer = static_cast<u32>(layer);
                subresource.extent = {static_cast<u32>(level[layer].cols), static_cast<u32>(level[layer].rows), 1};
                data.payload.resize((data.payload.size() + texture_payload_alignment - 1) / texture_payload_alignment *
                                    texture_payload_alignment);
                subresource.offset = data.payload.size();
                appendEncoded(level[layer], plan.format, plan.layout, data.payload);
                subresource.size = data.payload.size() - subresource.offset;
                data.subresources.push_back(subresource);
            }
        }
        const u32 largest = static_cast<u32>(
            std::max({level.front().cols, level.front().rows, volume ? static_cast<int>(level.size()) : 1}));
        if (!generate_mips || largest <= std::max(min_mip_size, 1U)) {
            data.info.mip_levels = mip + 1;
            break;
        }
        level = nextMipLevel(level, volume, plan.normal);
    }
    auto valid = data.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(data));
}

Result<std::vector<DecodedImage>, std::string> decodeAll(const std::vector<std::filesystem::path> &paths, bool flip_y) {
    std::vector<DecodedImage> images;
    for (const auto &path : paths) {
        auto image = decodeFile(path, flip_y);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        images.push_back(std::move(image).unwrap());
    }
    return Ok(std::move(images));
}

Result<std::vector<DecodedImage>, std::string> decodeVolume(const TextureAssetDescriptor &descriptor) {
    if (descriptor.tiles[0] != 0) {
        auto atlas = decodeFile(descriptor.images.front(), descriptor.flip_y);
        if (!atlas) {
            return Err(std::move(atlas).unwrap_err());
        }
        return splitAtlas(atlas.unwrap(), descriptor.tiles);
    }
    if (descriptor.images.size() == 1 && textureLutSource(descriptor.images.front())) {
        return decodeCubeLut(descriptor.images.front());
    }
    return decodeAll(descriptor.images, descriptor.flip_y);
}

} // namespace

Result<TextureAssetData, std::string> TextureCompiler::compile(const TextureAssetDescriptor &descriptor) const {
    const bool cubes = cubeTextureDimension(descriptor.dimension);
    std::vector<DecodedImage> images;
    if (descriptor.dimension == TextureDimension::Texture3D) {
        auto decoded = decodeVolume(descriptor);
        if (!decoded) {
            return Err(std::move(decoded).unwrap_err());
        }
        images = std::move(decoded).unwrap();
    } else if (!cubes) {
        auto decoded = decodeAll(descriptor.images, descriptor.flip_y);
        if (!decoded) {
            return Err(std::move(decoded).unwrap_err());
        }
        images = std::move(decoded).unwrap();
    } else {
        for (const TextureCubeSource &cube : descriptor.cubes) {
            auto decoded =
                decodeAll(cube.equirect.empty() ? cube.faces : std::vector<std::filesystem::path>{cube.equirect},
                          descriptor.flip_y);
            if (!decoded) {
                return Err(std::move(decoded).unwrap_err());
            }
            for (DecodedImage &image : decoded.unwrap()) {
                images.push_back(std::move(image));
            }
        }
    }

    auto planned = planEncoding(descriptor.content, descriptor.format, images);
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }
    const EncodePlan plan = planned.unwrap();
    Layers layers;
    if (!cubes) {
        for (const DecodedImage &image : images) {
            layers.push_back(toWorking(image, plan.layout.channels, plan.decode_srgb));
        }
    } else {
        usize next_image = 0;
        for (const TextureCubeSource &cube : descriptor.cubes) {
            if (cube.equirect.empty()) {
                for (usize face = 0; face < texture_cube_face_count; ++face) {
                    layers.push_back(toWorking(images[next_image++], plan.layout.channels, plan.decode_srgb));
                }
                continue;
            }
            const cv::Mat equirect = toWorking(images[next_image++], plan.layout.channels, plan.decode_srgb);
            for (usize face = 0; face < texture_cube_face_count; ++face) {
                layers.push_back(projectEquirectFace(equirect, face, descriptor.cube_size));
            }
        }
    }
    auto data = assemble(textureContentHash(descriptor), descriptor.dimension, plan, std::move(layers),
                         descriptor.generate_mips, descriptor.min_mip_size);
    if (!data) {
        return Err("Texture '" + descriptor.id + "': " + data.unwrap_err());
    }
    return data;
}

Result<TextureAssetData, std::string> TextureCompiler::compileImage(const std::filesystem::path &source,
                                                                    const TextureImportOptions &options) const {
    auto bytes = readBytes(source);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    return compileImage(bytes.unwrap().data(), bytes.unwrap().size(), options);
}

Result<TextureAssetData, std::string> TextureCompiler::compileImage(const u8 *encoded, usize byte_count,
                                                                    const TextureImportOptions &options) const {
    auto image = decodeBytes(encoded, byte_count, "encoded image", options.flip_y);
    if (!image) {
        return Err(std::move(image).unwrap_err());
    }
    const std::vector<DecodedImage> images{std::move(image).unwrap()};
    auto planned = planEncoding(options.content, none, images);
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }
    const EncodePlan plan = planned.unwrap();
    return assemble(textureImportHash(encoded, byte_count, options), TextureDimension::Texture2D, plan,
                    {toWorking(images.front(), plan.layout.channels, plan.decode_srgb)}, options.generate_mips, 1);
}

u64 TextureCompiler::decodeInvocationCount() { return decode_invocations.load(); }

void TextureCompiler::resetDecodeInvocationCount() { decode_invocations.store(0); }

} // namespace vernon::render
