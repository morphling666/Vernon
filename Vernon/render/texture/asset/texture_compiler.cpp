#include "texture_compiler.h"

#include "render/image.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>

namespace vernon::render {
namespace {

std::atomic<u64> decode_invocations{0};
constexpr double pi = 3.14159265358979323846;
constexpr u32 maximum_lut_size = 256;

using Layers = std::vector<Image>;

Result<DecodedImage, std::string> decodeBytes(const u8 *encoded, usize byte_count, const std::string &label,
                                              bool flip_y) {
    if (encoded == nullptr || byte_count == 0) {
        return Err("Texture source is empty: " + label);
    }
    ++decode_invocations;
    return decodeImageBytes(encoded, byte_count, label, flip_y);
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
    slices.reserve(size);
    for (u32 blue = 0; blue < size; ++blue) {
        DecodedImage slice{Image::createF32(size, size, 3), false};
        for (u32 green = 0; green < size; ++green) {
            for (u32 red = 0; red < size; ++red) {
                const usize index = 3 * (static_cast<usize>(red) + static_cast<usize>(green) * size +
                                         static_cast<usize>(blue) * size * size);
                slice.pixels.setF32<3>(green, red, {values[index], values[index + 1], values[index + 2]});
            }
        }
        slices.push_back(std::move(slice));
    }
    return Ok(std::move(slices));
}

Result<std::vector<DecodedImage>, std::string> splitAtlas(const DecodedImage &atlas, std::array<u32, 2> tiles) {
    const u32 columns = tiles[0];
    const u32 rows = tiles[1];
    if (atlas.pixels.width() % columns != 0 || atlas.pixels.height() % rows != 0) {
        return Err("3d atlas size must divide evenly into its tiles");
    }
    const u32 width = atlas.pixels.width() / columns;
    const u32 height = atlas.pixels.height() / rows;
    std::vector<DecodedImage> slices;
    slices.reserve(static_cast<usize>(columns) * rows);
    for (u32 row = 0; row < rows; ++row) {
        for (u32 column = 0; column < columns; ++column) {
            slices.push_back({atlas.pixels.crop(column * width, row * height, width, height), atlas.display_encoded});
        }
    }
    return Ok(std::move(slices));
}

f32 srgbToLinear(f32 value) {
    if (value <= 0.04045F) {
        return value / 12.92F;
    }
    return std::pow((std::max(value, 0.0F) + 0.055F) / 1.055F, 2.4F);
}

f32 linearToSrgb(f32 value) {
    const f32 clamped = std::clamp(value, 0.0F, 1.0F);
    if (clamped <= 0.0031308F) {
        return clamped * 12.92F;
    }
    return (std::pow(clamped, 1.0F / 2.4F) * 1.055F) - 0.055F;
}

/// Sources expand to RGBA (gray replicates, missing alpha is opaque); the texture keeps the leading `channels`.
Image toWorking(const DecodedImage &image, u32 channels, bool decode_srgb) {
    const u32 width = image.pixels.width();
    const u32 height = image.pixels.height();
    const u32 src_channels = image.pixels.channels();
    const bool has_alpha = src_channels == 2 || src_channels == 4;
    Image working = Image::createF32(width, height, channels);
    const f32 *src = image.pixels.dataF32();
    f32 *dst = working.dataF32();
    const usize count = image.pixels.pixelCount();
    for (usize i = 0; i < count; ++i) {
        const f32 *p = src + (i * src_channels);
        std::array<f32, 4> rgba{};
        if (src_channels <= 2) {
            rgba[0] = p[0];
            rgba[1] = p[0];
            rgba[2] = p[0];
        } else {
            rgba[0] = p[0];
            rgba[1] = p[1];
            rgba[2] = p[2];
        }
        if (decode_srgb) {
            rgba[0] = srgbToLinear(rgba[0]);
            rgba[1] = srgbToLinear(rgba[1]);
            rgba[2] = srgbToLinear(rgba[2]);
        }
        rgba[3] = has_alpha ? p[src_channels - 1] : 1.0F;
        f32 *out = dst + (i * channels);
        for (u32 c = 0; c < channels; ++c) {
            out[c] = rgba[c];
        }
    }
    return working;
}

Image renormalized(const Image &working) {
    Image result = working;
    const u32 ch = result.channels();
    const usize count = result.pixelCount();
    f32 *data = result.dataF32();
    for (usize i = 0; i < count; ++i) {
        f32 *p = data + (i * ch);
        const f32 nx = (p[0] * 2.0F) - 1.0F;
        const f32 ny = (p[1] * 2.0F) - 1.0F;
        const f32 nz = (p[2] * 2.0F) - 1.0F;
        const f32 length = std::max(std::sqrt((nx * nx) + (ny * ny) + (nz * nz)), 1e-8F);
        p[0] = ((nx / length) * 0.5F) + 0.5F;
        p[1] = ((ny / length) * 0.5F) + 0.5F;
        p[2] = ((nz / length) * 0.5F) + 0.5F;
    }
    return result;
}

u32 wrapIndex(int index, int extent) {
    const int wrapped = index % extent;
    return static_cast<u32>(wrapped < 0 ? wrapped + extent : wrapped);
}

/// Face directions follow the cube-map convention shared by OpenGL, Vulkan, and Direct3D: face pixel (s, t) in
/// [-1, 1] with t growing downwards maps to the direction below. Equirect longitude 0 (the image center) faces -Z.
Image projectEquirectFace(const Image &equirect, usize face, u32 size) {
    const u32 ch = equirect.channels();
    Image projected = Image::createF32(size, size, ch);
    const int width = static_cast<int>(equirect.width());
    const int height = static_cast<int>(equirect.height());
    const double dw = static_cast<double>(width);
    const double dh = static_cast<double>(height);
    for (u32 y = 0; y < size; ++y) {
        const double t = (2.0 * (static_cast<double>(y) + 0.5) / static_cast<double>(size)) - 1.0;
        for (u32 x = 0; x < size; ++x) {
            const double s = (2.0 * (static_cast<double>(x) + 0.5) / static_cast<double>(size)) - 1.0;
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
            const double length = std::sqrt((direction[0] * direction[0]) + (direction[1] * direction[1]) +
                                            (direction[2] * direction[2]));
            const double longitude = std::atan2(direction[0] / length, -direction[2] / length);
            const double latitude = std::acos(std::clamp(direction[1] / length, -1.0, 1.0));
            const double sample_x = (((longitude / (2.0 * pi)) + 0.5) * dw) - 0.5;
            const double sample_y = std::clamp(((latitude / pi) * dh) - 0.5, 0.0, dh - 1.0);

            const int x0 = static_cast<int>(std::floor(sample_x));
            const int y0 = static_cast<int>(std::floor(sample_y));
            const f32 fx = static_cast<f32>(sample_x - x0);
            const f32 fy = static_cast<f32>(sample_y - y0);

            const u32 ix0 = wrapIndex(x0, width);
            const u32 ix1 = wrapIndex(x0 + 1, width);
            const u32 iy0 = static_cast<u32>(std::clamp(y0, 0, height - 1));
            const u32 iy1 = static_cast<u32>(std::clamp(y0 + 1, 0, height - 1));

            const f32 *p00 = equirect.pixelF32(iy0, ix0);
            const f32 *p10 = equirect.pixelF32(iy0, ix1);
            const f32 *p01 = equirect.pixelF32(iy1, ix0);
            const f32 *p11 = equirect.pixelF32(iy1, ix1);
            f32 *out = projected.pixelF32(y, x);
            for (u32 c = 0; c < ch; ++c) {
                const f32 top = p00[c] + (fx * (p10[c] - p00[c]));
                const f32 bottom = p01[c] + (fx * (p11[c] - p01[c]));
                out[c] = top + (fy * (bottom - top));
            }
        }
    }
    return projected;
}

Result<Layers, std::string> nextMipLevel(const Layers &layers, bool volume, bool normal) {
    Layers next;
    next.reserve(layers.size());
    for (const Image &layer : layers) {
        const u32 next_w = std::max<u32>(1U, layer.width() / 2U);
        const u32 next_h = std::max<u32>(1U, layer.height() / 2U);
        auto reduced = resizeImage(layer, next_w, next_h);
        if (!reduced) {
            return Err(std::move(reduced).unwrap_err());
        }
        next.push_back(std::move(reduced).unwrap());
    }
    if (volume) {
        // Slice j of the next level averages the source slices [j * d / d', (j + 1) * d / d'), which matches the
        // RHI rule depth' = max(1, depth / 2) for odd depths too.
        const usize depth = next.size();
        const usize next_depth = std::max<usize>(1, depth / 2);
        Layers merged;
        merged.reserve(next_depth);
        for (usize slice = 0; slice < next_depth; ++slice) {
            const usize begin = slice * depth / next_depth;
            const usize end = (slice + 1) * depth / next_depth;
            Image sum = next[begin];
            f32 *dst = sum.dataF32();
            const usize values = sum.valueCount();
            for (usize source = begin + 1; source < end; ++source) {
                const f32 *src = next[source].dataF32();
                for (usize i = 0; i < values; ++i) {
                    dst[i] += src[i];
                }
            }
            const f32 inv = 1.0F / static_cast<f32>(end - begin);
            for (usize i = 0; i < values; ++i) {
                dst[i] *= inv;
            }
            merged.push_back(std::move(sum));
        }
        next = std::move(merged);
    }
    if (normal) {
        for (Image &layer : next) {
            layer = renormalized(layer);
        }
    }
    return Ok(std::move(next));
}

u8 quantizeUnorm8(f32 value) {
    if (!std::isfinite(value)) {
        return value > 0.0F ? u8{255} : u8{0};
    }
    return static_cast<u8>(std::lround(std::clamp(value, 0.0F, 1.0F) * 255.0F));
}

void appendEncoded(const Image &working, TextureFormat format, const TextureTexelLayout &layout,
                   std::vector<u8> &payload) {
    const f32 *src = working.dataF32();
    const usize pixels = working.pixelCount();
    const u32 ch = working.channels();
    const usize values = working.valueCount();

    if (layout.data_type == TextureDataType::UInt8) {
        const usize start = payload.size();
        payload.resize(start + values);
        u8 *dst = payload.data() + start;
        if (format == TextureFormat::RGBA8SRGB) {
            for (usize i = 0; i < pixels; ++i) {
                const f32 *p = src + (i * ch);
                u8 *out = dst + (i * ch);
                for (u32 c = 0; c < ch; ++c) {
                    const f32 encoded = c < 3 ? linearToSrgb(p[c]) : p[c];
                    out[c] = quantizeUnorm8(encoded);
                }
            }
        } else {
            for (usize i = 0; i < values; ++i) {
                dst[i] = quantizeUnorm8(src[i]);
            }
        }
        return;
    }

    if (layout.data_type == TextureDataType::Float16) {
        const usize start = payload.size();
        payload.resize(start + (values * sizeof(u16)));
        u8 *dst = payload.data() + start;
        for (usize i = 0; i < values; ++i) {
            const u16 half = floatToHalf(src[i]);
            std::memcpy(dst + (i * sizeof(u16)), &half, sizeof(u16));
        }
        return;
    }

    const usize byte_count = values * sizeof(f32);
    const usize start = payload.size();
    payload.resize(start + byte_count);
    std::memcpy(payload.data() + start, src, byte_count);
}

struct EncodePlan {
    TextureFormat format{TextureFormat::RGBA8SRGB};
    TextureTexelLayout layout;
    bool decode_srgb{false};
    bool normal{false};
};

Result<EncodePlan, std::string> planEncoding(TextureContent content, const Option<TextureFormat> &format,
                                             const std::vector<DecodedImage> &images) {
    u32 channels = 0;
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
    const u32 width = base.front().width();
    const u32 height = base.front().height();
    for (const Image &layer : base) {
        if (layer.width() != width || layer.height() != height) {
            return Err("Every texture layer, face, and slice must have the same size");
        }
    }
    if (cubeTextureDimension(dimension) && width != height) {
        return Err("Cube faces must be square");
    }
    const bool volume = dimension == TextureDimension::Texture3D;
    if (std::max(width, height) > texture_asset_maximum_extent ||
        base.size() > (volume ? texture_asset_maximum_extent : texture_asset_maximum_layers)) {
        return Err("Texture exceeds the maximum asset extent or layer count");
    }

    TextureAssetData data;
    data.content_hash = content_hash;
    data.info.dimension = dimension;
    data.info.format = plan.format;
    data.info.extent = {width, height, volume ? static_cast<u32>(base.size()) : 1U};
    data.info.array_layers = volume ? 1U : static_cast<u32>(base.size());

    Layers level = std::move(base);
    for (u32 mip = 0;; ++mip) {
        if (volume) {
            TextureSubresource subresource;
            subresource.mip_level = mip;
            subresource.extent = {level.front().width(), level.front().height(), static_cast<u32>(level.size())};
            data.payload.resize((data.payload.size() + texture_payload_alignment - 1) / texture_payload_alignment *
                                texture_payload_alignment);
            subresource.offset = data.payload.size();
            for (const Image &slice : level) {
                appendEncoded(slice, plan.format, plan.layout, data.payload);
            }
            subresource.size = data.payload.size() - subresource.offset;
            data.subresources.push_back(subresource);
        } else {
            for (usize layer = 0; layer < level.size(); ++layer) {
                TextureSubresource subresource;
                subresource.mip_level = mip;
                subresource.array_layer = static_cast<u32>(layer);
                subresource.extent = {level[layer].width(), level[layer].height(), 1};
                data.payload.resize((data.payload.size() + texture_payload_alignment - 1) / texture_payload_alignment *
                                    texture_payload_alignment);
                subresource.offset = data.payload.size();
                appendEncoded(level[layer], plan.format, plan.layout, data.payload);
                subresource.size = data.payload.size() - subresource.offset;
                data.subresources.push_back(subresource);
            }
        }
        const u32 largest =
            std::max({level.front().width(), level.front().height(), volume ? static_cast<u32>(level.size()) : 1U});
        if (!generate_mips || largest <= std::max(min_mip_size, 1U)) {
            data.info.mip_levels = mip + 1;
            break;
        }
        auto next = nextMipLevel(level, volume, plan.normal);
        if (!next) {
            return Err(std::move(next).unwrap_err());
        }
        level = std::move(next).unwrap();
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
            const Image equirect = toWorking(images[next_image++], plan.layout.channels, plan.decode_srgb);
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
