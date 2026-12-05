#ifndef VERNON_TEXTURE_ASSET_H
#define VERNON_TEXTURE_ASSET_H

#include "render/texture/texture_storage.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <nlohmann/json_fwd.hpp>

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render {

inline constexpr u32 texture_manifest_version = 3;
inline constexpr std::string_view texture_manifest_suffix = ".texture.json";

/// What the texels mean, which selects the default format and how mips are filtered.
enum class TextureContent : u8 { Color, Linear, Normal, Data, HDR, Count };
enum class TextureStreaming : u8 { Resident, Virtual, Auto, Count };

/// One cube of a cube or cube-array texture: either six face images in +X, -X, +Y, -Y, +Z, -Z order, or one
/// equirectangular image projected onto faces of the descriptor's `cube_size`.
struct TextureCubeSource {
    std::vector<std::filesystem::path> faces;
    std::filesystem::path equirect;
};

/// An authored `*.texture.json` (schema 3) with every source path resolved and checked against the asset root.
struct TextureAssetDescriptor {
    std::string id;
    TextureDimension dimension{TextureDimension::Texture2D};
    TextureContent content{TextureContent::Color};
    Option<TextureFormat> format;
    bool flip_y{false};
    bool generate_mips{true};
    // The mip chain ends at the first level whose largest side is at most this size.
    u32 min_mip_size{1};
    TextureStreaming streaming{TextureStreaming::Auto};
    SamplerDescriptor3D sampler;

    // 2d: one image. 2d_array: one image per layer. 3d: one image per slice, or a single atlas split by `tiles`, or a
    // single `.cube` LUT.
    std::vector<std::filesystem::path> images;
    // Columns and rows of a 3d atlas, slices in row-major order; zero when `images` are slices or a LUT.
    std::array<u32, 2> tiles{0, 0};
    // cube: one entry. cube_array: one entry per cube.
    std::vector<TextureCubeSource> cubes;
    // Face size of equirectangular cubes; zero when every cube lists faces.
    u32 cube_size{0};

    std::filesystem::path manifest_path;
    std::filesystem::path asset_root;
};

/// Settings of a transient runtime import, which decodes one image into a 2d texture without a manifest.
struct TextureImportOptions {
    TextureContent content{TextureContent::Color};
    bool flip_y{false};
    bool generate_mips{true};
};

Result<TextureAssetDescriptor, std::string> parseTextureManifest(const std::filesystem::path &manifest_path,
                                                                 const std::filesystem::path &asset_root);

/// FNV-1a 64 over every setting that changes texels and over the source bytes; id, streaming, sampler, and file
/// locations are excluded so identical content shares one artifact.
u64 textureContentHash(const TextureAssetDescriptor &descriptor);
u64 textureImportHash(const u8 *encoded, usize byte_count, const TextureImportOptions &options);
std::string textureHashString(u64 hash);
Result<u64, std::string> parseTextureHash(std::string_view text);

/// Images decode through stb_image / tinyexr; `.cube` LUTs are the only non-image source and only for 3d textures.
/// Extensions match case-insensitively.
bool textureImageSource(const std::filesystem::path &path);
bool textureLutSource(const std::filesystem::path &path);

/// A non-empty '/'-separated logical path without empty, '.', or '..' segments or backslashes.
bool validTextureAssetId(std::string_view id);
std::string_view textureDimensionName(TextureDimension dimension);
/// The manifest `usage` naming `content`.
std::string_view textureContentName(TextureContent content);
Result<TextureDimension, std::string> parseTextureDimension(std::string_view name);
std::string_view textureStreamingName(TextureStreaming streaming);
Result<TextureStreaming, std::string> parseTextureStreaming(std::string_view name);
std::string_view textureAssetFormatName(TextureFormat format);
Result<TextureFormat, std::string> parseTextureAssetFormat(std::string_view name);

/// Reads the sampler object of a texture manifest. Unspecified address modes take `fallback_address`.
Result<SamplerDescriptor3D, std::string> parseTextureSampler(const nlohmann::json &json,
                                                             SamplerAddressMode fallback_address);
nlohmann::json textureSamplerJson(const SamplerDescriptor3D &sampler);

} // namespace vernon::render

#endif
