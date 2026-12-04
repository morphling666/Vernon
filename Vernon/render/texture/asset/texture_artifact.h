#ifndef VERNON_TEXTURE_ARTIFACT_H
#define VERNON_TEXTURE_ARTIFACT_H

#include "render/texture/texture_storage.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render {

inline constexpr u16 texture_artifact_version = 5;
inline constexpr std::string_view texture_artifact_extension = ".cooked.vtex";
inline constexpr u64 texture_payload_alignment = 16;
inline constexpr u32 texture_asset_maximum_extent = 16384;
inline constexpr u32 texture_asset_maximum_layers = 2048;

struct TextureTexelLayout {
    TextureDataFormat data_format{TextureDataFormat::RGBA};
    TextureDataType data_type{TextureDataType::UInt8};
    u32 channels{4};
    u32 bytes_per_texel{4};
};

/// Formats a texture asset may hold, with the host layout of their texels.
Option<TextureTexelLayout> textureAssetTexelLayout(TextureFormat format);

/// One mip level of one RHI layer; `offset` indexes `TextureAssetData::payload`.
struct TextureSubresource {
    u32 mip_level{0};
    u32 array_layer{0};
    std::array<u32, 3> extent{1, 1, 1};
    u64 offset{0};
    u64 size{0};
};

/// Compiled texels of one texture. Subresources are ordered by mip level, then array layer; their payload ranges
/// are ascending, `texture_payload_alignment`-aligned, and non-overlapping. Call `validate()` after building one.
struct TextureAssetData {
    u64 content_hash{0};
    TextureCreateInfo info;
    std::vector<TextureSubresource> subresources;
    std::vector<u8> payload;

    Result<Unit, std::string> validate() const;
    /// Requires a valid texture.
    TextureTexelLayout texelLayout() const;
    /// Upload regions pointing into `payload`; they stay valid while this object is alive and unmodified.
    std::vector<TextureUpload> uploads() const;
};

/// `.cooked.vtex` v5, little-endian: a 64-byte header (dimension, format, extent, layers, mips, content hash), a table
/// of one 40-byte record per subresource, then the aligned payload.
Result<Unit, std::string> writeTextureArtifact(const TextureAssetData &data, const std::filesystem::path &path);
// A nonzero expected_hash rejects an artifact cooked from other source content.
Result<TextureAssetData, std::string> readTextureArtifact(const std::filesystem::path &path, u64 expected_hash = 0);
// Reads only the header, so an up-to-date check does not load the payload.
Result<u64, std::string> readTextureArtifactHash(const std::filesystem::path &path);

} // namespace vernon::render

#endif
