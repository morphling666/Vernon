#include "texture_artifact.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <type_traits>

namespace vernon::render {
namespace {

constexpr u32 artifact_magic = 0x58455456; // "VTEX" in little-endian byte order.
constexpr u16 header_size = 64;
constexpr u32 subresource_record_size = 40;
constexpr u32 maximum_mip_levels = 32;

constexpr TextureUsage asset_usage = TextureUsage::Sampled | TextureUsage::TransferDestination;

u64 alignUp(u64 value) {
    return (value + texture_payload_alignment - 1) / texture_payload_alignment * texture_payload_alignment;
}

class LittleEndianWriter {
public:
    template <typename T> void put(T value) {
        static_assert(std::is_unsigned_v<T>, "Only unsigned integers are serialized");
        for (usize byte = 0; byte < sizeof(T); ++byte) {
            bytes.push_back(static_cast<char>((value >> (8U * byte)) & 0xFFU));
        }
    }
    void pad(usize size) { bytes.resize(size, '\0'); }

    std::string bytes;
};

class LittleEndianReader {
public:
    LittleEndianReader(const std::string &bytes, usize offset) : bytes_(bytes), offset_(offset) {}

    template <typename T> T get() {
        static_assert(std::is_unsigned_v<T>, "Only unsigned integers are serialized");
        T value = 0;
        for (usize byte = 0; byte < sizeof(T); ++byte) {
            value |= static_cast<T>(static_cast<T>(static_cast<u8>(bytes_[offset_ + byte])) << (8U * byte));
        }
        offset_ += sizeof(T);
        return value;
    }
    void skip(usize size) { offset_ += size; }

private:
    const std::string &bytes_;
    usize offset_;
};

struct ArtifactHeader {
    u64 content_hash{0};
    u8 dimension{0};
    u8 format{0};
    std::array<u32, 3> extent{};
    u32 array_layers{0};
    u32 mip_levels{0};
    u32 subresource_count{0};
    u64 payload_offset{0};
    u64 payload_size{0};
};

Result<ArtifactHeader, std::string> parseHeader(const std::string &bytes) {
    if (bytes.size() < header_size) {
        return Err("Truncated texture artifact header");
    }
    LittleEndianReader reader(bytes, 0);
    if (reader.get<u32>() != artifact_magic) {
        return Err("Invalid texture artifact magic");
    }
    if (reader.get<u16>() != texture_artifact_version || reader.get<u16>() != header_size) {
        return Err("Unsupported texture artifact version");
    }
    ArtifactHeader header;
    header.content_hash = reader.get<u64>();
    header.dimension = reader.get<u8>();
    header.format = reader.get<u8>();
    reader.skip(2);
    for (u32 &axis : header.extent) {
        axis = reader.get<u32>();
    }
    header.array_layers = reader.get<u32>();
    header.mip_levels = reader.get<u32>();
    header.subresource_count = reader.get<u32>();
    if (reader.get<u32>() != subresource_record_size) {
        return Err("Unsupported texture artifact subresource record size");
    }
    header.payload_offset = reader.get<u64>();
    header.payload_size = reader.get<u64>();
    return Ok(header);
}

} // namespace

Option<TextureTexelLayout> textureAssetTexelLayout(TextureFormat format) {
    switch (format) {
    case TextureFormat::R8UNorm:
        return TextureTexelLayout{TextureDataFormat::R, TextureDataType::UInt8, 1, 1};
    case TextureFormat::RG8UNorm:
        return TextureTexelLayout{TextureDataFormat::RG, TextureDataType::UInt8, 2, 2};
    case TextureFormat::RGBA8UNorm:
    case TextureFormat::RGBA8SRGB:
        return TextureTexelLayout{TextureDataFormat::RGBA, TextureDataType::UInt8, 4, 4};
    case TextureFormat::R16Float:
        return TextureTexelLayout{TextureDataFormat::R, TextureDataType::Float16, 1, 2};
    case TextureFormat::RGBA16Float:
        return TextureTexelLayout{TextureDataFormat::RGBA, TextureDataType::Float16, 4, 8};
    case TextureFormat::R32Float:
        return TextureTexelLayout{TextureDataFormat::R, TextureDataType::Float32, 1, 4};
    case TextureFormat::RG32Float:
        return TextureTexelLayout{TextureDataFormat::RG, TextureDataType::Float32, 2, 8};
    case TextureFormat::RGBA32Float:
        return TextureTexelLayout{TextureDataFormat::RGBA, TextureDataType::Float32, 4, 16};
    default:
        return none;
    }
}

Result<Unit, std::string> TextureAssetData::validate() const {
    if (content_hash == 0) {
        return Err("Texture data has no content hash");
    }
    const bool bounded = std::all_of(info.extent.begin(), info.extent.end(),
                                     [](u32 axis) { return axis <= texture_asset_maximum_extent; }) &&
                         info.array_layers <= texture_asset_maximum_layers;
    if (!validTextureCreateInfo(info) || !bounded || info.usage != asset_usage ||
        info.mip_levels > maximum_mip_levels) {
        return Err("Texture data has an invalid shape, usage, or mip count");
    }
    const Option<TextureTexelLayout> layout = textureAssetTexelLayout(info.format);
    if (!layout) {
        return Err("Texture data format is not a texture asset format");
    }
    if (subresources.size() != static_cast<u64>(info.mip_levels) * info.array_layers) {
        return Err("Texture data must hold one subresource per mip level and array layer");
    }
    u64 next_offset = 0;
    for (usize index = 0; index < subresources.size(); ++index) {
        const TextureSubresource &subresource = subresources[index];
        const u32 mip = static_cast<u32>(index / info.array_layers);
        const u32 layer = static_cast<u32>(index % info.array_layers);
        if (subresource.mip_level != mip || subresource.array_layer != layer) {
            return Err("Texture data subresources must be ordered by mip level, then array layer");
        }
        u64 texels = 1;
        for (usize axis = 0; axis < subresource.extent.size(); ++axis) {
            if (subresource.extent[axis] != std::max(1U, info.extent[axis] >> mip)) {
                return Err("Texture data subresource extent does not match its mip level");
            }
            texels *= subresource.extent[axis];
        }
        if (subresource.size != texels * layout->bytes_per_texel ||
            subresource.offset % texture_payload_alignment != 0 || subresource.offset < next_offset ||
            subresource.offset > payload.size() || subresource.size > payload.size() - subresource.offset) {
            return Err("Texture data subresource payload range is invalid");
        }
        next_offset = subresource.offset + subresource.size;
    }
    return Ok(unit);
}

TextureTexelLayout TextureAssetData::texelLayout() const { return *textureAssetTexelLayout(info.format); }

std::vector<TextureUpload> TextureAssetData::uploads() const {
    const TextureTexelLayout layout = texelLayout();
    std::vector<TextureUpload> result;
    result.reserve(subresources.size());
    for (const TextureSubresource &subresource : subresources) {
        TextureUpload upload;
        upload.mip_level = subresource.mip_level;
        upload.array_layer = subresource.array_layer;
        upload.size = subresource.extent;
        upload.data_format = layout.data_format;
        upload.data_type = layout.data_type;
        upload.data = payload.data() + subresource.offset;
        result.push_back(upload);
    }
    return result;
}

Result<Unit, std::string> writeTextureArtifact(const TextureAssetData &data, const std::filesystem::path &path) {
    auto valid = data.validate();
    if (!valid) {
        return Err("Cannot write texture artifact: " + valid.unwrap_err());
    }
    const u64 payload_offset =
        alignUp(header_size + static_cast<u64>(data.subresources.size()) * subresource_record_size);
    LittleEndianWriter writer;
    writer.put(artifact_magic);
    writer.put(texture_artifact_version);
    writer.put(header_size);
    writer.put(data.content_hash);
    writer.put(static_cast<u8>(data.info.dimension));
    writer.put(static_cast<u8>(data.info.format));
    writer.put(u16{0});
    for (u32 axis : data.info.extent) {
        writer.put(axis);
    }
    writer.put(data.info.array_layers);
    writer.put(data.info.mip_levels);
    writer.put(static_cast<u32>(data.subresources.size()));
    writer.put(subresource_record_size);
    writer.put(payload_offset);
    writer.put(static_cast<u64>(data.payload.size()));
    for (const TextureSubresource &subresource : data.subresources) {
        writer.put(subresource.mip_level);
        writer.put(subresource.array_layer);
        for (u32 axis : subresource.extent) {
            writer.put(axis);
        }
        writer.put(u32{0});
        writer.put(subresource.offset);
        writer.put(subresource.size);
    }
    writer.pad(static_cast<usize>(payload_offset));
    writer.bytes.append(reinterpret_cast<const char *>(data.payload.data()), data.payload.size());

    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
        return Err("Cannot create texture artifact directory: " + error.message());
    }
    const auto temporary = path.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output.write(writer.bytes.data(), static_cast<std::streamsize>(writer.bytes.size()));
        if (!output) {
            return Err("Failed while writing texture artifact: " + temporary);
        }
    }
    std::filesystem::remove(path, error);
    error.clear();
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(temporary, error);
        return Err("Cannot publish texture artifact: " + path.string());
    }
    return Ok(unit);
}

Result<u64, std::string> readTextureArtifactHash(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open texture artifact: " + path.string());
    }
    std::string bytes(header_size, '\0');
    input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    bytes.resize(static_cast<usize>(input.gcount()));
    auto header = parseHeader(bytes);
    if (!header) {
        return Err(std::move(header).unwrap_err());
    }
    return Ok(header.unwrap().content_hash);
}

Result<TextureAssetData, std::string> readTextureArtifact(const std::filesystem::path &path, u64 expected_hash) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open texture artifact: " + path.string());
    }
    const std::string bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    auto parsed = parseHeader(bytes);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    const ArtifactHeader header = parsed.unwrap();
    if (expected_hash != 0 && header.content_hash != expected_hash) {
        return Err("Texture artifact content hash does not match its cooked manifest");
    }
    if (header.dimension >= static_cast<u8>(TextureDimension::Count) ||
        header.format >= static_cast<u8>(TextureFormat::Count)) {
        return Err("Texture artifact has an invalid dimension or format");
    }
    const u64 table_end = header_size + static_cast<u64>(header.subresource_count) * subresource_record_size;
    if (table_end > header.payload_offset || header.payload_offset > bytes.size() ||
        header.payload_size != bytes.size() - header.payload_offset) {
        return Err("Truncated or inconsistent texture artifact layout");
    }

    TextureAssetData data;
    data.content_hash = header.content_hash;
    data.info.dimension = static_cast<TextureDimension>(header.dimension);
    data.info.format = static_cast<TextureFormat>(header.format);
    data.info.extent = header.extent;
    data.info.array_layers = header.array_layers;
    data.info.mip_levels = header.mip_levels;
    data.info.usage = asset_usage;
    LittleEndianReader reader(bytes, header_size);
    data.subresources.resize(header.subresource_count);
    for (TextureSubresource &subresource : data.subresources) {
        subresource.mip_level = reader.get<u32>();
        subresource.array_layer = reader.get<u32>();
        for (u32 &axis : subresource.extent) {
            axis = reader.get<u32>();
        }
        reader.skip(sizeof(u32));
        subresource.offset = reader.get<u64>();
        subresource.size = reader.get<u64>();
    }
    data.payload.assign(bytes.begin() + static_cast<std::ptrdiff_t>(header.payload_offset), bytes.end());
    auto valid = data.validate();
    if (!valid) {
        return Err("Invalid texture artifact '" + path.string() + "': " + valid.unwrap_err());
    }
    return Ok(std::move(data));
}

} // namespace vernon::render
