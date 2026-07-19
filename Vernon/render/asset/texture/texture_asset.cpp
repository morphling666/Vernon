#include "texture_asset.h"

#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace vernon::render {
namespace {

constexpr u32 cache_magic = 0x58455456; // "VTEX" in little-endian byte order.
constexpr std::uint32_t cache_header_size = 60;
constexpr std::uint32_t cache_mip_record_size = 24;
constexpr std::uint64_t fnv_offset = 14695981039346656037ULL;
constexpr std::uint64_t fnv_prime = 1099511628211ULL;
std::atomic<std::uint64_t> decode_invocations{0};

std::filesystem::path canonicalPath(const std::filesystem::path &path) {
    std::error_code error;
    auto result = std::filesystem::weakly_canonical(path, error);
    return error ? path.lexically_normal() : result;
}

bool isWithin(const std::filesystem::path &path, const std::filesystem::path &root) {
    const auto relative = canonicalPath(path).lexically_relative(canonicalPath(root));
    if (relative.empty()) {
        return canonicalPath(path) == canonicalPath(root);
    }
    return !relative.is_absolute() && *relative.begin() != "..";
}

bool hasTextureManifestSuffix(const std::filesystem::path &path) {
    constexpr const char *suffix = ".texture.json";
    const std::string name = path.filename().string();
    const std::size_t suffix_size = std::strlen(suffix);
    return name.size() >= suffix_size && name.compare(name.size() - suffix_size, suffix_size, suffix) == 0;
}

template <typename Enum>
Result<Enum, std::string> parseEnum(const std::string &value,
                                    std::initializer_list<std::pair<const char *, Enum>> values,
                                    const std::string &field) {
    for (const auto &[name, result] : values) {
        if (value == name) {
            return Ok(result);
        }
    }
    return Err("Invalid texture manifest field '" + field + "': " + value);
}

void hashBytes(std::uint64_t &hash, const void *data, std::size_t size) {
    const auto *bytes = static_cast<const std::uint8_t *>(data);
    for (std::size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= fnv_prime;
    }
}

template <typename T> void hashValue(std::uint64_t &hash, T value) { hashBytes(hash, &value, sizeof(value)); }

void hashString(std::uint64_t &hash, const std::string &value) {
    hashBytes(hash, value.data(), value.size());
    const std::uint8_t terminator = 0;
    hashBytes(hash, &terminator, 1);
}

std::size_t channelCount(render::TexturePixelFormat format) {
    switch (format) {
    case render::TexturePixelFormat::R:
        return 1;
    case render::TexturePixelFormat::RG:
        return 2;
    case render::TexturePixelFormat::RGB:
    case render::TexturePixelFormat::BGR:
        return 3;
    case render::TexturePixelFormat::RGBA:
    case render::TexturePixelFormat::BGRA:
        return 4;
    case render::TexturePixelFormat::Depth:
    case render::TexturePixelFormat::DepthStencil:
    case render::TexturePixelFormat::Count:
        return 0;
    }
    return 0;
}

struct TextureCacheHeader {
    u32 magic{cache_magic};
    u16 version{texture_cache_version};
    u16 reserved{0};
    u32 header_size{cache_header_size};
    u64 content_hash{0};
    u32 format{0};
    u32 pixel_format{0};
    u32 data_type{0};
    u32 usage{0};
    u32 wrap_s{0};
    u32 wrap_t{0};
    u32 min_filter{0};
    u32 mag_filter{0};
    u32 generate_mipmaps{0};
    u32 mip_count{0};

    void serialize(BinarySerializer &serializer) const {
        serializer << magic << version << reserved << header_size << content_hash << format << pixel_format << data_type
                   << usage << wrap_s << wrap_t << min_filter << mag_filter << generate_mipmaps << mip_count;
    }

    void deserialize(BinaryDeserializer &deserializer) {
        deserializer >> magic;
        deserializer >> version;
        deserializer >> reserved;
        deserializer >> header_size;
        deserializer >> content_hash;
        deserializer >> format;
        deserializer >> pixel_format;
        deserializer >> data_type;
        deserializer >> usage;
        deserializer >> wrap_s;
        deserializer >> wrap_t;
        deserializer >> min_filter;
        deserializer >> mag_filter;
        deserializer >> generate_mipmaps;
        deserializer >> mip_count;
    }
};

struct TextureCacheMipRecord {
    u32 width{0};
    u32 height{0};
    u64 offset{0};
    u64 size{0};

    void serialize(BinarySerializer &serializer) const { serializer << width << height << offset << size; }

    void deserialize(BinaryDeserializer &deserializer) {
        deserializer >> width;
        deserializer >> height;
        deserializer >> offset;
        deserializer >> size;
    }
};

template <typename Enum> bool enumInRange(Enum value, Enum minimum, Enum maximum) {
    return value >= minimum && value <= maximum;
}

const char *colorSpaceName(TextureColorSpace color_space) {
    return color_space == TextureColorSpace::Linear ? "linear" : "srgb";
}

const char *streamingName(TextureStreaming streaming) {
    switch (streaming) {
    case TextureStreaming::Resident:
        return "resident";
    case TextureStreaming::Virtual:
        return "virtual";
    case TextureStreaming::Auto:
        return "auto";
    }
    return "auto";
}

const char *wrapModeName(render::TextureWrapMode mode) {
    switch (mode) {
    case render::TextureWrapMode::Repeat:
        return "repeat";
    case render::TextureWrapMode::ClampToEdge:
        return "clamp_to_edge";
    case render::TextureWrapMode::MirroredRepeat:
        return "mirrored_repeat";
    case render::TextureWrapMode::Count:
        return "invalid";
    }
    return "repeat";
}

const char *filterModeName(render::TextureFilterMode mode) {
    switch (mode) {
    case render::TextureFilterMode::Nearest:
        return "nearest";
    case render::TextureFilterMode::Linear:
        return "linear";
    case render::TextureFilterMode::NearestMipmapNearest:
        return "nearest_mipmap_nearest";
    case render::TextureFilterMode::LinearMipmapLinear:
        return "linear_mipmap_linear";
    case render::TextureFilterMode::LinearMipmapNearest:
        return "linear_mipmap_nearest";
    case render::TextureFilterMode::NearestMipmapLinear:
        return "nearest_mipmap_linear";
    case render::TextureFilterMode::Count:
        return "invalid";
    }
    return "linear";
}

bool filterRequiresMipmaps(render::TextureFilterMode mode) {
    return mode != render::TextureFilterMode::Nearest && mode != render::TextureFilterMode::Linear;
}

Texture2DAssetResult compileImage(cv::Mat source, u64 content_hash, const render::TextureSamplerDescriptor2D &sampler,
                                  bool flip_y, TextureColorSpace color_space, bool generate_mips) {
    if (source.empty()) {
        return Err("Failed to decode Texture2D source");
    }
    if (source.depth() != CV_8U) {
        return Err("Only 8-bit Texture2D sources are supported");
    }
    if (flip_y) {
        cv::flip(source, source, 0);
    }
    Texture2DAssetData data;
    data.content_hash = content_hash;
    data.descriptor.sampler = sampler;
    data.descriptor.data_type = render::TextureDataType::UInt8;
    data.descriptor.usage = render::TextureUsage::Sampled;
    data.descriptor.generate_mipmaps = false;
    cv::Mat normalized;
    if (source.channels() == 1) {
        data.descriptor.format = render::TextureFormat::R8;
        data.descriptor.pixel_format = render::TexturePixelFormat::R;
        normalized = source;
    } else if (source.channels() == 2) {
        data.descriptor.format = render::TextureFormat::RG8;
        data.descriptor.pixel_format = render::TexturePixelFormat::RG;
        normalized = source;
    } else if (source.channels() == 3) {
        data.descriptor.format =
            color_space == TextureColorSpace::SRGB ? render::TextureFormat::SRGB8Alpha8 : render::TextureFormat::RGBA8;
        data.descriptor.pixel_format = render::TexturePixelFormat::RGBA;
        cv::cvtColor(source, normalized, cv::COLOR_BGR2RGBA);
    } else if (source.channels() == 4) {
        data.descriptor.format =
            color_space == TextureColorSpace::SRGB ? render::TextureFormat::SRGB8Alpha8 : render::TextureFormat::RGBA8;
        data.descriptor.pixel_format = render::TexturePixelFormat::RGBA;
        cv::cvtColor(source, normalized, cv::COLOR_BGRA2RGBA);
    } else {
        return Err("Unsupported Texture2D channel count: " + std::to_string(source.channels()));
    }
    while (true) {
        const cv::Mat contiguous = normalized.isContinuous() ? normalized : normalized.clone();
        Texture2DMipData mip;
        mip.width = static_cast<u32>(contiguous.cols);
        mip.height = static_cast<u32>(contiguous.rows);
        mip.pixels.assign(contiguous.data, contiguous.data + contiguous.total() * contiguous.elemSize());
        data.mips.push_back(std::move(mip));
        if (!generate_mips || (normalized.cols == 1 && normalized.rows == 1)) {
            break;
        }
        cv::Mat next;
        cv::resize(normalized, next, {std::max(1, normalized.cols / 2), std::max(1, normalized.rows / 2)}, 0.0, 0.0,
                   cv::INTER_AREA);
        normalized = std::move(next);
    }
    data.descriptor.size = {data.mips.front().width, data.mips.front().height};
    return Ok(std::move(data));
}

} // namespace

void Texture2DAssetDescriptor::serialize(BinarySerializer &serializer) const {
    serializer << texture_manifest_version;
    serializer << id;
    serializer << source.generic_string();
    serializer << static_cast<u8>(color_space);
    serializer << static_cast<u8>(flip_y);
    serializer << static_cast<u8>(generate_mips);
    serializer << static_cast<u8>(streaming);
    serializer << static_cast<u8>(sampler.wrap[0]);
    serializer << static_cast<u8>(sampler.wrap[1]);
    serializer << static_cast<u8>(sampler.min_filter);
    serializer << static_cast<u8>(sampler.mag_filter);
}

void Texture2DAssetDescriptor::deserialize(BinaryDeserializer &deserializer) {
    manifest_path.clear();
    asset_root.clear();
    source_path.clear();
    u32 version = 0;
    std::string source_string;
    u8 color_space_value = 0;
    u8 flip_y_value = 0;
    u8 generate_mips_value = 0;
    u8 streaming_value = 0;
    u8 wrap_s_value = 0;
    u8 wrap_t_value = 0;
    u8 min_filter_value = 0;
    u8 mag_filter_value = 0;
    deserializer >> version;
    deserializer >> id;
    deserializer >> source_string;
    deserializer >> color_space_value;
    deserializer >> flip_y_value;
    deserializer >> generate_mips_value;
    deserializer >> streaming_value;
    deserializer >> wrap_s_value;
    deserializer >> wrap_t_value;
    deserializer >> min_filter_value;
    deserializer >> mag_filter_value;
    if (version != texture_manifest_version) {
        throw std::runtime_error("Unsupported packed texture manifest version");
    }
    source = source_string;
    color_space = static_cast<TextureColorSpace>(color_space_value);
    flip_y = flip_y_value != 0;
    generate_mips = generate_mips_value != 0;
    streaming = static_cast<TextureStreaming>(streaming_value);
    sampler.wrap[0] = static_cast<render::TextureWrapMode>(wrap_s_value);
    sampler.wrap[1] = static_cast<render::TextureWrapMode>(wrap_t_value);
    sampler.min_filter = static_cast<render::TextureFilterMode>(min_filter_value);
    sampler.mag_filter = static_cast<render::TextureFilterMode>(mag_filter_value);
}

void Texture2DAssetDescriptor::serialize(nlohmann::json &json) const {
    json = {
        {"schema_version", texture_manifest_version},
        {"type", "texture"},
        {"id", id},
        {"source", source.generic_string()},
        {"import",
         {{"color_space", colorSpaceName(color_space)}, {"flip_y", flip_y}, {"generate_mips", generate_mips}}},
        {"streaming", streamingName(streaming)},
        {"sampler",
         {{"wrap_s", wrapModeName(sampler.wrap[0])},
          {"wrap_t", wrapModeName(sampler.wrap[1])},
          {"min_filter", filterModeName(sampler.min_filter)},
          {"mag_filter", filterModeName(sampler.mag_filter)}}},
    };
}

void Texture2DAssetDescriptor::deserialize(nlohmann::json &json) {
    manifest_path.clear();
    asset_root.clear();
    source_path.clear();
    if (json.value("schema_version", 0U) != texture_manifest_version) {
        throw std::runtime_error("Unsupported texture manifest schema version");
    }
    if (json.value("type", std::string{}) != "texture") {
        throw std::runtime_error("Texture manifest type must be 'texture'");
    }
    id = json.at("id").get<std::string>();
    source = json.at("source").get<std::string>();
    const auto import = json.value("import", nlohmann::json::object());
    auto parsed_color_space = parseEnum<TextureColorSpace>(
        import.value("color_space", "srgb"), {{"linear", TextureColorSpace::Linear}, {"srgb", TextureColorSpace::SRGB}},
        "import.color_space");
    auto parsed_streaming = parseEnum<TextureStreaming>(json.value("streaming", "auto"),
                                                        {{"resident", TextureStreaming::Resident},
                                                         {"virtual", TextureStreaming::Virtual},
                                                         {"auto", TextureStreaming::Auto}},
                                                        "streaming");
    const auto sampler_json = json.value("sampler", nlohmann::json::object());
    auto parsed_wrap_s =
        parseEnum<render::TextureWrapMode>(sampler_json.value("wrap_s", "repeat"),
                                           {{"repeat", render::TextureWrapMode::Repeat},
                                            {"clamp_to_edge", render::TextureWrapMode::ClampToEdge},
                                            {"mirrored_repeat", render::TextureWrapMode::MirroredRepeat}},
                                           "sampler.wrap_s");
    auto parsed_wrap_t =
        parseEnum<render::TextureWrapMode>(sampler_json.value("wrap_t", "repeat"),
                                           {{"repeat", render::TextureWrapMode::Repeat},
                                            {"clamp_to_edge", render::TextureWrapMode::ClampToEdge},
                                            {"mirrored_repeat", render::TextureWrapMode::MirroredRepeat}},
                                           "sampler.wrap_t");
    auto parsed_min_filter = parseEnum<render::TextureFilterMode>(
        sampler_json.value("min_filter", "linear_mipmap_linear"),
        {{"nearest", render::TextureFilterMode::Nearest},
         {"linear", render::TextureFilterMode::Linear},
         {"nearest_mipmap_nearest", render::TextureFilterMode::NearestMipmapNearest},
         {"linear_mipmap_linear", render::TextureFilterMode::LinearMipmapLinear},
         {"linear_mipmap_nearest", render::TextureFilterMode::LinearMipmapNearest},
         {"nearest_mipmap_linear", render::TextureFilterMode::NearestMipmapLinear}},
        "sampler.min_filter");
    auto parsed_mag_filter = parseEnum<render::TextureFilterMode>(
        sampler_json.value("mag_filter", "linear"),
        {{"nearest", render::TextureFilterMode::Nearest}, {"linear", render::TextureFilterMode::Linear}},
        "sampler.mag_filter");
    if (!parsed_color_space) {
        throw std::runtime_error(parsed_color_space.unwrap_err());
    }
    if (!parsed_streaming) {
        throw std::runtime_error(parsed_streaming.unwrap_err());
    }
    if (!parsed_wrap_s) {
        throw std::runtime_error(parsed_wrap_s.unwrap_err());
    }
    if (!parsed_wrap_t) {
        throw std::runtime_error(parsed_wrap_t.unwrap_err());
    }
    if (!parsed_min_filter) {
        throw std::runtime_error(parsed_min_filter.unwrap_err());
    }
    if (!parsed_mag_filter) {
        throw std::runtime_error(parsed_mag_filter.unwrap_err());
    }
    color_space = std::move(parsed_color_space).unwrap();
    flip_y = import.value("flip_y", false);
    generate_mips = import.value("generate_mips", true);
    streaming = std::move(parsed_streaming).unwrap();
    sampler.wrap[0] = std::move(parsed_wrap_s).unwrap();
    sampler.wrap[1] = std::move(parsed_wrap_t).unwrap();
    sampler.min_filter = std::move(parsed_min_filter).unwrap();
    sampler.mag_filter = std::move(parsed_mag_filter).unwrap();
}

Texture2DDescriptorResult parseTexture2DManifest(const std::filesystem::path &manifest_path,
                                                 const std::filesystem::path &asset_root) {
    try {
        const auto canonical_manifest = canonicalPath(manifest_path);
        const auto canonical_root = canonicalPath(asset_root);
        if (!isWithin(canonical_manifest, canonical_root)) {
            return Err("Texture manifest is outside asset root: " + canonical_manifest.string());
        }

        std::ifstream input(canonical_manifest);
        if (!input) {
            return Err("Cannot open texture manifest: " + canonical_manifest.string());
        }
        nlohmann::json json;
        input >> json;

        Texture2DAssetDescriptor descriptor;
        descriptor.deserialize(json);
        if (descriptor.id.empty() || descriptor.id.front() == '/' || descriptor.id.find('\\') != std::string::npos ||
            descriptor.id.find("..") != std::string::npos) {
            return Err("Texture asset id must be a non-empty normalized logical path");
        }

        if (descriptor.source.empty() || descriptor.source.is_absolute()) {
            return Err("Texture source must be relative to its manifest");
        }
        descriptor.manifest_path = canonical_manifest;
        descriptor.asset_root = canonical_root;
        descriptor.source_path = canonicalPath(canonical_manifest.parent_path() / descriptor.source);
        if (!isWithin(descriptor.source_path, canonical_root)) {
            return Err("Texture source escapes asset root: " + descriptor.source.string());
        }
        if (!std::filesystem::is_regular_file(descriptor.source_path)) {
            return Err("Texture source does not exist: " + descriptor.source_path.string());
        }
        if (!descriptor.generate_mips && filterRequiresMipmaps(descriptor.sampler.min_filter)) {
            return Err("Mipmap minification filter requires import.generate_mips=true");
        }
        return Ok(std::move(descriptor));
    } catch (const std::exception &error) {
        return Err("Invalid texture manifest '" + manifest_path.string() + "': " + error.what());
    }
}

std::uint64_t texture2DContentHash(const Texture2DAssetDescriptor &descriptor) {
    std::uint64_t hash = fnv_offset;
    hashValue(hash, texture_compiler_version);
    hashValue(hash, static_cast<std::uint32_t>(descriptor.color_space));
    hashValue(hash, static_cast<std::uint8_t>(descriptor.flip_y));
    hashValue(hash, static_cast<std::uint8_t>(descriptor.generate_mips));
    hashValue(hash, static_cast<std::uint32_t>(descriptor.sampler.wrap[0]));
    hashValue(hash, static_cast<std::uint32_t>(descriptor.sampler.wrap[1]));
    hashValue(hash, static_cast<std::uint32_t>(descriptor.sampler.min_filter));
    hashValue(hash, static_cast<std::uint32_t>(descriptor.sampler.mag_filter));

    std::ifstream source(descriptor.source_path, std::ios::binary);
    std::array<char, 64 * 1024> buffer{};
    while (source) {
        source.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        hashBytes(hash, buffer.data(), static_cast<std::size_t>(source.gcount()));
    }
    hashString(hash, descriptor.source_path.extension().string());
    return hash;
}

std::string texture2DHashString(std::uint64_t hash) {
    std::ostringstream stream;
    stream << std::hex << std::setfill('0') << std::setw(16) << hash;
    return stream.str();
}

std::filesystem::path texture2DCachePath(const std::filesystem::path &asset_root, std::uint64_t hash) {
    return asset_root / ".vernon" / "cache" / "textures" / (texture2DHashString(hash) + ".vtex");
}

Texture2DAssetResult Texture2DCompiler::compile(const Texture2DAssetDescriptor &descriptor) const {
    ++decode_invocations;
    cv::Mat source = cv::imread(descriptor.source_path.string(), cv::IMREAD_UNCHANGED);
    if (source.empty()) {
        return Err("Failed to decode texture source: " + descriptor.source_path.string());
    }
    return compileImage(std::move(source), texture2DContentHash(descriptor), descriptor.sampler, descriptor.flip_y,
                        descriptor.color_space, descriptor.generate_mips);
}

Texture2DAssetResult Texture2DCompiler::compileFile(const std::filesystem::path &source,
                                                    const render::TextureSamplerDescriptor2D &sampler, bool flip_y,
                                                    TextureColorSpace color_space, bool generate_mips) const {
    Texture2DAssetDescriptor descriptor;
    descriptor.source_path = source;
    descriptor.sampler = sampler;
    descriptor.flip_y = flip_y;
    descriptor.color_space = color_space;
    descriptor.generate_mips = generate_mips;
    return compile(descriptor);
}

Texture2DAssetResult Texture2DCompiler::compileEncoded(const u8 *encoded, usize byte_count,
                                                       const render::TextureSamplerDescriptor2D &sampler, bool flip_y,
                                                       TextureColorSpace color_space, bool generate_mips) const {
    if (encoded == nullptr || byte_count == 0) {
        return Err("Texture2D encoded source is empty");
    }
    ++decode_invocations;
    std::vector<u8> bytes(encoded, encoded + byte_count);
    cv::Mat source = cv::imdecode(bytes, cv::IMREAD_UNCHANGED);
    u64 hash = fnv_offset;
    hashValue(hash, texture_compiler_version);
    hashValue(hash, static_cast<u8>(color_space));
    hashValue(hash, static_cast<u8>(flip_y));
    hashValue(hash, static_cast<u8>(generate_mips));
    for (auto wrap : sampler.wrap) {
        hashValue(hash, static_cast<u8>(wrap));
    }
    hashValue(hash, static_cast<u8>(sampler.min_filter));
    hashValue(hash, static_cast<u8>(sampler.mag_filter));
    hashBytes(hash, encoded, byte_count);
    return compileImage(std::move(source), hash, sampler, flip_y, color_space, generate_mips);
}

Result<Unit, std::string> Texture2DCompiler::writeCache(const Texture2DAssetData &data,
                                                        const std::filesystem::path &path) const {
    if (data.mips.empty()) {
        return Err("Cannot write a texture cache without mip levels");
    }
    const std::size_t channels = channelCount(data.descriptor.pixel_format);
    if (channels == 0 || data.mips.size() > std::numeric_limits<std::uint32_t>::max()) {
        return Err("Invalid texture cache format or mip count");
    }

    std::uint64_t payload_offset = cache_header_size + data.mips.size() * cache_mip_record_size;
    TextureCacheHeader header;
    header.content_hash = data.content_hash;
    header.format = static_cast<u32>(data.descriptor.format);
    header.pixel_format = static_cast<u32>(data.descriptor.pixel_format);
    header.data_type = static_cast<u32>(data.descriptor.data_type);
    header.usage = static_cast<u32>(data.descriptor.usage);
    header.wrap_s = static_cast<u32>(data.descriptor.sampler.wrap[0]);
    header.wrap_t = static_cast<u32>(data.descriptor.sampler.wrap[1]);
    header.min_filter = static_cast<u32>(data.descriptor.sampler.min_filter);
    header.mag_filter = static_cast<u32>(data.descriptor.sampler.mag_filter);
    header.generate_mipmaps = static_cast<u32>(data.descriptor.generate_mipmaps);
    header.mip_count = static_cast<u32>(data.mips.size());

    std::vector<TextureCacheMipRecord> records;
    records.reserve(data.mips.size());
    for (const auto &mip : data.mips) {
        const std::uint64_t expected_size = static_cast<std::uint64_t>(mip.width) * mip.height * channels;
        if (mip.width == 0 || mip.height == 0 || expected_size != mip.pixels.size()) {
            return Err("Texture mip payload size does not match its dimensions");
        }
        records.push_back({mip.width, mip.height, payload_offset, mip.pixels.size()});
        payload_offset += mip.pixels.size();
    }

    BinarySerializer serializer;
    serializer << header;
    for (const TextureCacheMipRecord &record : records) {
        serializer << record;
    }
    std::string bytes = serializer.str();
    const auto expected_metadata_size =
        static_cast<std::size_t>(cache_header_size + records.size() * cache_mip_record_size);
    if (bytes.size() != expected_metadata_size) {
        return Err("Texture cache serialization schema size mismatch");
    }
    for (const auto &mip : data.mips) {
        bytes.append(reinterpret_cast<const char *>(mip.pixels.data()), mip.pixels.size());
    }

    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
        return Err("Cannot create texture cache directory: " + error.message());
    }
    const auto temporary = path.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) {
            return Err("Cannot write texture cache: " + temporary);
        }
        output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        if (!output) {
            return Err("Failed while writing texture cache: " + temporary);
        }
    }
    std::filesystem::remove(path, error);
    error.clear();
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(temporary);
        return Err("Cannot publish texture cache: " + error.message());
    }
    return Ok(unit);
}

Texture2DAssetResult Texture2DCompiler::readCache(const std::filesystem::path &path,
                                                  std::uint64_t expected_hash) const {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open texture cache: " + path.string());
    }
    std::string bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    if (bytes.size() < cache_header_size) {
        return Err("Invalid texture cache magic or truncated header");
    }

    BinaryDeserializer deserializer(bytes);
    TextureCacheHeader header;
    deserializer >> header;
    if (header.magic != cache_magic) {
        return Err("Invalid texture cache magic");
    }
    if (header.version != texture_cache_version || header.header_size != cache_header_size || header.reserved != 0) {
        return Err("Unsupported texture cache version or header");
    }

    Texture2DAssetData data;
    data.content_hash = header.content_hash;
    if (expected_hash != 0 && data.content_hash != expected_hash) {
        return Err("Texture cache content hash does not match the manifest/source");
    }

    data.descriptor.format = static_cast<render::TextureFormat>(header.format);
    data.descriptor.pixel_format = static_cast<render::TexturePixelFormat>(header.pixel_format);
    data.descriptor.data_type = static_cast<render::TextureDataType>(header.data_type);
    data.descriptor.usage = static_cast<render::TextureUsage>(header.usage);
    data.descriptor.sampler.wrap[0] = static_cast<render::TextureWrapMode>(header.wrap_s);
    data.descriptor.sampler.wrap[1] = static_cast<render::TextureWrapMode>(header.wrap_t);
    data.descriptor.sampler.min_filter = static_cast<render::TextureFilterMode>(header.min_filter);
    data.descriptor.sampler.mag_filter = static_cast<render::TextureFilterMode>(header.mag_filter);
    data.descriptor.generate_mipmaps = header.generate_mipmaps != 0;
    const bool valid_format_pair = (data.descriptor.format == render::TextureFormat::R8 &&
                                    data.descriptor.pixel_format == render::TexturePixelFormat::R) ||
                                   (data.descriptor.format == render::TextureFormat::RG8 &&
                                    data.descriptor.pixel_format == render::TexturePixelFormat::RG) ||
                                   ((data.descriptor.format == render::TextureFormat::RGBA8 ||
                                     data.descriptor.format == render::TextureFormat::SRGB8Alpha8) &&
                                    data.descriptor.pixel_format == render::TexturePixelFormat::RGBA);
    if (!valid_format_pair || data.descriptor.data_type != render::TextureDataType::UInt8 ||
        data.descriptor.usage != render::TextureUsage::Sampled ||
        !render::validTextureEnum(data.descriptor.sampler.wrap[0]) ||
        !render::validTextureEnum(data.descriptor.sampler.wrap[1]) ||
        !render::validTextureEnum(data.descriptor.sampler.min_filter) ||
        !enumInRange(data.descriptor.sampler.mag_filter, render::TextureFilterMode::Nearest,
                     render::TextureFilterMode::Linear) ||
        data.descriptor.generate_mipmaps || header.mip_count == 0 || header.mip_count > 32) {
        return Err("Texture cache contains invalid enum values or mip count");
    }

    const std::uint64_t table_end =
        cache_header_size + static_cast<std::uint64_t>(header.mip_count) * cache_mip_record_size;
    if (table_end > bytes.size()) {
        return Err("Truncated texture cache mip table");
    }
    std::vector<TextureCacheMipRecord> records(header.mip_count);
    for (auto &record : records) {
        deserializer >> record;
        const std::uint64_t expected_size =
            static_cast<std::uint64_t>(record.width) * record.height * channelCount(data.descriptor.pixel_format);
        if (record.width == 0 || record.height == 0 || record.size != expected_size || record.offset < table_end ||
            record.offset > bytes.size() || record.size > bytes.size() - record.offset) {
            return Err("Texture cache contains an invalid mip range");
        }
    }
    for (std::size_t index = 1; index < records.size(); ++index) {
        if (records[index].width != std::max(1U, records[index - 1].width / 2U) ||
            records[index].height != std::max(1U, records[index - 1].height / 2U) ||
            records[index].offset < records[index - 1].offset + records[index - 1].size) {
            return Err("Texture cache mip dimensions or ranges are inconsistent");
        }
    }
    for (const auto &record : records) {
        Texture2DMipData mip;
        mip.width = record.width;
        mip.height = record.height;
        const auto begin = bytes.begin() + static_cast<std::ptrdiff_t>(record.offset);
        mip.pixels.assign(begin, begin + static_cast<std::ptrdiff_t>(record.size));
        data.mips.push_back(std::move(mip));
    }
    data.descriptor.size = {data.mips.front().width, data.mips.front().height};
    return Ok(std::move(data));
}

Texture2DAssetResult Texture2DCompiler::loadOrCompile(const Texture2DAssetDescriptor &descriptor,
                                                      bool allow_compile) const {
    const std::uint64_t hash = texture2DContentHash(descriptor);
    const auto cache_path = texture2DCachePath(descriptor.asset_root, hash);
    if (std::filesystem::is_regular_file(cache_path)) {
        auto cached = readCache(cache_path, hash);
        if (cached) {
            return cached;
        }
        if (!allow_compile) {
            return cached;
        }
    } else if (!allow_compile) {
        return Err("Texture cache is missing: " + cache_path.string());
    }

    auto compiled = compile(descriptor);
    if (!compiled) {
        return compiled;
    }
    auto write_result = writeCache(compiled.unwrap(), cache_path);
    if (!write_result) {
        return Err(std::move(write_result).unwrap_err());
    }
    return compiled;
}

std::uint64_t Texture2DCompiler::decodeInvocationCount() { return decode_invocations.load(); }

void Texture2DCompiler::resetDecodeInvocationCount() { decode_invocations.store(0); }

Texture2DAssetRegistry::Texture2DAssetRegistry(std::filesystem::path asset_root)
    : asset_root_(canonicalPath(std::move(asset_root))) {}

Result<Unit, std::string> Texture2DAssetRegistry::registerManifest(const std::filesystem::path &manifest_path) {
    auto parsed = parseTexture2DManifest(manifest_path, asset_root_);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    auto descriptor = std::move(parsed).unwrap();
    const std::string manifest_key = descriptor.manifest_path.generic_string();
    if (descriptors_.find(descriptor.id) != descriptors_.end()) {
        return Err("Duplicate texture asset id: " + descriptor.id);
    }
    if (manifest_to_id_.find(manifest_key) != manifest_to_id_.end()) {
        return Err("Texture manifest is already registered: " + manifest_key);
    }
    manifest_to_id_[manifest_key] = descriptor.id;
    descriptors_[descriptor.id] = std::move(descriptor);
#ifndef NDEBUG
    auto validation = validate();
    if (!validation) {
        return validation;
    }
#endif
    return Ok(unit);
}

Result<std::size_t, std::string> Texture2DAssetRegistry::scan() {
    if (!std::filesystem::is_directory(asset_root_)) {
        return Err("Asset root does not exist: " + asset_root_.string());
    }
    std::size_t count = 0;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(asset_root_)) {
        if (entry.is_regular_file() && hasTextureManifestSuffix(entry.path())) {
            auto result = registerManifest(entry.path());
            if (!result) {
                return Err(std::move(result).unwrap_err());
            }
            ++count;
        }
    }
    return Ok(count);
}

Result<Unit, std::string> Texture2DAssetRegistry::validate() const {
    if (descriptors_.size() != manifest_to_id_.size()) {
        return Err("Texture registry indices have different sizes");
    }
    for (const auto &[id, descriptor] : descriptors_) {
        if (id != descriptor.id || !isWithin(descriptor.manifest_path, asset_root_) ||
            !isWithin(descriptor.source_path, asset_root_)) {
            return Err("Texture registry descriptor invariant failed for: " + id);
        }
        const auto iter = manifest_to_id_.find(descriptor.manifest_path.generic_string());
        if (iter == manifest_to_id_.end() || iter->second != id) {
            return Err("Texture registry reverse index invariant failed for: " + id);
        }
    }
    return Ok(unit);
}

const Texture2DAssetDescriptor *Texture2DAssetRegistry::find(const std::string &id) const {
    const auto iter = descriptors_.find(id);
    return iter == descriptors_.end() ? nullptr : &iter->second;
}

} // namespace vernon::render
