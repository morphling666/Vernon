#include "cubemap_asset.h"

#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace vernon::render {
namespace {

constexpr u32 cache_magic = 0x42554356; // "VCUB"
constexpr u64 fnv_offset = 14695981039346656037ULL;
constexpr u64 fnv_prime = 1099511628211ULL;
constexpr std::array<const char *, cubemap_face_count> face_names = {
    "positive_x", "negative_x", "positive_y", "negative_y", "positive_z", "negative_z",
};

std::filesystem::path canonicalPath(const std::filesystem::path &path) {
    std::error_code error;
    auto result = std::filesystem::weakly_canonical(path, error);
    return error ? path.lexically_normal() : result;
}

bool isWithin(const std::filesystem::path &path, const std::filesystem::path &root) {
    const auto relative = canonicalPath(path).lexically_relative(canonicalPath(root));
    return relative.empty() ? canonicalPath(path) == canonicalPath(root)
                            : !relative.is_absolute() && *relative.begin() != "..";
}

bool hasManifestSuffix(const std::filesystem::path &path) {
    constexpr std::string_view suffix = ".cubemap.json";
    const std::string name = path.filename().string();
    return name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

void hashBytes(u64 &hash, const void *data, usize size) {
    const auto *bytes = static_cast<const u8 *>(data);
    for (usize index = 0; index < size; ++index) {
        hash ^= bytes[index];
        hash *= fnv_prime;
    }
}

template <typename T> void hashValue(u64 &hash, T value) { hashBytes(hash, &value, sizeof(value)); }

template <typename T> bool writeValue(std::ostream &output, const T &value) {
    output.write(reinterpret_cast<const char *>(&value), sizeof(value));
    return output.good();
}

template <typename T> bool readValue(std::istream &input, T &value) {
    input.read(reinterpret_cast<char *>(&value), sizeof(value));
    return input.good();
}

Result<render::TextureWrapMode, std::string> parseWrap(const std::string &value) {
    if (value == "repeat") {
        return Ok(render::TextureWrapMode::Repeat);
    }
    if (value == "clamp_to_edge") {
        return Ok(render::TextureWrapMode::ClampToEdge);
    }
    if (value == "mirrored_repeat") {
        return Ok(render::TextureWrapMode::MirroredRepeat);
    }
    return Err("Invalid CubeMap sampler wrap mode: " + value);
}

Result<render::TextureFilterMode, std::string> parseFilter(const std::string &value, bool magnification) {
    if (value == "nearest") {
        return Ok(render::TextureFilterMode::Nearest);
    }
    if (value == "linear") {
        return Ok(render::TextureFilterMode::Linear);
    }
    if (!magnification && value == "nearest_mipmap_nearest") {
        return Ok(render::TextureFilterMode::NearestMipmapNearest);
    }
    if (!magnification && value == "linear_mipmap_linear") {
        return Ok(render::TextureFilterMode::LinearMipmapLinear);
    }
    if (!magnification && value == "linear_mipmap_nearest") {
        return Ok(render::TextureFilterMode::LinearMipmapNearest);
    }
    if (!magnification && value == "nearest_mipmap_linear") {
        return Ok(render::TextureFilterMode::NearestMipmapLinear);
    }
    return Err("Invalid CubeMap sampler filter: " + value);
}

usize channelCount(render::TexturePixelFormat format) {
    return format == render::TexturePixelFormat::RGB ? 3U : format == render::TexturePixelFormat::RGBA ? 4U : 0U;
}

} // namespace

CubeMapDescriptorResult parseCubeMapManifest(const std::filesystem::path &manifest_path,
                                             const std::filesystem::path &asset_root) {
    try {
        CubeMapAssetDescriptor descriptor;
        descriptor.manifest_path = canonicalPath(manifest_path);
        descriptor.asset_root = canonicalPath(asset_root);
        descriptor.sampler.wrap.fill(render::TextureWrapMode::ClampToEdge);
        if (!isWithin(descriptor.manifest_path, descriptor.asset_root)) {
            return Err("CubeMap manifest is outside asset root: " + descriptor.manifest_path.string());
        }
        std::ifstream input(descriptor.manifest_path);
        if (!input) {
            return Err("Cannot open CubeMap manifest: " + descriptor.manifest_path.string());
        }
        nlohmann::json json;
        input >> json;
        if (json.value("schema_version", 0U) != cubemap_manifest_version ||
            json.value("type", std::string{}) != "cubemap") {
            return Err("CubeMap manifest requires schema_version 1 and type 'cubemap'");
        }
        descriptor.id = json.at("id").get<std::string>();
        if (descriptor.id.empty() || descriptor.id.front() == '/' || descriptor.id.find('\\') != std::string::npos ||
            descriptor.id.find("..") != std::string::npos) {
            return Err("CubeMap asset id must be a non-empty normalized logical path");
        }
        const auto &sources = json.at("sources");
        for (usize face = 0; face < cubemap_face_count; ++face) {
            descriptor.sources[face] = sources.at(face_names[face]).get<std::string>();
            if (descriptor.sources[face].empty() || descriptor.sources[face].is_absolute()) {
                return Err("CubeMap sources must be relative paths");
            }
            descriptor.source_paths[face] =
                canonicalPath(descriptor.manifest_path.parent_path() / descriptor.sources[face]);
            if (!isWithin(descriptor.source_paths[face], descriptor.asset_root) ||
                !std::filesystem::is_regular_file(descriptor.source_paths[face])) {
                return Err("CubeMap source is missing or escapes asset root: " + descriptor.sources[face].string());
            }
        }
        const auto import = json.value("import", nlohmann::json::object());
        const std::string color_space = import.value("color_space", "srgb");
        if (color_space != "linear" && color_space != "srgb") {
            return Err("Invalid CubeMap import.color_space: " + color_space);
        }
        descriptor.color_space = color_space == "linear" ? TextureColorSpace::Linear : TextureColorSpace::SRGB;
        descriptor.generate_mips = import.value("generate_mips", true);
        const std::string streaming = json.value("streaming", "auto");
        if (streaming == "virtual") {
            return Err("CubeMap assets do not support virtual streaming");
        }
        if (streaming != "auto" && streaming != "resident") {
            return Err("CubeMap streaming must be 'auto' or 'resident'");
        }
        descriptor.streaming = streaming == "resident" ? TextureStreaming::Resident : TextureStreaming::Auto;
        const auto sampler = json.value("sampler", nlohmann::json::object());
        for (usize axis = 0; axis < descriptor.sampler.wrap.size(); ++axis) {
            constexpr std::array<const char *, 3> names = {"wrap_s", "wrap_t", "wrap_r"};
            auto wrap = parseWrap(sampler.value(names[axis], "clamp_to_edge"));
            if (!wrap) {
                return Err(std::move(wrap).unwrap_err());
            }
            descriptor.sampler.wrap[axis] = std::move(wrap).unwrap();
        }
        auto min_filter = parseFilter(sampler.value("min_filter", "linear_mipmap_linear"), false);
        auto mag_filter = parseFilter(sampler.value("mag_filter", "linear"), true);
        if (!min_filter) {
            return Err(std::move(min_filter).unwrap_err());
        }
        if (!mag_filter) {
            return Err(std::move(mag_filter).unwrap_err());
        }
        descriptor.sampler.min_filter = std::move(min_filter).unwrap();
        descriptor.sampler.mag_filter = std::move(mag_filter).unwrap();
        return Ok(std::move(descriptor));
    } catch (const std::exception &error) {
        return Err("Invalid CubeMap manifest '" + manifest_path.string() + "': " + error.what());
    }
}

u64 cubeMapContentHash(const CubeMapAssetDescriptor &descriptor) {
    u64 hash = fnv_offset;
    hashValue(hash, cubemap_compiler_version);
    hashValue(hash, static_cast<u8>(descriptor.color_space));
    hashValue(hash, static_cast<u8>(descriptor.generate_mips));
    for (auto wrap : descriptor.sampler.wrap) {
        hashValue(hash, static_cast<u8>(wrap));
    }
    hashValue(hash, static_cast<u8>(descriptor.sampler.min_filter));
    hashValue(hash, static_cast<u8>(descriptor.sampler.mag_filter));
    std::array<char, 64 * 1024> buffer{};
    for (const auto &path : descriptor.source_paths) {
        std::ifstream source(path, std::ios::binary);
        while (source) {
            source.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
            hashBytes(hash, buffer.data(), static_cast<usize>(source.gcount()));
        }
        const std::string extension = path.extension().string();
        hashBytes(hash, extension.data(), extension.size());
    }
    return hash;
}

std::string cubeMapHashString(u64 hash) {
    std::ostringstream output;
    output << std::hex << std::setfill('0') << std::setw(16) << hash;
    return output.str();
}

std::filesystem::path cubeMapCachePath(const std::filesystem::path &asset_root, u64 hash) {
    return asset_root / ".vernon" / "cache" / "cubemaps" / (cubeMapHashString(hash) + ".vcube");
}

CubeMapAssetResult CubeMapCompiler::compile(const CubeMapAssetDescriptor &descriptor) const {
    std::array<cv::Mat, cubemap_face_count> current;
    int base_size = 0;
    int channels = 0;
    for (usize face = 0; face < cubemap_face_count; ++face) {
        cv::Mat source = cv::imread(descriptor.source_paths[face].string(), cv::IMREAD_UNCHANGED);
        if (source.empty() || source.depth() != CV_8U || (source.channels() != 3 && source.channels() != 4)) {
            return Err("CubeMap faces must be decodable 8-bit RGB/RGBA images: " +
                       descriptor.source_paths[face].string());
        }
        if (source.cols != source.rows) {
            return Err("CubeMap faces must be square: " + descriptor.source_paths[face].string());
        }
        if (face == 0) {
            base_size = source.cols;
            channels = source.channels();
        } else if (source.cols != base_size || source.channels() != channels) {
            return Err("CubeMap faces must have identical dimensions and channel counts");
        }
        cv::cvtColor(source, current[face], channels == 3 ? cv::COLOR_BGR2RGB : cv::COLOR_BGRA2RGBA);
    }

    CubeMapAssetData data;
    data.content_hash = cubeMapContentHash(descriptor);
    data.descriptor.size = {static_cast<u32>(base_size)};
    data.descriptor.format = descriptor.color_space == TextureColorSpace::SRGB
                                 ? render::TextureFormat::SRGB8Alpha8
                                 : (channels == 3 ? render::TextureFormat::RGB8 : render::TextureFormat::RGBA8);
    data.descriptor.pixel_format = channels == 3 ? render::TexturePixelFormat::RGB : render::TexturePixelFormat::RGBA;
    data.descriptor.data_type = render::TextureDataType::UInt8;
    data.descriptor.usage = render::TextureUsage::Sampled;
    data.descriptor.sampler = descriptor.sampler;
    data.descriptor.generate_mipmaps = false;

    while (true) {
        CubeMapMipData mip;
        mip.size = static_cast<u32>(current[0].cols);
        for (usize face = 0; face < cubemap_face_count; ++face) {
            const cv::Mat contiguous = current[face].isContinuous() ? current[face] : current[face].clone();
            mip.faces[face].assign(contiguous.data, contiguous.data + contiguous.total() * contiguous.elemSize());
        }
        data.mips.push_back(std::move(mip));
        if (!descriptor.generate_mips || current[0].cols == 1) {
            break;
        }
        const int next_size = std::max(1, current[0].cols / 2);
        for (auto &face : current) {
            cv::Mat next;
            cv::resize(face, next, {next_size, next_size}, 0.0, 0.0, cv::INTER_AREA);
            face = std::move(next);
        }
    }
    return Ok(std::move(data));
}

Result<Unit, std::string> CubeMapCompiler::writeCache(const CubeMapAssetData &data,
                                                      const std::filesystem::path &path) const {
    if (data.mips.empty() || channelCount(data.descriptor.pixel_format) == 0) {
        return Err("Cannot write invalid CubeMap cache data");
    }
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
        return Err("Cannot create CubeMap cache directory: " + error.message());
    }
    const auto temporary = path.string() + ".tmp";
    std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    const u32 mip_count = static_cast<u32>(data.mips.size());
    const u8 format = static_cast<u8>(data.descriptor.format);
    const u8 pixel_format = static_cast<u8>(data.descriptor.pixel_format);
    const u8 data_type = static_cast<u8>(data.descriptor.data_type);
    const u8 min_filter = static_cast<u8>(data.descriptor.sampler.min_filter);
    const u8 mag_filter = static_cast<u8>(data.descriptor.sampler.mag_filter);
    if (!output || !writeValue(output, cache_magic) || !writeValue(output, cubemap_cache_version) ||
        !writeValue(output, data.content_hash) || !writeValue(output, data.descriptor.size[0]) ||
        !writeValue(output, format) || !writeValue(output, pixel_format) || !writeValue(output, data_type) ||
        !writeValue(output, min_filter) || !writeValue(output, mag_filter) || !writeValue(output, mip_count)) {
        return Err("Failed to write CubeMap cache header");
    }
    for (auto wrap : data.descriptor.sampler.wrap) {
        const u8 value = static_cast<u8>(wrap);
        if (!writeValue(output, value)) {
            return Err("Failed to write CubeMap cache sampler");
        }
    }
    for (const auto &mip : data.mips) {
        if (!writeValue(output, mip.size)) {
            return Err("Failed to write CubeMap cache mip");
        }
        for (const auto &face : mip.faces) {
            const u64 byte_count = face.size();
            if (!writeValue(output, byte_count)) {
                return Err("Failed to write CubeMap cache face size");
            }
            output.write(reinterpret_cast<const char *>(face.data()), static_cast<std::streamsize>(face.size()));
        }
    }
    output.close();
    if (!output) {
        return Err("Failed to finish CubeMap cache");
    }
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(path, error);
        error.clear();
        std::filesystem::rename(temporary, path, error);
    }
    if (error) {
        return Err("Cannot publish CubeMap cache: " + error.message());
    }
    return Ok(unit);
}

CubeMapAssetResult CubeMapCompiler::readCache(const std::filesystem::path &path, u64 expected_hash) const {
    std::ifstream input(path, std::ios::binary);
    u32 magic = 0;
    u16 version = 0;
    CubeMapAssetData data;
    u8 format = 0;
    u8 pixel_format = 0;
    u8 data_type = 0;
    u8 min_filter = 0;
    u8 mag_filter = 0;
    u32 mip_count = 0;
    if (!input || !readValue(input, magic) || !readValue(input, version) || !readValue(input, data.content_hash) ||
        !readValue(input, data.descriptor.size[0]) || !readValue(input, format) || !readValue(input, pixel_format) ||
        !readValue(input, data_type) || !readValue(input, min_filter) || !readValue(input, mag_filter) ||
        !readValue(input, mip_count) || magic != cache_magic || version != cubemap_cache_version ||
        (expected_hash != 0 && expected_hash != data.content_hash) || mip_count == 0) {
        return Err("Invalid or stale CubeMap cache: " + path.string());
    }
    data.descriptor.format = static_cast<render::TextureFormat>(format);
    data.descriptor.pixel_format = static_cast<render::TexturePixelFormat>(pixel_format);
    data.descriptor.data_type = static_cast<render::TextureDataType>(data_type);
    data.descriptor.usage = render::TextureUsage::Sampled;
    data.descriptor.generate_mipmaps = false;
    data.descriptor.sampler.min_filter = static_cast<render::TextureFilterMode>(min_filter);
    data.descriptor.sampler.mag_filter = static_cast<render::TextureFilterMode>(mag_filter);
    for (auto &wrap : data.descriptor.sampler.wrap) {
        u8 value = 0;
        if (!readValue(input, value)) {
            return Err("Truncated CubeMap cache sampler");
        }
        wrap = static_cast<render::TextureWrapMode>(value);
    }
    if (!render::validTextureDescriptorEnums(data.descriptor)) {
        return Err("CubeMap cache contains invalid descriptor enums");
    }
    data.mips.resize(mip_count);
    const usize channels = channelCount(data.descriptor.pixel_format);
    for (auto &mip : data.mips) {
        if (!readValue(input, mip.size) || mip.size == 0) {
            return Err("Invalid CubeMap cache mip size");
        }
        const u64 expected_bytes = static_cast<u64>(mip.size) * mip.size * channels;
        for (auto &face : mip.faces) {
            u64 byte_count = 0;
            if (!readValue(input, byte_count) || byte_count != expected_bytes) {
                return Err("Invalid CubeMap cache face payload size");
            }
            face.resize(static_cast<usize>(byte_count));
            input.read(reinterpret_cast<char *>(face.data()), static_cast<std::streamsize>(byte_count));
            if (!input) {
                return Err("Truncated CubeMap cache face payload");
            }
        }
    }
    return Ok(std::move(data));
}

CubeMapAssetResult CubeMapCompiler::loadOrCompile(const CubeMapAssetDescriptor &descriptor, bool allow_compile) const {
    const u64 hash = cubeMapContentHash(descriptor);
    const auto cache_path = cubeMapCachePath(descriptor.asset_root, hash);
    if (std::filesystem::is_regular_file(cache_path)) {
        auto cached = readCache(cache_path, hash);
        if (cached) {
            return cached;
        }
    }
    if (!allow_compile) {
        return Err("CubeMap cache is missing or invalid: " + cache_path.string());
    }
    auto compiled = compile(descriptor);
    if (!compiled) {
        return compiled;
    }
    auto write = writeCache(compiled.unwrap(), cache_path);
    if (!write) {
        return Err(std::move(write).unwrap_err());
    }
    return compiled;
}

CubeMapAssetRegistry::CubeMapAssetRegistry(std::filesystem::path asset_root)
    : asset_root_(canonicalPath(std::move(asset_root))) {}

Result<Unit, std::string> CubeMapAssetRegistry::registerManifest(const std::filesystem::path &manifest_path) {
    auto parsed = parseCubeMapManifest(manifest_path, asset_root_);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    auto descriptor = std::move(parsed).unwrap();
    const std::string manifest_key = descriptor.manifest_path.generic_string();
    if (descriptors_.find(descriptor.id) != descriptors_.end() ||
        manifest_to_id_.find(manifest_key) != manifest_to_id_.end()) {
        return Err("Duplicate CubeMap asset id or manifest: " + descriptor.id);
    }
    manifest_to_id_[manifest_key] = descriptor.id;
    descriptors_[descriptor.id] = std::move(descriptor);
#ifndef NDEBUG
    return validate();
#else
    return Ok(unit);
#endif
}

Result<std::size_t, std::string> CubeMapAssetRegistry::scan() {
    if (!std::filesystem::is_directory(asset_root_)) {
        return Err("Asset root does not exist: " + asset_root_.string());
    }
    std::size_t count = 0;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(asset_root_)) {
        if (entry.is_regular_file() && hasManifestSuffix(entry.path())) {
            auto registered = registerManifest(entry.path());
            if (!registered) {
                return Err(std::move(registered).unwrap_err());
            }
            ++count;
        }
    }
    return Ok(count);
}

Result<Unit, std::string> CubeMapAssetRegistry::validate() const {
    if (descriptors_.size() != manifest_to_id_.size()) {
        return Err("CubeMap registry indices have different sizes");
    }
    for (const auto &[id, descriptor] : descriptors_) {
        if (id != descriptor.id || descriptor.source_paths.size() != cubemap_face_count) {
            return Err("CubeMap registry descriptor invariant failed");
        }
        const auto manifest = manifest_to_id_.find(descriptor.manifest_path.generic_string());
        if (manifest == manifest_to_id_.end() || manifest->second != id) {
            return Err("CubeMap registry reverse index invariant failed");
        }
    }
    return Ok(unit);
}

const CubeMapAssetDescriptor *CubeMapAssetRegistry::find(const std::string &asset_id) const {
    const auto found = descriptors_.find(asset_id);
    return found == descriptors_.end() ? nullptr : &found->second;
}

} // namespace vernon::render
