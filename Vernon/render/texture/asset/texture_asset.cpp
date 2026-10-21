#include "texture_asset.h"

#include "render/texture/asset/texture_artifact.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>

namespace vernon::render {
namespace {

constexpr u64 fnv_offset = 14695981039346656037ULL;
constexpr u64 fnv_prime = 1099511628211ULL;
// Bump whenever compiled texels change for unchanged manifests and sources.
constexpr u32 texture_compiler_version = 6;
constexpr std::array<const char *, texture_cube_face_count> cube_face_names = {
    "positive_x", "negative_x", "positive_y", "negative_y", "positive_z", "negative_z",
};

template <typename Enum> struct NamedValue {
    std::string_view name;
    Enum value;
};

constexpr std::array<NamedValue<TextureDimension>, 5> dimension_names = {{
    {"2d", TextureDimension::Texture2D},
    {"2d_array", TextureDimension::Texture2DArray},
    {"cube", TextureDimension::Cube},
    {"cube_array", TextureDimension::CubeArray},
    {"3d", TextureDimension::Texture3D},
}};

constexpr std::array<NamedValue<TextureContent>, 5> content_names = {{
    {"color", TextureContent::Color},
    {"linear", TextureContent::Linear},
    {"normal", TextureContent::Normal},
    {"data", TextureContent::Data},
    {"hdr", TextureContent::HDR},
}};

constexpr std::array<NamedValue<TextureStreaming>, 3> streaming_names = {{
    {"resident", TextureStreaming::Resident},
    {"virtual", TextureStreaming::Virtual},
    {"auto", TextureStreaming::Auto},
}};

constexpr std::array<NamedValue<TextureFormat>, 9> format_names = {{
    {"r8", TextureFormat::R8UNorm},
    {"rg8", TextureFormat::RG8UNorm},
    {"rgba8", TextureFormat::RGBA8UNorm},
    {"rgba8_srgb", TextureFormat::RGBA8SRGB},
    {"r16f", TextureFormat::R16Float},
    {"rgba16f", TextureFormat::RGBA16Float},
    {"r32f", TextureFormat::R32Float},
    {"rg32f", TextureFormat::RG32Float},
    {"rgba32f", TextureFormat::RGBA32Float},
}};

constexpr std::array<NamedValue<SamplerAddressMode>, 3> address_names = {{
    {"repeat", SamplerAddressMode::Repeat},
    {"clamp_to_edge", SamplerAddressMode::ClampToEdge},
    {"mirrored_repeat", SamplerAddressMode::MirroredRepeat},
}};

constexpr std::array<NamedValue<SamplerFilter>, 2> filter_names = {{
    {"nearest", SamplerFilter::Nearest},
    {"linear", SamplerFilter::Linear},
}};

constexpr std::array<NamedValue<SamplerMipmapMode>, 2> mipmap_names = {{
    {"nearest", SamplerMipmapMode::Nearest},
    {"linear", SamplerMipmapMode::Linear},
}};

template <typename Enum, usize Size>
Result<Enum, std::string> parseNamed(const std::array<NamedValue<Enum>, Size> &names, std::string_view value,
                                     std::string_view field) {
    for (const auto &entry : names) {
        if (entry.name == value) {
            return Ok(entry.value);
        }
    }
    return Err("Invalid texture field '" + std::string(field) + "': " + std::string(value));
}

template <typename Enum, usize Size>
std::string_view nameOf(const std::array<NamedValue<Enum>, Size> &names, Enum value) {
    for (const auto &entry : names) {
        if (entry.value == value) {
            return entry.name;
        }
    }
    return "invalid";
}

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

void hashBytes(u64 &hash, const void *data, usize size) {
    const auto *bytes = static_cast<const u8 *>(data);
    for (usize index = 0; index < size; ++index) {
        hash ^= bytes[index];
        hash *= fnv_prime;
    }
}

template <typename T> void hashValue(u64 &hash, T value) { hashBytes(hash, &value, sizeof(value)); }

std::string lowerExtension(const std::filesystem::path &path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return extension;
}

void hashFile(u64 &hash, const std::filesystem::path &path) {
    std::ifstream source(path, std::ios::binary);
    std::array<char, 64 * 1024> buffer{};
    while (source) {
        source.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        hashBytes(hash, buffer.data(), static_cast<usize>(source.gcount()));
    }
    const std::string extension = path.extension().string();
    hashValue(hash, static_cast<u64>(extension.size()));
    hashBytes(hash, extension.data(), extension.size());
}

class ManifestReader {
public:
    ManifestReader(const nlohmann::json &json, std::filesystem::path manifest_directory,
                   std::filesystem::path asset_root)
        : json_(json), directory_(std::move(manifest_directory)), root_(std::move(asset_root)) {}

    Result<std::filesystem::path, std::string> source(const nlohmann::json &value, std::string_view field,
                                                      bool lut_allowed = false) const {
        if (!value.is_string()) {
            return Err("Texture field '" + std::string(field) + "' must be a relative path string");
        }
        const std::filesystem::path relative = value.get<std::string>();
        if (relative.empty() || relative.is_absolute()) {
            return Err("Texture field '" + std::string(field) + "' must be relative to its manifest");
        }
        if (!textureImageSource(relative) && !(lut_allowed && textureLutSource(relative))) {
            return Err("Unsupported texture source '" + relative.generic_string() +
                       "': images are .png, .jpg, .jpeg, .bmp, or .hdr, and a .cube LUT is only a 3d 'source'");
        }
        const auto resolved = canonicalPath(directory_ / relative);
        if (!isWithin(resolved, root_)) {
            return Err("Texture source escapes the asset root: " + relative.generic_string());
        }
        if (!std::filesystem::is_regular_file(resolved)) {
            return Err("Texture source does not exist: " + resolved.string());
        }
        return Ok(resolved);
    }

    Result<std::vector<std::filesystem::path>, std::string> sourceList(std::string_view field) const {
        const auto found = json_.find(std::string(field));
        if (found == json_.end() || !found->is_array() || found->empty()) {
            return Err("Texture field '" + std::string(field) + "' must be a non-empty array of paths");
        }
        std::vector<std::filesystem::path> paths;
        for (const auto &entry : *found) {
            auto path = source(entry, field);
            if (!path) {
                return Err(std::move(path).unwrap_err());
            }
            paths.push_back(std::move(path).unwrap());
        }
        return Ok(std::move(paths));
    }

    Result<TextureCubeSource, std::string> cube(const nlohmann::json &json, bool equirect_allowed) const {
        TextureCubeSource cube;
        const bool has_faces = json.contains("faces");
        const bool has_source = json.contains("source");
        if (has_faces == has_source) {
            return Err("A cube needs exactly one of 'faces' or an equirectangular 'source'");
        }
        if (has_source) {
            if (!equirect_allowed) {
                return Err("An equirectangular cube 'source' requires the face 'size'");
            }
            auto path = source(json.at("source"), "source");
            if (!path) {
                return Err(std::move(path).unwrap_err());
            }
            cube.equirect = std::move(path).unwrap();
            return Ok(std::move(cube));
        }
        const auto &faces = json.at("faces");
        if (!faces.is_object() || faces.size() != texture_cube_face_count) {
            return Err("Cube 'faces' must name exactly positive_x, negative_x, positive_y, negative_y, positive_z, "
                       "and negative_z");
        }
        for (const char *name : cube_face_names) {
            if (!faces.contains(name)) {
                return Err(std::string("Cube 'faces' is missing ") + name);
            }
            auto path = source(faces.at(name), name);
            if (!path) {
                return Err(std::move(path).unwrap_err());
            }
            cube.faces.push_back(std::move(path).unwrap());
        }
        return Ok(std::move(cube));
    }

private:
    const nlohmann::json &json_;
    std::filesystem::path directory_;
    std::filesystem::path root_;
};

Result<Unit, std::string> readSources(const nlohmann::json &json, const ManifestReader &reader,
                                      TextureAssetDescriptor &descriptor) {
    const std::initializer_list<std::string_view> common = {
        "schema_version", "type", "id", "dimension", "usage", "format", "flip_y", "mips", "sampler", "streaming"};
    auto allow = [&](std::initializer_list<std::string_view> extra) {
        std::vector<std::string_view> keys(common);
        keys.insert(keys.end(), extra.begin(), extra.end());
        const std::set<std::string_view> allowed(keys.begin(), keys.end());
        for (const auto &[key, value] : json.items()) {
            (void)value;
            if (allowed.count(key) == 0) {
                return Result<Unit, std::string>(Err("Unknown field '" + key + "' for a " +
                                                     std::string(textureDimensionName(descriptor.dimension)) +
                                                     " texture"));
            }
        }
        return Result<Unit, std::string>(Ok(unit));
    };
    auto assign_images =
        [&](Result<std::vector<std::filesystem::path>, std::string> images) -> Result<Unit, std::string> {
        if (!images) {
            return Err(std::move(images).unwrap_err());
        }
        descriptor.images = std::move(images).unwrap();
        return Ok(unit);
    };
    auto cube_size = [&]() -> Result<Unit, std::string> {
        if (json.contains("size")) {
            descriptor.cube_size = json.at("size").get<u32>();
            if (descriptor.cube_size == 0 || descriptor.cube_size > texture_asset_maximum_extent) {
                return Err("Cube face 'size' must be in [1, " + std::to_string(texture_asset_maximum_extent) + "]");
            }
        }
        return Ok(unit);
    };

    switch (descriptor.dimension) {
    case TextureDimension::Texture2D: {
        auto allowed = allow({"source"});
        if (!allowed) {
            return allowed;
        }
        auto image = reader.source(json.value("source", nlohmann::json{}), "source");
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        descriptor.images.push_back(std::move(image).unwrap());
        return Ok(unit);
    }
    case TextureDimension::Texture2DArray: {
        auto allowed = allow({"layers"});
        return allowed ? assign_images(reader.sourceList("layers")) : allowed;
    }
    case TextureDimension::Texture3D: {
        auto allowed = allow({"slices", "source", "tiles"});
        if (!allowed) {
            return allowed;
        }
        if (json.contains("slices") == json.contains("source")) {
            return Err("A 3d texture needs exactly one of 'slices' or a tiled or .cube LUT 'source'");
        }
        if (json.contains("slices")) {
            if (json.contains("tiles")) {
                return Err("'tiles' applies only to a 3d atlas 'source'");
            }
            return assign_images(reader.sourceList("slices"));
        }
        auto image = reader.source(json.at("source"), "source", true);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        const bool lut = textureLutSource(image.unwrap());
        if (lut == json.contains("tiles")) {
            return Err("A 3d 'source' is either a .cube LUT or an atlas with 'tiles': [columns, rows]");
        }
        if (!lut) {
            descriptor.tiles = json.at("tiles").get<std::array<u32, 2>>();
            if (descriptor.tiles[0] == 0 || descriptor.tiles[1] == 0) {
                return Err("3d 'tiles' columns and rows must be positive");
            }
        }
        descriptor.images.push_back(std::move(image).unwrap());
        return Ok(unit);
    }
    case TextureDimension::Cube: {
        auto allowed = allow({"faces", "source", "size"});
        if (!allowed) {
            return allowed;
        }
        auto size = cube_size();
        if (!size) {
            return size;
        }
        nlohmann::json cube_json = nlohmann::json::object();
        for (const char *key : {"faces", "source"}) {
            if (json.contains(key)) {
                cube_json[key] = json.at(key);
            }
        }
        auto cube = reader.cube(cube_json, descriptor.cube_size != 0);
        if (!cube) {
            return Err(std::move(cube).unwrap_err());
        }
        descriptor.cubes.push_back(std::move(cube).unwrap());
        break;
    }
    case TextureDimension::CubeArray: {
        auto allowed = allow({"cubes", "size"});
        if (!allowed) {
            return allowed;
        }
        auto size = cube_size();
        if (!size) {
            return size;
        }
        const auto cubes = json.value("cubes", nlohmann::json{});
        if (!cubes.is_array() || cubes.empty()) {
            return Err("A cube_array texture needs a non-empty 'cubes' array");
        }
        for (const auto &entry : cubes) {
            if (!entry.is_object() || entry.size() != 1) {
                return Err("Each 'cubes' entry is an object with exactly one of 'faces' or 'source'");
            }
            auto cube = reader.cube(entry, descriptor.cube_size != 0);
            if (!cube) {
                return Err(std::move(cube).unwrap_err());
            }
            descriptor.cubes.push_back(std::move(cube).unwrap());
        }
        if (!validCubeCount(static_cast<u32>(descriptor.cubes.size()))) {
            return Err("A cube_array texture has too many cubes");
        }
        break;
    }
    case TextureDimension::Count:
        return Err("Invalid texture dimension");
    }
    const bool any_equirect = std::any_of(descriptor.cubes.begin(), descriptor.cubes.end(),
                                          [](const TextureCubeSource &cube) { return !cube.equirect.empty(); });
    if (descriptor.cube_size != 0 && !any_equirect) {
        return Err("Cube 'size' applies only to equirectangular sources");
    }
    return Ok(unit);
}

Result<TextureAssetDescriptor, std::string> readManifest(const nlohmann::json &json,
                                                         const std::filesystem::path &manifest_path,
                                                         const std::filesystem::path &asset_root) {
    if (!json.is_object() || json.value("schema_version", 0U) != texture_manifest_version ||
        json.value("type", std::string{}) != "texture") {
        return Err("Texture manifest requires schema_version " + std::to_string(texture_manifest_version) +
                   " and type 'texture'");
    }
    TextureAssetDescriptor descriptor;
    descriptor.manifest_path = manifest_path;
    descriptor.asset_root = asset_root;
    descriptor.id = json.at("id").get<std::string>();
    if (!validTextureAssetId(descriptor.id)) {
        return Err("Texture asset id must be a non-empty normalized logical path: " + descriptor.id);
    }
    auto dimension = parseTextureDimension(json.value("dimension", "2d"));
    auto content = parseNamed(content_names, json.value("usage", "color"), "usage");
    auto streaming = parseTextureStreaming(json.value("streaming", "auto"));
    if (!dimension) {
        return Err(std::move(dimension).unwrap_err());
    }
    if (!content) {
        return Err(std::move(content).unwrap_err());
    }
    if (!streaming) {
        return Err(std::move(streaming).unwrap_err());
    }
    descriptor.dimension = dimension.unwrap();
    descriptor.content = content.unwrap();
    descriptor.streaming = streaming.unwrap();
    if (descriptor.streaming == TextureStreaming::Virtual && descriptor.dimension != TextureDimension::Texture2D) {
        return Err("Only 2d textures support virtual streaming");
    }
    if (json.contains("format")) {
        auto format = parseTextureAssetFormat(json.at("format").get<std::string>());
        if (!format) {
            return Err(std::move(format).unwrap_err());
        }
        descriptor.format = format.unwrap();
    }
    descriptor.flip_y = json.value("flip_y", false);
    const auto mips = json.value("mips", nlohmann::json::object());
    for (const auto &[key, value] : mips.items()) {
        (void)value;
        if (key != "generate" && key != "min_size") {
            return Err("Unknown texture mips field '" + key + "'");
        }
    }
    descriptor.generate_mips = mips.value("generate", true);
    descriptor.min_mip_size = mips.value("min_size", 1U);
    if (descriptor.min_mip_size == 0) {
        return Err("Texture mips.min_size must be positive");
    }
    auto sampler = parseTextureSampler(json.value("sampler", nlohmann::json::object()),
                                       cubeTextureDimension(descriptor.dimension) ? SamplerAddressMode::ClampToEdge
                                                                                  : SamplerAddressMode::Repeat);
    if (!sampler) {
        return Err(std::move(sampler).unwrap_err());
    }
    descriptor.sampler = sampler.unwrap();

    const ManifestReader reader(json, manifest_path.parent_path(), asset_root);
    auto sources = readSources(json, reader, descriptor);
    if (!sources) {
        return Err(std::move(sources).unwrap_err());
    }
    return Ok(std::move(descriptor));
}

} // namespace

Result<TextureAssetDescriptor, std::string> parseTextureManifest(const std::filesystem::path &manifest_path,
                                                                 const std::filesystem::path &asset_root) {
    try {
        const auto canonical_manifest = canonicalPath(manifest_path);
        const auto canonical_root = canonicalPath(asset_root);
        if (!isWithin(canonical_manifest, canonical_root)) {
            return Err("Texture manifest is outside the asset root: " + canonical_manifest.string());
        }
        std::ifstream input(canonical_manifest);
        if (!input) {
            return Err("Cannot open texture manifest: " + canonical_manifest.string());
        }
        nlohmann::json json;
        input >> json;
        auto descriptor = readManifest(json, canonical_manifest, canonical_root);
        if (!descriptor) {
            return Err("Invalid texture manifest '" + canonical_manifest.string() + "': " + descriptor.unwrap_err());
        }
        return descriptor;
    } catch (const std::exception &error) {
        return Err("Invalid texture manifest '" + manifest_path.string() + "': " + error.what());
    }
}

u64 textureContentHash(const TextureAssetDescriptor &descriptor) {
    u64 hash = fnv_offset;
    hashValue(hash, texture_compiler_version);
    hashValue(hash, static_cast<u8>(descriptor.dimension));
    hashValue(hash, static_cast<u8>(descriptor.content));
    hashValue(hash, static_cast<u8>(descriptor.format ? static_cast<u8>(*descriptor.format) + 1U : 0U));
    hashValue(hash, static_cast<u8>(descriptor.flip_y));
    hashValue(hash, static_cast<u8>(descriptor.generate_mips));
    hashValue(hash, descriptor.min_mip_size);
    hashValue(hash, descriptor.tiles[0]);
    hashValue(hash, descriptor.tiles[1]);
    hashValue(hash, descriptor.cube_size);
    hashValue(hash, static_cast<u64>(descriptor.images.size()));
    for (const auto &image : descriptor.images) {
        hashFile(hash, image);
    }
    hashValue(hash, static_cast<u64>(descriptor.cubes.size()));
    for (const auto &cube : descriptor.cubes) {
        hashValue(hash, static_cast<u8>(cube.equirect.empty()));
        if (!cube.equirect.empty()) {
            hashFile(hash, cube.equirect);
        }
        for (const auto &face : cube.faces) {
            hashFile(hash, face);
        }
    }
    return hash;
}

u64 textureImportHash(const u8 *encoded, usize byte_count, const TextureImportOptions &options) {
    u64 hash = fnv_offset;
    hashValue(hash, texture_compiler_version);
    hashValue(hash, static_cast<u8>(options.content));
    hashValue(hash, static_cast<u8>(options.flip_y));
    hashValue(hash, static_cast<u8>(options.generate_mips));
    hashBytes(hash, encoded, byte_count);
    return hash;
}

std::string textureHashString(u64 hash) {
    std::ostringstream stream;
    stream << std::hex << std::setfill('0') << std::setw(16) << hash;
    return stream.str();
}

Result<u64, std::string> parseTextureHash(std::string_view text) {
    u64 value = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value, 16);
    if (text.size() != 16 || error != std::errc{} || end != text.data() + text.size() || value == 0) {
        return Err("Texture content_hash must be 16 hex digits: " + std::string(text));
    }
    return Ok(value);
}

bool textureImageSource(const std::filesystem::path &path) {
    const std::string extension = lowerExtension(path);
    return extension == ".png" || extension == ".jpg" || extension == ".jpeg" || extension == ".bmp" ||
           extension == ".hdr";
}

bool textureLutSource(const std::filesystem::path &path) { return lowerExtension(path) == ".cube"; }

bool validTextureAssetId(std::string_view id) {
    if (id.empty() || id.find('\\') != std::string_view::npos) {
        return false;
    }
    for (usize begin = 0; begin <= id.size();) {
        const usize end = std::min(id.find('/', begin), id.size());
        const std::string_view segment = id.substr(begin, end - begin);
        if (segment.empty() || segment == "." || segment == "..") {
            return false;
        }
        begin = end + 1;
    }
    return true;
}

std::string_view textureDimensionName(TextureDimension dimension) { return nameOf(dimension_names, dimension); }

Result<TextureDimension, std::string> parseTextureDimension(std::string_view name) {
    return parseNamed(dimension_names, name, "dimension");
}

std::string_view textureStreamingName(TextureStreaming streaming) { return nameOf(streaming_names, streaming); }

Result<TextureStreaming, std::string> parseTextureStreaming(std::string_view name) {
    return parseNamed(streaming_names, name, "streaming");
}

std::string_view textureAssetFormatName(TextureFormat format) { return nameOf(format_names, format); }

Result<TextureFormat, std::string> parseTextureAssetFormat(std::string_view name) {
    return parseNamed(format_names, name, "format");
}

Result<SamplerDescriptor3D, std::string> parseTextureSampler(const nlohmann::json &json,
                                                             SamplerAddressMode fallback_address) {
    if (!json.is_object()) {
        return Err("Texture 'sampler' must be an object");
    }
    constexpr std::array<const char *, 3> address_keys = {"address_u", "address_v", "address_w"};
    for (const auto &[key, value] : json.items()) {
        (void)value;
        const bool known = std::find(address_keys.begin(), address_keys.end(), key) != address_keys.end() ||
                           key == "min_filter" || key == "mag_filter" || key == "mipmap_mode" ||
                           key == "max_anisotropy";
        if (!known) {
            return Err("Unknown texture sampler field '" + key + "'");
        }
    }
    SamplerDescriptor3D sampler;
    const std::string fallback(nameOf(address_names, fallback_address));
    for (usize axis = 0; axis < address_keys.size(); ++axis) {
        auto mode = parseNamed(address_names, json.value(address_keys[axis], fallback), address_keys[axis]);
        if (!mode) {
            return Err(std::move(mode).unwrap_err());
        }
        sampler.address_modes[axis] = mode.unwrap();
    }
    auto min_filter = parseNamed(filter_names, json.value("min_filter", "linear"), "sampler.min_filter");
    auto mag_filter = parseNamed(filter_names, json.value("mag_filter", "linear"), "sampler.mag_filter");
    auto mipmap_mode = parseNamed(mipmap_names, json.value("mipmap_mode", "linear"), "sampler.mipmap_mode");
    if (!min_filter) {
        return Err(std::move(min_filter).unwrap_err());
    }
    if (!mag_filter) {
        return Err(std::move(mag_filter).unwrap_err());
    }
    if (!mipmap_mode) {
        return Err(std::move(mipmap_mode).unwrap_err());
    }
    sampler.min_filter = min_filter.unwrap();
    sampler.mag_filter = mag_filter.unwrap();
    sampler.mipmap_mode = mipmap_mode.unwrap();
    sampler.max_anisotropy = json.value("max_anisotropy", 1.0F);
    if (!validSamplerDescriptor(sampler)) {
        return Err("Texture sampler max_anisotropy must be in [1, 16]");
    }
    return Ok(sampler);
}

nlohmann::json textureSamplerJson(const SamplerDescriptor3D &sampler) {
    return {
        {"address_u", std::string(nameOf(address_names, sampler.address_modes[0]))},
        {"address_v", std::string(nameOf(address_names, sampler.address_modes[1]))},
        {"address_w", std::string(nameOf(address_names, sampler.address_modes[2]))},
        {"min_filter", std::string(nameOf(filter_names, sampler.min_filter))},
        {"mag_filter", std::string(nameOf(filter_names, sampler.mag_filter))},
        {"mipmap_mode", std::string(nameOf(mipmap_names, sampler.mipmap_mode))},
        {"max_anisotropy", sampler.max_anisotropy},
    };
}

} // namespace vernon::render
