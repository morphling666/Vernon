#include "texture_cook.h"

#include "render/texture/asset/texture_artifact.h"
#include "render/texture/asset/texture_compiler.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <set>
#include <system_error>
#include <vector>

namespace vernon::render {
namespace {

constexpr u64 fnv_prime = 1099511628211ULL;
// Artifacts are content-addressed in this directory next to their cooked manifests, so manifests with equal
// content share one artifact.
constexpr const char *artifact_directory = "artifacts";

void mixHash(u64 &hash, u64 value) {
    for (usize byte = 0; byte < sizeof(value); ++byte) {
        hash ^= (value >> (byte * 8)) & 0xFFU;
        hash *= fnv_prime;
    }
}

bool endsWith(std::string_view text, std::string_view suffix) {
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

std::string manifestName(const std::filesystem::path &manifest, std::string_view suffix) {
    const std::string file = manifest.filename().string();
    return file.substr(0, file.size() - suffix.size());
}

Result<Unit, std::string> writeIfChanged(const std::filesystem::path &path, const std::string &contents) {
    {
        std::ifstream existing(path, std::ios::binary);
        if (existing &&
            std::string((std::istreambuf_iterator<char>(existing)), std::istreambuf_iterator<char>()) == contents) {
            return Ok(unit);
        }
    }
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.write(contents.data(), static_cast<std::streamsize>(contents.size()))) {
        return Err("Cannot write cooked texture manifest: " + path.string());
    }
    return Ok(unit);
}

std::string cookedManifestJson(const TextureAssetDescriptor &descriptor, const std::string &artifact_uri,
                               u64 content_hash) {
    const nlohmann::ordered_json json = {
        {"schema_version", cooked_texture_manifest_version},
        {"type", "texture"},
        {"id", descriptor.id},
        {"dimension", std::string(textureDimensionName(descriptor.dimension))},
        {"streaming", std::string(textureStreamingName(descriptor.streaming))},
        {"sampler", textureSamplerJson(descriptor.sampler)},
        {"artifacts", {{"uncompressed", {{"uri", artifact_uri}, {"content_hash", textureHashString(content_hash)}}}}},
    };
    return json.dump(2) + "\n";
}

Result<CookedTextureDescriptor, std::string> readCookedManifest(const nlohmann::json &json,
                                                                const std::filesystem::path &manifest_path) {
    if (json.value("schema_version", 0U) != cooked_texture_manifest_version || json.value("type", "") != "texture") {
        return Err("Expected a schema " + std::to_string(cooked_texture_manifest_version) + " cooked texture");
    }
    CookedTextureDescriptor descriptor;
    descriptor.manifest_path = manifest_path;
    descriptor.id = json.at("id").get<std::string>();
    if (!validTextureAssetId(descriptor.id)) {
        return Err("Invalid texture id '" + descriptor.id + "'");
    }
    auto dimension = parseTextureDimension(json.at("dimension").get<std::string>());
    if (!dimension) {
        return Err(std::move(dimension).unwrap_err());
    }
    descriptor.dimension = dimension.unwrap();
    auto streaming = parseTextureStreaming(json.at("streaming").get<std::string>());
    if (!streaming) {
        return Err(std::move(streaming).unwrap_err());
    }
    descriptor.streaming = streaming.unwrap();
    auto sampler = parseTextureSampler(json.at("sampler"), SamplerAddressMode::Repeat);
    if (!sampler) {
        return Err(std::move(sampler).unwrap_err());
    }
    descriptor.sampler = sampler.unwrap();
    const nlohmann::json &artifact = json.at("artifacts").at("uncompressed");
    const std::filesystem::path uri = artifact.at("uri").get<std::string>();
    const bool escapes = std::any_of(uri.begin(), uri.end(),
                                     [](const std::filesystem::path &part) { return part == ".." || part == "."; });
    if (uri.empty() || uri.is_absolute() || uri.has_root_name() || escapes ||
        uri.extension() != texture_artifact_extension) {
        return Err("Cooked texture artifact uri must be a relative .vtex path below its manifest");
    }
    descriptor.artifact_path = manifest_path.parent_path() / uri;
    auto hash = parseTextureHash(artifact.at("content_hash").get<std::string>());
    if (!hash) {
        return Err(std::move(hash).unwrap_err());
    }
    descriptor.content_hash = hash.unwrap();
    return Ok(std::move(descriptor));
}

Result<Unit, std::string> validDescriptor(const CookedTextureDescriptor &descriptor) {
    if (!validTextureAssetId(descriptor.id) || !validTextureEnum(descriptor.dimension) ||
        !validTextureEnum(descriptor.streaming) || !validSamplerDescriptor(descriptor.sampler) ||
        descriptor.content_hash == 0 || descriptor.artifact_path.empty()) {
        return Err("Cooked texture '" + descriptor.id + "' is malformed");
    }
    if (descriptor.streaming == TextureStreaming::Virtual && descriptor.dimension != TextureDimension::Texture2D) {
        return Err("Cooked texture '" + descriptor.id + "' streams virtually but is not 2d");
    }
    return Ok(unit);
}

struct PlannedCook {
    TextureAssetDescriptor descriptor;
    u64 content_hash{0};
    std::filesystem::path cooked_manifest;
    std::filesystem::path artifact;
};

Result<std::vector<PlannedCook>, std::string> planCooks(const std::filesystem::path &source_root,
                                                        const std::filesystem::path &output_root) {
    std::vector<std::filesystem::path> manifests;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator entry(source_root, error), end; !error && entry != end;
         entry.increment(error)) {
        if (entry->is_regular_file() && endsWith(entry->path().filename().string(), texture_manifest_suffix)) {
            manifests.push_back(entry->path());
        }
    }
    if (error) {
        return Err("Cannot scan texture sources '" + source_root.string() + "': " + error.message());
    }
    std::sort(manifests.begin(), manifests.end());

    std::vector<PlannedCook> plans;
    std::map<std::string, std::filesystem::path, std::less<>> owners;
    for (const auto &manifest : manifests) {
        auto descriptor = parseTextureManifest(manifest, source_root);
        if (!descriptor) {
            return Err(std::move(descriptor).unwrap_err());
        }
        const auto [owner, inserted] = owners.emplace(descriptor.unwrap().id, manifest);
        if (!inserted) {
            return Err("Duplicate texture id '" + owner->first + "' in " + owner->second.string() + " and " +
                       manifest.string());
        }
        const std::filesystem::path directory = output_root / manifest.lexically_relative(source_root).parent_path();
        const std::string name = manifestName(manifest, texture_manifest_suffix);
        const u64 content_hash = textureContentHash(descriptor.unwrap());
        plans.push_back({std::move(descriptor).unwrap(), content_hash,
                         (directory / (name + std::string(cooked_texture_manifest_suffix))).lexically_normal(),
                         (directory / artifact_directory /
                          (textureHashString(content_hash) + std::string(texture_artifact_extension)))
                             .lexically_normal()});
    }
    return Ok(std::move(plans));
}

} // namespace

u64 CookedTextureDescriptor::resourceHash() const { return textureResourceHash(content_hash, streaming, sampler); }

u64 textureResourceHash(u64 content_hash, TextureStreaming streaming, const SamplerDescriptor3D &sampler) {
    u64 hash = content_hash;
    mixHash(hash, static_cast<u64>(streaming));
    for (SamplerAddressMode mode : sampler.address_modes) {
        mixHash(hash, static_cast<u64>(mode));
    }
    mixHash(hash, static_cast<u64>(sampler.min_filter));
    mixHash(hash, static_cast<u64>(sampler.mag_filter));
    mixHash(hash, static_cast<u64>(sampler.mipmap_mode));
    mixHash(hash, static_cast<u64>(sampler.max_anisotropy * 256.0F));
    return hash;
}

Result<CookedTextureDescriptor, std::string> parseCookedTextureManifest(const std::filesystem::path &manifest_path) {
    try {
        std::ifstream input(manifest_path);
        if (!input) {
            return Err("Cannot open cooked texture manifest: " + manifest_path.string());
        }
        nlohmann::json json;
        input >> json;
        auto descriptor = readCookedManifest(json, manifest_path);
        if (!descriptor) {
            return Err("Invalid cooked texture manifest '" + manifest_path.string() + "': " + descriptor.unwrap_err());
        }
        return descriptor;
    } catch (const std::exception &error) {
        return Err("Invalid cooked texture manifest '" + manifest_path.string() + "': " + error.what());
    }
}

Result<TextureCookSummary, std::string> cookTextureAssets(const std::filesystem::path &source_root,
                                                          const std::filesystem::path &output_root) {
    if (!std::filesystem::is_directory(source_root)) {
        return Err("Texture source root is not a directory: " + source_root.string());
    }
    auto planned = planCooks(source_root, output_root);
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }

    TextureCookSummary summary;
    std::set<std::filesystem::path> produced;
    const TextureCompiler compiler;
    for (const PlannedCook &plan : planned.unwrap()) {
        std::error_code error;
        std::filesystem::create_directories(plan.artifact.parent_path(), error);
        if (error) {
            return Err("Cannot create " + plan.artifact.parent_path().string() + ": " + error.message());
        }
        const u64 content_hash = plan.content_hash;
        auto existing = readTextureArtifactHash(plan.artifact);
        if (existing && existing.unwrap() == content_hash) {
            ++summary.up_to_date;
        } else {
            auto compiled = compiler.compile(plan.descriptor);
            if (!compiled) {
                return Err(plan.descriptor.manifest_path.string() + ": " + compiled.unwrap_err());
            }
            auto written = writeTextureArtifact(compiled.unwrap(), plan.artifact);
            if (!written) {
                return Err(std::move(written).unwrap_err());
            }
            ++summary.compiled;
        }
        auto manifest = writeIfChanged(
            plan.cooked_manifest,
            cookedManifestJson(plan.descriptor,
                               plan.artifact.lexically_relative(plan.cooked_manifest.parent_path()).generic_string(),
                               content_hash));
        if (!manifest) {
            return Err(std::move(manifest).unwrap_err());
        }
        produced.insert(plan.cooked_manifest);
        produced.insert(plan.artifact);
    }

    if (!std::filesystem::exists(output_root)) {
        return Ok(summary);
    }
    std::vector<std::filesystem::path> stale;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator entry(output_root, error), end; !error && entry != end;
         entry.increment(error)) {
        const std::string file = entry->path().filename().string();
        const bool cooked_texture =
            endsWith(file, cooked_texture_manifest_suffix) || entry->path().extension() == texture_artifact_extension;
        if (entry->is_regular_file() && cooked_texture && produced.count(entry->path().lexically_normal()) == 0) {
            stale.push_back(entry->path());
        }
    }
    if (error) {
        return Err("Cannot scan cooked textures '" + output_root.string() + "': " + error.message());
    }
    for (const auto &path : stale) {
        if (std::filesystem::remove(path, error)) {
            ++summary.removed;
        } else if (error) {
            return Err("Cannot remove stale cooked texture " + path.string() + ": " + error.message());
        }
    }
    return Ok(summary);
}

CookedTextureRegistry::CookedTextureRegistry(std::filesystem::path root) : root_(std::move(root)) {}

Result<Unit, std::string> CookedTextureRegistry::scan() {
    descriptors_.clear();
    if (!std::filesystem::is_directory(root_)) {
        return Err("Texture asset root is not a directory: " + root_.string());
    }
    std::vector<std::filesystem::path> manifests;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator entry(root_, error), end; !error && entry != end;
         entry.increment(error)) {
        if (entry->is_regular_file() && endsWith(entry->path().filename().string(), cooked_texture_manifest_suffix)) {
            manifests.push_back(entry->path());
        }
    }
    if (error) {
        return Err("Cannot scan texture asset root '" + root_.string() + "': " + error.message());
    }
    std::sort(manifests.begin(), manifests.end());
    for (const auto &manifest : manifests) {
        auto descriptor = parseCookedTextureManifest(manifest);
        if (!descriptor) {
            descriptors_.clear();
            return Err(std::move(descriptor).unwrap_err());
        }
        const std::string id = descriptor.unwrap().id;
        const auto [existing, inserted] = descriptors_.emplace(id, std::move(descriptor).unwrap());
        if (!inserted) {
            const std::string first = existing->second.manifest_path.string();
            descriptors_.clear();
            return Err("Duplicate texture id '" + id + "' in " + first + " and " + manifest.string());
        }
    }
    return validate();
}

const CookedTextureDescriptor *CookedTextureRegistry::find(std::string_view id) const {
    const auto found = descriptors_.find(id);
    return found != descriptors_.end() ? &found->second : nullptr;
}

Result<Unit, std::string> CookedTextureRegistry::validate() const {
    for (const auto &[id, descriptor] : descriptors_) {
        if (id != descriptor.id) {
            return Err("Texture registry key '" + id + "' does not match descriptor id '" + descriptor.id + "'");
        }
        auto valid = validDescriptor(descriptor);
        if (!valid) {
            return valid;
        }
    }
    return Ok(unit);
}

} // namespace vernon::render
