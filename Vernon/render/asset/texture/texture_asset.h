#ifndef VERNON_TEXTURE_ASSET_H
#define VERNON_TEXTURE_ASSET_H

#include "render/texture_storage.h"
#include "utils/result.hpp"
#include "utils/serialization.h"
#include "utils/types.h"

#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render {

inline constexpr u32 texture_manifest_version = 2;
inline constexpr u16 texture_cache_version = 4;
inline constexpr u32 texture_compiler_version = 4;

enum class TextureColorSpace : u8 { Linear = 1, SRGB = 2 };
enum class TextureStreaming : u8 { Resident = 1, Virtual = 2, Auto = 3 };

struct Texture2DAssetDescriptor {
    std::string id;
    std::filesystem::path source;
    std::filesystem::path manifest_path;
    std::filesystem::path asset_root;
    std::filesystem::path source_path;
    TextureColorSpace color_space{TextureColorSpace::SRGB};
    bool flip_y{false};
    bool generate_mips{true};
    TextureStreaming streaming{TextureStreaming::Auto};
    render::SamplerDescriptor2D default_sampler;

    void serialize(BinarySerializer &serializer) const;
    void deserialize(BinaryDeserializer &deserializer);
    void serialize(nlohmann::json &json) const;
    void deserialize(nlohmann::json &json);
};

struct Texture2DMipData {
    u32 width{0};
    u32 height{0};
    std::vector<u8> pixels;
};

struct Texture2DAssetData {
    u64 content_hash{0};
    render::Texture2DDescriptor descriptor;
    render::TextureDataFormat data_format{render::TextureDataFormat::RGBA};
    render::TextureDataType data_type{render::TextureDataType::UInt8};
    render::SamplerDescriptor2D default_sampler;
    std::vector<Texture2DMipData> mips;
};

using Texture2DAssetResult = Result<Texture2DAssetData, std::string>;
using Texture2DDescriptorResult = Result<Texture2DAssetDescriptor, std::string>;

Texture2DDescriptorResult parseTexture2DManifest(const std::filesystem::path &manifest_path,
                                                 const std::filesystem::path &asset_root);
u64 texture2DContentHash(const Texture2DAssetDescriptor &descriptor);
std::string texture2DHashString(u64 hash);
std::filesystem::path texture2DCachePath(const std::filesystem::path &asset_root, u64 hash);

class Texture2DCompiler {
public:
    Texture2DAssetResult compile(const Texture2DAssetDescriptor &descriptor) const;
    Texture2DAssetResult compileFile(const std::filesystem::path &source,
                                     const render::SamplerDescriptor2D &default_sampler = {}, bool flip_y = false,
                                     TextureColorSpace color_space = TextureColorSpace::SRGB,
                                     bool generate_mips = true) const;
    Texture2DAssetResult compileEncoded(const u8 *encoded, usize byte_count,
                                        const render::SamplerDescriptor2D &default_sampler = {}, bool flip_y = false,
                                        TextureColorSpace color_space = TextureColorSpace::SRGB,
                                        bool generate_mips = true) const;
    Result<Unit, std::string> writeCache(const Texture2DAssetData &data, const std::filesystem::path &path) const;
    Texture2DAssetResult readCache(const std::filesystem::path &path, u64 expected_hash = 0) const;
    Texture2DAssetResult loadOrCompile(const Texture2DAssetDescriptor &descriptor, bool allow_compile = true) const;

    static u64 decodeInvocationCount();
    static void resetDecodeInvocationCount();
};

class Texture2DAssetRegistry {
public:
    explicit Texture2DAssetRegistry(std::filesystem::path asset_root);

    Result<Unit, std::string> registerManifest(const std::filesystem::path &manifest_path);
    Result<std::size_t, std::string> scan();
    Result<Unit, std::string> validate() const;

    const Texture2DAssetDescriptor *find(const std::string &asset_id) const;
    const std::filesystem::path &assetRoot() const { return asset_root_; }
    std::size_t size() const { return descriptors_.size(); }
    const std::unordered_map<std::string, Texture2DAssetDescriptor> &descriptors() const { return descriptors_; }

private:
    std::filesystem::path asset_root_;
    std::unordered_map<std::string, Texture2DAssetDescriptor> descriptors_;
    std::unordered_map<std::string, std::string> manifest_to_id_;
};

} // namespace vernon::render

#endif
