#ifndef VERNON_CUBEMAP_ASSET_H
#define VERNON_CUBEMAP_ASSET_H

#include "render/asset/texture/texture_asset.h"

#include <array>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render {

inline constexpr u32 cubemap_manifest_version = 2;
inline constexpr u16 cubemap_cache_version = 3;
inline constexpr u32 cubemap_compiler_version = 4;
inline constexpr usize cubemap_face_count = 6;

struct CubeMapAssetDescriptor {
    std::string id;
    std::array<std::filesystem::path, cubemap_face_count> sources;
    std::filesystem::path manifest_path;
    std::filesystem::path asset_root;
    std::array<std::filesystem::path, cubemap_face_count> source_paths;
    TextureColorSpace color_space{TextureColorSpace::SRGB};
    bool generate_mips{true};
    TextureStreaming streaming{TextureStreaming::Auto};
    render::SamplerDescriptor3D default_sampler;
};

struct CubeMapMipData {
    u32 size{0};
    std::array<std::vector<u8>, cubemap_face_count> faces;
};

struct CubeMapAssetData {
    u64 content_hash{0};
    render::TextureCubeMapDescriptor descriptor;
    render::TextureDataFormat data_format{render::TextureDataFormat::RGBA};
    render::TextureDataType data_type{render::TextureDataType::UInt8};
    render::SamplerDescriptor3D default_sampler;
    std::vector<CubeMapMipData> mips;
};

using CubeMapAssetResult = Result<CubeMapAssetData, std::string>;
using CubeMapDescriptorResult = Result<CubeMapAssetDescriptor, std::string>;

CubeMapDescriptorResult parseCubeMapManifest(const std::filesystem::path &manifest_path,
                                             const std::filesystem::path &asset_root);
u64 cubeMapContentHash(const CubeMapAssetDescriptor &descriptor);
std::string cubeMapHashString(u64 hash);
std::filesystem::path cubeMapCachePath(const std::filesystem::path &asset_root, u64 hash);

class CubeMapCompiler {
public:
    CubeMapAssetResult compile(const CubeMapAssetDescriptor &descriptor) const;
    Result<Unit, std::string> writeCache(const CubeMapAssetData &data, const std::filesystem::path &path) const;
    CubeMapAssetResult readCache(const std::filesystem::path &path, u64 expected_hash = 0) const;
    CubeMapAssetResult loadOrCompile(const CubeMapAssetDescriptor &descriptor, bool allow_compile = true) const;
};

class CubeMapAssetRegistry {
public:
    explicit CubeMapAssetRegistry(std::filesystem::path asset_root);

    Result<Unit, std::string> registerManifest(const std::filesystem::path &manifest_path);
    Result<std::size_t, std::string> scan();
    Result<Unit, std::string> validate() const;

    const CubeMapAssetDescriptor *find(const std::string &asset_id) const;
    const std::filesystem::path &assetRoot() const { return asset_root_; }
    std::size_t size() const { return descriptors_.size(); }
    const std::unordered_map<std::string, CubeMapAssetDescriptor> &descriptors() const { return descriptors_; }

private:
    std::filesystem::path asset_root_;
    std::unordered_map<std::string, CubeMapAssetDescriptor> descriptors_;
    std::unordered_map<std::string, std::string> manifest_to_id_;
};

} // namespace vernon::render

#endif
