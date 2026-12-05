#ifndef VERNON_TEXTURE_COOK_H
#define VERNON_TEXTURE_COOK_H

#include "render/texture/asset/texture_artifact.h"
#include "render/texture/asset/texture_asset.h"

#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <string_view>

namespace vernon::render {

inline constexpr u32 cooked_texture_manifest_version = 2;
inline constexpr std::string_view cooked_texture_manifest_suffix = ".texture.cooked.json";

/// A cooked `*.texture.cooked.json`: what the runtime needs to create the texture without its sources.
struct CookedTextureDescriptor {
    std::string id;
    TextureDimension dimension{TextureDimension::Texture2D};
    TextureStreaming streaming{TextureStreaming::Auto};
    SamplerDescriptor3D sampler;
    std::filesystem::path manifest_path;
    std::filesystem::path artifact_path;
    u64 content_hash{0};

    u64 resourceHash() const;
};

/// Identifies a GPU texture resource: equal texels with different samplers or streaming are distinct resources.
u64 textureResourceHash(u64 content_hash, TextureStreaming streaming, const SamplerDescriptor3D &sampler);

Result<CookedTextureDescriptor, std::string> parseCookedTextureManifest(const std::filesystem::path &manifest_path);

struct TextureCookSummary {
    usize compiled{0};
    usize up_to_date{0};
    usize removed{0};
};

/// The files `writeCookedTexture` produced.
struct WrittenTexture {
    std::filesystem::path manifest;
    std::filesystem::path artifact;
    bool compiled{false};
};

/// Writes the cooked manifest `manifest` of texture `id` and its artifact `artifacts/<content hash>.cooked.vtex` beside
/// it. `compile` runs only when that artifact's header lacks `content_hash`; the manifest is rewritten only when its
/// bytes change.
Result<WrittenTexture, std::string>
writeCookedTexture(const std::filesystem::path &manifest, const std::string &id, TextureDimension dimension,
                   TextureStreaming streaming, const SamplerDescriptor3D &sampler, u64 content_hash,
                   const std::function<Result<TextureAssetData, std::string>()> &compile);

/// Cooks every `*.texture.json` under `source_root` into the mirrored directory of `output_root`. Artifacts whose
/// header hash matches are kept, and stale `.texture.cooked.json` and `.cooked.vtex` files under `output_root` are
/// removed, and so are
/// `.vtex` files, the artifact name before the `.cooked.` rename.
Result<TextureCookSummary, std::string> cookTextureAssets(const std::filesystem::path &source_root,
                                                          const std::filesystem::path &output_root);

/// Cooked texture manifests of one asset root, keyed by id.
class CookedTextureRegistry {
public:
    explicit CookedTextureRegistry(std::filesystem::path root);

    Result<Unit, std::string> scan();
    const CookedTextureDescriptor *find(std::string_view id) const;
    const std::map<std::string, CookedTextureDescriptor, std::less<>> &descriptors() const { return descriptors_; }
    const std::filesystem::path &root() const { return root_; }
    Result<Unit, std::string> validate() const;

private:
    std::filesystem::path root_;
    std::map<std::string, CookedTextureDescriptor, std::less<>> descriptors_;
};

} // namespace vernon::render

#endif
