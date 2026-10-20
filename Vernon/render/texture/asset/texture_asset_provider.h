#ifndef VERNON_TEXTURE_ASSET_PROVIDER_H
#define VERNON_TEXTURE_ASSET_PROVIDER_H

#include "asset/asset_provider.h"
#include "render/texture/asset/texture_artifact.h"
#include "render/texture/asset/texture_compiler.h"
#include "render/texture/asset/texture_cook.h"
#include "render/texture/texture.h"

#include <memory>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vernon::render {

/// Uploads compiled texels as `TextureType`, whose dimension must match `data`.
template <typename TextureType>
Result<TextureType, std::string> createAssetTexture(TextureStorage &storage, const TextureAssetData &data,
                                                    const SamplerDescriptor3D &sampler) {
    const std::vector<TextureUpload> uploads = data.uploads();
    TextureType texture;
    auto created = texture.createTexture(storage, data.info, TextureUploads{uploads.data(), uploads.size()}, sampler);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    return Ok(std::move(texture));
}

/// Cooked textures of one dimension from every mounted root. Each root is scanned for all dimensions, so loading
/// an id of another dimension reports the mismatch. GPU resources are shared by `resourceHash()`.
template <typename TextureType> class TextureAssetProvider : public asset::TypedAssetProvider<TextureType> {
public:
    static constexpr TextureDimension dimension = TextureType::texture_dimension;

    TextureAssetProvider(TextureStorage &resident_storage, TextureStorage &virtual_storage);

    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<TextureType>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;

protected:
    std::shared_ptr<TextureType> cachedResource(u64 resource_hash) const;
    Result<asset::AssetHandle<TextureType>, std::string> upload(asset::AssetId id, const TextureAssetData &data,
                                                                const SamplerDescriptor3D &sampler,
                                                                TextureStreaming streaming, u64 resource_hash);

private:
    TextureStorage &storage(TextureStreaming streaming) const;

    TextureStorage &resident_storage_;
    TextureStorage &virtual_storage_;
    std::vector<std::shared_ptr<CookedTextureRegistry>> registries_;
    std::unordered_map<u64, std::shared_ptr<TextureType>> resources_;
};

/// Ids of transient imports; cooked texture ids must not use it.
inline constexpr std::string_view transient_texture_prefix = "transient/texture/";

class Texture2DProvider final : public TextureAssetProvider<Texture2D> {
public:
    using TextureAssetProvider<Texture2D>::TextureAssetProvider;

    /// Transient imports decode at runtime; they are the only texture path that does. The returned id loads the same
    /// resource until the provider is cleared, so materials can reference it like a cooked texture.
    Result<asset::AssetHandle<Texture2D>, std::string> import(const std::filesystem::path &source,
                                                              const SamplerDescriptor2D &sampler = {},
                                                              const TextureImportOptions &options = {});
    Result<asset::AssetHandle<Texture2D>, std::string> import(const u8 *encoded, usize byte_count,
                                                              const SamplerDescriptor2D &sampler = {},
                                                              const TextureImportOptions &options = {});
    Result<asset::AssetHandle<Texture2D>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;

private:
    struct Import {
        u64 content_hash{};
        u64 resource_hash{};
    };

    TextureCompiler compiler_;
    std::unordered_map<std::string, Import> imports_;
};

using Texture3DProvider = TextureAssetProvider<Texture3D>;
using TextureCubeMapProvider = TextureAssetProvider<TextureCubeMap>;
using Texture2DArrayProvider = TextureAssetProvider<Texture2DArray>;
using TextureCubeArrayProvider = TextureAssetProvider<TextureCubeArray>;

extern template class TextureAssetProvider<Texture2D>;
extern template class TextureAssetProvider<Texture3D>;
extern template class TextureAssetProvider<TextureCubeMap>;
extern template class TextureAssetProvider<Texture2DArray>;
extern template class TextureAssetProvider<TextureCubeArray>;

} // namespace vernon::render

#endif
