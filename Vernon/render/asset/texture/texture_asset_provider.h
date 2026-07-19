#ifndef VERNON_TEXTURE_ASSET_PROVIDER_H
#define VERNON_TEXTURE_ASSET_PROVIDER_H

#include "asset/asset_provider.h"
#include "render/asset/texture/cubemap_asset_manager.h"
#include "render/asset/texture/texture_asset_manager.h"

#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon::render {

class Texture2DProvider final : public asset::TypedAssetProvider<Texture2D> {
public:
    Texture2DProvider(render::TextureStorage &resident_storage, render::TextureStorage &virtual_storage);

    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<Texture2D>, std::string> load(const asset::AssetId &asset_id,
                                                            const asset::AssetLoadOptions &options) override;
    Result<asset::AssetHandle<Texture2D>, std::string>
    import(const std::filesystem::path &source, const render::TextureSamplerDescriptor2D &sampler = {},
           bool flip_y = false, TextureColorSpace color_space = TextureColorSpace::SRGB, bool generate_mips = true);
    Result<asset::AssetHandle<Texture2D>, std::string>
    import(const u8 *encoded, usize byte_count, const render::TextureSamplerDescriptor2D &sampler = {},
           bool flip_y = false, TextureColorSpace color_space = TextureColorSpace::SRGB, bool generate_mips = true);
    Result<Unit, std::string> validate() const override;
    void clear() override;

private:
    struct Mount {
        std::shared_ptr<Texture2DAssetRegistry> registry;
        std::unique_ptr<Texture2DAssetManager> manager;
    };

    Result<asset::AssetHandle<Texture2D>, std::string> uploadTransient(Texture2DAssetData data, asset::AssetId id);

    render::TextureStorage &resident_storage_;
    render::TextureStorage &virtual_storage_;
    Texture2DCompiler transient_compiler_;
    std::unique_ptr<Texture2DAssetManager> transient_manager_;
    std::vector<Mount> mounts_;
    std::unordered_set<std::string> ids_;
    std::unordered_map<u64, std::shared_ptr<render::Texture2D>> resources_;
};

class CubeMapProvider final : public asset::TypedAssetProvider<TextureCubeMap> {
public:
    explicit CubeMapProvider(render::TextureStorage &resident_storage);

    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<TextureCubeMap>, std::string> load(const asset::AssetId &asset_id,
                                                                 const asset::AssetLoadOptions &options) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;

private:
    struct Mount {
        std::shared_ptr<CubeMapAssetRegistry> registry;
        std::unique_ptr<CubeMapAssetManager> manager;
    };

    render::TextureStorage &resident_storage_;
    std::vector<Mount> mounts_;
    std::unordered_set<std::string> ids_;
    std::unordered_map<u64, std::shared_ptr<render::TextureCubeMap>> resources_;
};

} // namespace vernon::render

#endif
