#ifndef VERNON_TEXTURE_ASSET_MANAGER_H
#define VERNON_TEXTURE_ASSET_MANAGER_H

#include "render/asset/texture/texture_asset.h"
#include "render/texture.h"

#include <memory>
#include <unordered_map>

namespace vernon::render {

class Texture2DAssetManager {
public:
    explicit Texture2DAssetManager(std::shared_ptr<Texture2DAssetRegistry> registry);
    Texture2DAssetManager(std::shared_ptr<Texture2DAssetRegistry> registry, render::TextureStorage &resident_storage,
                          render::TextureStorage &virtual_storage);

    Result<std::shared_ptr<const Texture2DAssetData>, std::string> loadCpu(const std::string &asset_id,
                                                                           bool allow_compile = true);
    Result<render::Texture2D, std::string> loadGpu(const std::string &asset_id, bool allow_compile = true);
    Result<render::Texture2D, std::string> upload(const Texture2DAssetData &data,
                                                  TextureStreaming streaming = TextureStreaming::Resident);
    Result<Unit, std::string> validate() const;

    void clearGpu();
    bool unloadGpu(const std::string &asset_id);
    void clearExpired();

    const std::shared_ptr<Texture2DAssetRegistry> &registry() const { return registry_; }

private:
    render::TextureStorage &residentStorage() const;
    render::TextureStorage &virtualStorage() const;

    std::shared_ptr<Texture2DAssetRegistry> registry_;
    Texture2DCompiler compiler_;
    render::TextureStorage *resident_storage_{nullptr};
    render::TextureStorage *virtual_storage_{nullptr};
    std::unordered_map<u64, std::shared_ptr<const Texture2DAssetData>> cpu_cache_;
    std::unordered_map<u64, render::Texture2D> gpu_cache_;
};

} // namespace vernon::render

#endif
