#ifndef VERNON_CUBEMAP_ASSET_MANAGER_H
#define VERNON_CUBEMAP_ASSET_MANAGER_H

#include "render/asset/texture/cubemap_asset.h"
#include "render/texture.h"

#include <memory>
#include <unordered_map>

namespace vernon::render {

class CubeMapAssetManager {
public:
    explicit CubeMapAssetManager(std::shared_ptr<CubeMapAssetRegistry> registry);
    CubeMapAssetManager(std::shared_ptr<CubeMapAssetRegistry> registry, render::TextureStorage &resident_storage);

    Result<std::shared_ptr<const CubeMapAssetData>, std::string> loadCpu(const std::string &asset_id,
                                                                         bool allow_compile = true);
    Result<render::TextureCubeMap, std::string> loadGpu(const std::string &asset_id, bool allow_compile = true);
    Result<Unit, std::string> validate() const;
    void clearGpu();
    bool unloadGpu(const std::string &asset_id);

    const std::shared_ptr<CubeMapAssetRegistry> &registry() const { return registry_; }

private:
    render::TextureStorage &residentStorage() const;

    std::shared_ptr<CubeMapAssetRegistry> registry_;
    CubeMapCompiler compiler_;
    render::TextureStorage *resident_storage_{nullptr};
    std::unordered_map<u64, std::shared_ptr<const CubeMapAssetData>> cpu_cache_;
    std::unordered_map<u64, render::TextureCubeMap> gpu_cache_;
};

} // namespace vernon::render

#endif
