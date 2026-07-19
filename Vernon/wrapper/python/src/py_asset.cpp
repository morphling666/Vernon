#include "py_asset.h"

#include "render/asset/texture/cubemap_asset.h"
#include "render/asset/texture/texture_asset.h"

#include <stdexcept>

namespace vernon {

std::string cookTextureAsset(const std::string &manifest_path, const std::string &asset_root) {
    auto descriptor_result = render::parseTexture2DManifest(manifest_path, asset_root);
    if (!descriptor_result) {
        throw std::runtime_error(descriptor_result.unwrap_err());
    }
    auto descriptor = std::move(descriptor_result).unwrap();
    render::Texture2DCompiler compiler;
    auto data_result = compiler.compile(descriptor);
    if (!data_result) {
        throw std::runtime_error(data_result.unwrap_err());
    }
    auto data = std::move(data_result).unwrap();
    const auto cache_path = render::texture2DCachePath(descriptor.asset_root, data.content_hash);
    auto write_result = compiler.writeCache(data, cache_path);
    if (!write_result) {
        throw std::runtime_error(write_result.unwrap_err());
    }
    return cache_path.string();
}

std::string cookCubeMapAsset(const std::string &manifest_path, const std::string &asset_root) {
    auto descriptor_result = render::parseCubeMapManifest(manifest_path, asset_root);
    if (!descriptor_result) {
        throw std::runtime_error(descriptor_result.unwrap_err());
    }
    auto descriptor = std::move(descriptor_result).unwrap();
    render::CubeMapCompiler compiler;
    auto data_result = compiler.compile(descriptor);
    if (!data_result) {
        throw std::runtime_error(data_result.unwrap_err());
    }
    auto data = std::move(data_result).unwrap();
    const auto cache_path = render::cubeMapCachePath(descriptor.asset_root, data.content_hash);
    auto write_result = compiler.writeCache(data, cache_path);
    if (!write_result) {
        throw std::runtime_error(write_result.unwrap_err());
    }
    return cache_path.string();
}

} // namespace vernon
