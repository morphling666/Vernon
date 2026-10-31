#include "py_asset.h"

#include "render/texture/asset/texture_compiler.h"

#include <stdexcept>

namespace vernon {

std::string validateTextureAsset(const std::string &manifest_path, const std::string &asset_root) {
    auto descriptor = render::parseTextureManifest(manifest_path, asset_root);
    if (!descriptor) {
        throw std::runtime_error(descriptor.unwrap_err());
    }
    auto data = render::TextureCompiler{}.compile(descriptor.unwrap());
    if (!data) {
        throw std::runtime_error(data.unwrap_err());
    }
    return descriptor.unwrap().id;
}

} // namespace vernon
