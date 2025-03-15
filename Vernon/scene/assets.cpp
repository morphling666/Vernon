#include "assets.h"

namespace vernon {

void AssetsManager::init() {
    // init shaderlib first
    shader_lib = std::make_unique<render::ShaderLibrary>();
    // material lib depends on shader lib
    material_lib = std::make_unique<render::MaterialLibrary>();
}

void AssetsManager::destroy() {
    shader_lib.reset();
    material_lib.reset();
}

AssetsManager::AssetsManager() {}

} // namespace vernon