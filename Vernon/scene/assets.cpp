#include "assets.h"
#include "env.h"

namespace vernon {

void AssetsManager::init() {
    // init shaderlib first
    shader_lib_ = std::make_unique<render::ShaderLibrary>();
    // material lib depends on shader lib
    material_lib_ = std::make_unique<render::MaterialLibrary>();
}

void AssetsManager::destroy() {
    shader_lib_.reset();
    material_lib_.reset();
}

AssetsManager::AssetsManager() {}

} // namespace vernon