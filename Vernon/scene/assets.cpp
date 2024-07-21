#include "assets.h"

namespace Vernon {

void AssetsManager::init() {
    // init shaderlib first
    shader_lib = std::make_unique<Render::ShaderLibrary>();
    // material lib depends on shader lib
    material_lib = std::make_unique<Render::MaterialLibrary>();
}

void AssetsManager::destroy() {
    shader_lib.reset();
    material_lib.reset();
}

AssetsManager::AssetsManager() {}

} // namespace Vernon