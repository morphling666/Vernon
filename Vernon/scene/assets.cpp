#include "assets.h"
#include "env.h"

namespace vernon {

AssetsManager::AssetsManager() {}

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

render::MaterialCOW AssetsManager::getMaterialByName(const std::string &name) {
    return material_lib_->getMaterialByName(name);
}
// shader methods
render::Shader &AssetsManager::getShaderByName(const std::string &name) { return shader_lib_->getShaderByName(name); }
void AssetsManager::registerShader(const std::string &name, const render::Shader &shader) {
    shader_lib_->registerShader(name, shader);
}
bool AssetsManager::hasShader(const std::string &name) const { return shader_lib_->hasShader(name); }

render::ShaderLibrary &AssetsManager::shaderLibrary() { return *shader_lib_; }

const render::ShaderLibrary &AssetsManager::shaderLibrary() const { return *shader_lib_; }

render::MaterialLibrary &AssetsManager::materialLibrary() { return *material_lib_; }

const render::MaterialLibrary &AssetsManager::materialLibrary() const { return *material_lib_; }

} // namespace vernon