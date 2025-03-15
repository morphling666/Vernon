#ifndef ASSETS_H
#define ASSETS_H

#include "scene.h"

namespace vernon {

/// \brief manager assets such as materials, shaders, textures
class AssetsManager {
public:
    AssetsManager();
    /// \brief init libraries after ogl context init
    void init();
    /// \brief destroy libraries after ogl context destroy
    void destroy();
    // material methods
    render::MaterialId registerMaterial(const std::shared_ptr<render::Material> &material) {
        return material_lib->registerMaterial(material);
    }
    std::optional<render::MaterialId> getMaterialId(const std::shared_ptr<render::Material> &material) const {
        return material_lib->getMaterialId(material);
    }
    std::shared_ptr<render::Material> getMaterialById(render::MaterialId id) {
        return material_lib->getMaterialById(id);
    }
    std::shared_ptr<render::Material> getMaterialByName(const std::string &name) {
        return material_lib->getMaterialByName(name);
    }
    // shader methods
    render::Shader &getShaderByName(const std::string &name) { return shader_lib->getShaderByName(name); }
    void registerShader(const std::string &name, const render::Shader &shader) {
        shader_lib->registerShader(name, shader);
    }
    bool hasShader(const std::string &name) const { return shader_lib->hasShader(name); }

private:
    std::unique_ptr<render::MaterialLibrary> material_lib;
    std::unique_ptr<render::ShaderLibrary> shader_lib;
    // geometry::ObjectLibrary object_lib;
    // geometry::SceneLibrary scene_lib;
};

inline AssetsManager assets_manager;

} // namespace vernon

#endif