#ifndef ASSETS_H
#define ASSETS_H

#include "scene.h"

namespace Vernon {

/// \brief manager assets such as materials, shaders, textures
class AssetsManager {
public:
    AssetsManager();
    /// \brief init libraries after ogl context init
    void init();
    /// \brief destroy libraries after ogl context destroy
    void destroy();
    // material methods
    Render::MaterialId registerMaterial(const std::shared_ptr<Render::Material> &material) {
        return material_lib->registerMaterial(material);
    }
    std::optional<Render::MaterialId> getMaterialId(const std::shared_ptr<Render::Material> &material) const {
        return material_lib->getMaterialId(material);
    }
    std::shared_ptr<Render::Material> getMaterialById(Render::MaterialId id) {
        return material_lib->getMaterialById(id);
    }
    std::shared_ptr<Render::Material> getMaterialByName(const std::string &name) {
        return material_lib->getMaterialByName(name);
    }
    // shader methods
    Render::Shader &getShaderByName(const std::string &name) { return shader_lib->getShaderByName(name); }
    void registerShader(const std::string &name, const Render::Shader &shader) {
        shader_lib->registerShader(name, shader);
    }
    bool hasShader(const std::string &name) const { return shader_lib->hasShader(name); }

private:
    std::unique_ptr<Render::MaterialLibrary> material_lib;
    std::unique_ptr<Render::ShaderLibrary> shader_lib;
    // Geometry::ObjectLibrary object_lib;
    // Geometry::SceneLibrary scene_lib;
};

inline AssetsManager assets_manager;

} // namespace Vernon

#endif