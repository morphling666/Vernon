#ifndef ASSETS_H
#define ASSETS_H

#include "geometry/geometry.hpp"
#include "render/material/material.h"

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
        return material_lib_->registerMaterial(material);
    }
    std::optional<render::MaterialId> getMaterialId(const std::shared_ptr<render::Material> &material) const {
        return material_lib_->getMaterialId(material);
    }
    std::shared_ptr<render::Material> getMaterialById(render::MaterialId id) {
        return material_lib_->getMaterialById(id);
    }
    std::shared_ptr<render::Material> getMaterialByName(const std::string &name) {
        return material_lib_->getMaterialByName(name);
    }
    // shader methods
    render::Shader &getShaderByName(const std::string &name) { return shader_lib_->getShaderByName(name); }
    void registerShader(const std::string &name, const render::Shader &shader) {
        shader_lib_->registerShader(name, shader);
    }
    bool hasShader(const std::string &name) const { return shader_lib_->hasShader(name); }

private:
    std::unique_ptr<render::MaterialLibrary> material_lib_;
    std::unique_ptr<render::ShaderLibrary> shader_lib_;
    // std::unique_ptr<geometry::GeometryLibrary> geometry_lib_;
};

inline AssetsManager assets_manager;

} // namespace vernon

#endif