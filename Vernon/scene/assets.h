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
    template <typename T, typename... Args> render::MaterialCOW registerMaterial(Args &&...args) {
        return material_lib_->registerMaterial<T>(std::forward<Args>(args)...);
    }
    render::MaterialCOW getMaterialByName(const std::string &name);
    // shader methods
    render::Shader &getShaderByName(const std::string &name);

    void registerShader(const std::string &name, const render::Shader &shader);

    bool hasShader(const std::string &name) const;

    render::ShaderLibrary &shaderLibrary();

    const render::ShaderLibrary &shaderLibrary() const;

    render::MaterialLibrary &materialLibrary();

    const render::MaterialLibrary &materialLibrary() const;

private:
    std::unique_ptr<render::MaterialLibrary> material_lib_;
    std::unique_ptr<render::ShaderLibrary> shader_lib_;
    // std::unique_ptr<geometry::GeometryLibrary> geometry_lib_;
};

inline AssetsManager assets_manager;

} // namespace vernon

#endif