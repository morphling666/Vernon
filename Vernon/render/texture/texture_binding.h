#ifndef VERNON_RENDER_TEXTURE_BINDING_H
#define VERNON_RENDER_TEXTURE_BINDING_H

#include "program/core/program_binding.h"
#include "render/texture/texture.h"

#include <string>

namespace vernon::render {

constexpr VernonTextureDimension programTextureDimension(TextureDimension dimension) {
    switch (dimension) {
    case TextureDimension::Texture2D:
        return VERNON_TEXTURE_2D;
    case TextureDimension::Texture3D:
        return VERNON_TEXTURE_3D;
    case TextureDimension::Cube:
        return VERNON_TEXTURE_CUBE;
    case TextureDimension::Texture2DArray:
        return VERNON_TEXTURE_2D_ARRAY;
    case TextureDimension::CubeArray:
        return VERNON_TEXTURE_CUBE_ARRAY;
    case TextureDimension::Count:
        break;
    }
    return VERNON_TEXTURE_2D;
}

/// Binds the texture's default view; the binding keeps the GPU allocation alive.
inline Result<program::ProgramImageBinding, std::string> programImageBinding(const TextureTrait &texture) {
    const Option<TextureDimension> dimension = texture.dimension();
    if (!dimension) {
        return Err("Compatibility textures cannot be bound to a Program");
    }
    auto view = texture.deviceViewHandle();
    if (!view) {
        return Err(std::move(view).unwrap_err());
    }
    program::ProgramImageBinding binding;
    binding.view = view.unwrap();
    binding.dimension = programTextureDimension(*dimension);
    binding.retained_resource = texture.resource();
    return Ok(std::move(binding));
}

} // namespace vernon::render

#endif
