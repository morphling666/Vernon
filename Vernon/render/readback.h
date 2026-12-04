#ifndef VERNON_RENDER_READBACK_H
#define VERNON_RENDER_READBACK_H

#include "render/image.h"
#include "render/texture/texture.h"

#include <vector>

namespace vernon::render {

/// The texture's colors as RGBA8 (depth as grey), top row first: in storage order, which is how VernonDSL programs
/// write images.
Result<Image, std::string> captureTexture(const Texture2D &texture);
/// The exact texels of an R32UInt texture, row-major with the same row order as `captureTexture`.
Result<std::vector<u32>, std::string> captureUIntTexels(const Texture2D &texture);
/// The texel of an R32UInt texture at `column` and `row`, in the row order of `captureUIntTexels`.
Result<u32, std::string> captureUIntTexel(const Texture2D &texture, u32 column, u32 row);
/// The unquantized texels of a floating-point texture as Float32 in the texture's channel order (RGBA), with the same
/// row order as `captureTexture`.
Result<Image, std::string> captureFloatTexels(const Texture2D &texture);

} // namespace vernon::render

#endif
