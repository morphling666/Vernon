#ifndef VERNON_RENDER_READBACK_H
#define VERNON_RENDER_READBACK_H

#include "render/render_target.h"

#include <opencv2/core/mat.hpp>

#include <vector>

namespace vernon::render {

/// The texture's colors as BGRA8 (depth as grey), top row first: in storage order, which is how VernonDSL programs
/// write images.
Result<cv::Mat, std::string> captureTexture(const Texture2D &texture);
/// A texture the legacy OpenGL passes rendered. They store the bottom row first, so it is flipped to top row first.
Result<cv::Mat, std::string> captureLegacyTexture(const Texture2D &texture);
/// The exact texels of an R32UInt texture, row-major with the same row order as `captureTexture`.
Result<std::vector<u32>, std::string> captureUIntTexels(const Texture2D &texture);
/// The unquantized texels of a floating-point texture as CV_32F in the texture's channel order (RGBA, not BGRA), with
/// the same row order as `captureTexture`.
Result<cv::Mat, std::string> captureFloatTexels(const Texture2D &texture);
/// A legacy render target's color, as `captureLegacyTexture`.
Result<cv::Mat, std::string> captureRenderTarget(const RenderTarget &target, u32 color_location = 0);

} // namespace vernon::render

#endif
