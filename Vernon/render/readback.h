#ifndef VERNON_RENDER_READBACK_H
#define VERNON_RENDER_READBACK_H

#include "render/render_target.h"

#include <opencv2/core/mat.hpp>

namespace vernon::render {

Result<cv::Mat, std::string> captureTexture(const Texture2D &texture);
Result<cv::Mat, std::string> captureRenderTarget(const RenderTarget &target, u32 color_location = 0);
Result<cv::Mat, std::string> captureDefaultRenderSurface(u32 width, u32 height);

} // namespace vernon::render

#endif
