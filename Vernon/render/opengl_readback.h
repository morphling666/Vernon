#ifndef VERNON_OPENGL_READBACK_H
#define VERNON_OPENGL_READBACK_H

#include "render/texture.h"

#include <opencv2/core/mat.hpp>

namespace vernon::render {

class FrameBuffer;

// OpenGL-only test/debug utilities. Runtime render resources do not depend on
// OpenCV.
cv::Mat captureTexture(const Texture2D &texture);
cv::Mat captureFrameBuffer(const FrameBuffer &framebuffer);
cv::Mat captureDefaultFrameBuffer(int width, int height);

} // namespace vernon::render

#endif
