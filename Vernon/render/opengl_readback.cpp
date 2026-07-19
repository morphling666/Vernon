#include "opengl_readback.h"

#include "backends/OpenGL/opengl_impl.h"
#include "render/framebuffer.h"

#include <opencv2/imgproc.hpp>

namespace vernon::render {

cv::Mat captureTexture(const Texture2D &texture) {
    const auto &descriptor = texture.descriptor();
    const int width = static_cast<int>(descriptor.size[0]);
    const int height = static_cast<int>(descriptor.size[1]);
    const bool is_depth = descriptor.pixel_format == TexturePixelFormat::Depth ||
                          descriptor.pixel_format == TexturePixelFormat::DepthStencil;
    GLuint framebuffer = 0;
    glGenFramebuffers(1, &framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    cv::Mat result;
    if (is_depth) {
        glFramebufferTexture(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, texture.textureId(), 0);
        cv::Mat depth(height, width, CV_32FC1);
        glReadPixels(0, 0, width, height, GL_DEPTH_COMPONENT, GL_FLOAT, depth.data);
        cv::flip(depth, depth, 0);
        depth.convertTo(result, CV_8UC1, 255.0);
        cv::cvtColor(result, result, cv::COLOR_GRAY2BGRA);
    } else {
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, texture.textureId(), 0);
        result = cv::Mat(height, width, CV_8UC4);
        glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, result.data);
        cv::flip(result, result, 0);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &framebuffer);
    return result;
}

cv::Mat captureFrameBuffer(const FrameBuffer &framebuffer) {
    framebuffer.bind();
    const int width = framebuffer.width();
    const int height = framebuffer.height();
    cv::Mat image(height, width, CV_8UC4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, image.data);
    framebuffer.unbind();
    cv::flip(image, image, 0);
    return image;
}

cv::Mat captureDefaultFrameBuffer(int width, int height) {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    cv::Mat image(height, width, CV_8UC4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, image.data);
    cv::flip(image, image, 0);
    return image;
}

} // namespace vernon::render
