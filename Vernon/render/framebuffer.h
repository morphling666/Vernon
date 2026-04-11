#ifndef FRAMEBUFFER_H
#define FRAMEBUFFER_H

#include "texture.h"
#include "utils/resource.h"
#include <optional>

namespace vernon {
namespace render {

class RenderBuffer {
public:
    RenderBuffer();
    RenderBuffer(const RenderBuffer &renderbuffer);
    RenderBuffer &operator=(const RenderBuffer &renderbuffer);
    void createRenderbuffer(int width, int height, GLenum internalformat);
    GLuint renderbufferId() const { return renderbuffer_id.value(); }
    GLenum internalFormat() const { return _internalformat; }
    static void releaseResource(GLuint renderbuffer_id);
    ~RenderBuffer();

private:
    int _width;
    int _height;
    GLenum _internalformat;
    std::optional<GLuint> renderbuffer_id;
};

class FrameBuffer {
public:
    FrameBuffer(int width = 1920, int height = 1080);
    FrameBuffer(const FrameBuffer &framebuffer);
    FrameBuffer &operator=(const FrameBuffer &framebuffer);
    FrameBuffer &attachTexture(const GLTexImage2D &tex_image, GLenum attachment);
    FrameBuffer &attachTexture(const GLTexImage2D &tex_image, const std::vector<GLTextureParameter> &params,
                               GLenum attachment);
    FrameBuffer &attachRenderBuffer(GLenum internalformat, GLenum attachment);
    /// \breif complete framebuffer
    FrameBuffer &build();

    void resize(int width, int height);
    int width() const { return _width; }
    int height() const { return _height; }
    const Texture2D &texture(GLenum attachment) const { return attach_textures.at(attachment); }
    GLuint framebufferId() const { return framebuffer_id; }
    static void releaseResource(GLuint framebuffer_id);
    void bind() const;
    void bindWithTexture(const Texture2D &texture, GLenum attachment) const;
    void unbind() const;
    ~FrameBuffer();

protected:
    bool _complete;
    int _width;
    int _height;
    GLuint framebuffer_id;
    std::unordered_map<GLenum, Texture2D> attach_textures;
    std::vector<GLenum> attachments;
    std::vector<GLenum> color_attachments;
    std::unordered_map<GLenum, RenderBuffer> attach_renderbuffer;
};

cv::Mat captureFrameBuffer(const FrameBuffer &framebuffer);
cv::Mat captureDefaultFrameBuffer(int width, int height);

} // namespace render
} // namespace vernon

#endif