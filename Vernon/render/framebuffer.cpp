#include "framebuffer.h"
#include "logger/logger.h"

namespace vernon {
namespace render {

RenderBuffer::RenderBuffer() {}

RenderBuffer::RenderBuffer(const RenderBuffer &renderbuffer) { *this = renderbuffer; }

RenderBuffer &RenderBuffer::operator=(const RenderBuffer &renderbuffer) {
    if (renderbuffer_id.has_value())
        utils::DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id.value());
    _width = renderbuffer._width;
    _height = renderbuffer._height;
    _internalformat = renderbuffer._internalformat;
    renderbuffer_id = renderbuffer.renderbuffer_id;
    if (renderbuffer_id.has_value())
        utils::DeviceResource<RenderBuffer>::instance().increaseRef(renderbuffer_id.value());
    return *this;
}

void RenderBuffer::createRenderbuffer(int width, int height, GLenum internalformat) {
    if (renderbuffer_id.has_value())
        utils::DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id.value());
    _width = width;
    _height = height;
    _internalformat = internalformat;
    GLuint buffer_id;
    VernonOpenGLBackend.glGenRenderbuffers(1, &buffer_id);
    VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, buffer_id);
    VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, internalformat, width, height);
    renderbuffer_id = buffer_id;
    utils::DeviceResource<RenderBuffer>::instance().increaseRef(buffer_id);
}

void RenderBuffer::releaseResource(GLuint renderbuffer_id) {
    VernonOpenGLBackend.glDeleteRenderbuffers(1, &renderbuffer_id);
}

RenderBuffer::~RenderBuffer() {
    if (renderbuffer_id.has_value())
        utils::DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id.value());
}

FrameBuffer::FrameBuffer(int width, int height) : _width(width), _height(height), _complete(false) {
    VernonOpenGLBackend.glGenFramebuffers(1, &framebuffer_id);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id);
}

FrameBuffer &FrameBuffer::attachTexture(const GLTexImage2D &tex_image, GLenum attachment) {
    if (attachment >= GL_COLOR_ATTACHMENT0 && attachment <= GL_COLOR_ATTACHMENT15)
        color_attachments.emplace_back(attachment);
    attachments.emplace_back(attachment);
    attach_textures[attachment].createTexture(tex_image);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, attach_textures[attachment].textureId());
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, attachment, attach_textures[attachment].textureId(), 0);
    return *this;
}

FrameBuffer &FrameBuffer::attachTexture(const GLTexImage2D &tex_image, const std::vector<GLTextureParameter> &params,
                                        GLenum attachment) {
    if (attachment >= GL_COLOR_ATTACHMENT0 && attachment <= GL_COLOR_ATTACHMENT15)
        color_attachments.emplace_back(attachment);
    attachments.emplace_back(attachment);
    attach_textures[attachment].createTexture(tex_image, params);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, attach_textures[attachment].textureId());
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, attachment, attach_textures[attachment].textureId(), 0);
    return *this;
}

FrameBuffer &FrameBuffer::attachRenderBuffer(GLenum internalformat, GLenum attachment) {
    attach_renderbuffer[attachment].createRenderbuffer(_width, _height, internalformat);
    VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, attachment, GL_RENDERBUFFER,
                                                  attach_renderbuffer[attachment].renderbufferId());
    return *this;
}

FrameBuffer &FrameBuffer::build() {
    utils::println("color attach size={}", color_attachments.size());
    for (auto &attach : color_attachments) {
        utils::println("color attach={}", attach);
    }
    if (color_attachments.size() > 0)
        glDrawBuffers(color_attachments.size(), color_attachments.data());
    if (VernonOpenGLBackend.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        VLogging.getLogger("FrameBuffer").VError("ERROR::FRAMEBUFFER:: Framebuffer is not complete!\n");
        _complete = false;
        return *this;
    }
    _complete = true;
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, 0);
    utils::DeviceResource<FrameBuffer>::instance().increaseRef(framebuffer_id);
    return *this;
}

FrameBuffer::FrameBuffer(const FrameBuffer &framebuffer) : _complete(false) { *this = framebuffer; }

FrameBuffer &FrameBuffer::operator=(const FrameBuffer &framebuffer) {
    if (_complete)
        utils::DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id);
    _width = framebuffer._width;
    _height = framebuffer._height;
    _complete = framebuffer._complete;
    attach_renderbuffer = framebuffer.attach_renderbuffer;
    attach_textures = framebuffer.attach_textures;
    framebuffer_id = framebuffer.framebuffer_id;
    attachments = framebuffer.attachments;
    color_attachments = framebuffer.color_attachments;
    if (_complete)
        utils::DeviceResource<FrameBuffer>::instance().increaseRef(framebuffer_id);
    return *this;
}

void FrameBuffer::resize(int width, int height) {
    // no need to recreate framebuffer
    if (_width == width && _height == height)
        return;
    _width = width;
    _height = height;
    // decrease old resource id
    if (_complete)
        utils::DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id);

    std::vector<GLenum> copy_attachments = attachments;
    attachments.clear();
    color_attachments.clear();

    VernonOpenGLBackend.glGenFramebuffers(1, &framebuffer_id);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id);
    for (auto &attach : copy_attachments) {
        const Texture2D &texture = attach_textures[attach];
        GLTexImage2D tex_image = texture.texImage();
        const std::vector<GLTextureParameter> &params = texture.texParameters();
        tex_image.size = {_width, _height};
        attachTexture(tex_image, params, attach);
    }
    for (auto &renderbuffer : attach_renderbuffer) {
        attachRenderBuffer(renderbuffer.second.internalFormat(), renderbuffer.first);
    }
    build();
}

void FrameBuffer::releaseResource(GLuint framebuffer_id) {
    VernonOpenGLBackend.glDeleteFramebuffers(1, &framebuffer_id);
}

void FrameBuffer::bind() const { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id); }

void FrameBuffer::bindWithTexture(const Texture2D &texture, GLenum attachment) const {
    bind();
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, attachment, texture.textureId(), 0);
}

void FrameBuffer::unbind() const { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, 0); }

FrameBuffer::~FrameBuffer() { utils::DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id); }

cv::Mat captureFrameBuffer(const FrameBuffer &framebuffer) {
    framebuffer.bind();
    int width = framebuffer.width();
    int height = framebuffer.height();
    cv::Mat img(height, width, CV_8UC4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, img.data);
    framebuffer.unbind();
    cv::flip(img, img, 0);
    return img;
}

cv::Mat captureDefaultFrameBuffer(int width, int height) {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    cv::Mat img(height, width, CV_8UC4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, img.data);
    cv::flip(img, img, 0);
    return img;
}

} // namespace render
} // namespace vernon