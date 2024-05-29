#include "framebuffer.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

void RenderBuffer::releaseResource(GLuint renderbuffer_id) {
    VernonOpenGLBackend.glDeleteRenderbuffers(1, &renderbuffer_id);
}

FrameBuffer::FrameBuffer(int width, int height) { createFramebuffer(width, height); }

void FrameBuffer::createFramebuffer(int width, int height) {
    _width = width;
    _height = height;
    VernonOpenGLBackend.glGenFramebuffers(1, &framebuffer_id);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id);

    VernonOpenGLBackend.glGenTextures(1, &texture_id);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, texture_id);
    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, texture_id, 0);

    VernonOpenGLBackend.glGenRenderbuffers(1, &renderbuffer_id);
    VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, renderbuffer_id);
    VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
    VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                                                  renderbuffer_id);

    if (VernonOpenGLBackend.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        VLogging.getLogger("FrameBuffer").VError("ERROR::FRAMEBUFFER:: Framebuffer is not complete!\n");
        return;
    }

    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, 0);
    // VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, 0);
    // VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, 0);
    DeviceResource<FrameBuffer>::instance().increaseRef(texture_id);
    DeviceResource<FrameBuffer>::instance().increaseRef(renderbuffer_id);
    DeviceResource<FrameBuffer>::instance().increaseRef(framebuffer_id);
}

FrameBuffer::FrameBuffer(const FrameBuffer &framebuffer) { *this = framebuffer; }

FrameBuffer &FrameBuffer::operator=(const FrameBuffer &framebuffer) {
    DeviceResource<Texture2D>::instance().decreaseRef(texture_id);
    DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id);
    DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id);
    _width = framebuffer._width;
    _height = framebuffer._height;
    texture_id = framebuffer.texture_id;
    renderbuffer_id = framebuffer.renderbuffer_id;
    framebuffer_id = framebuffer.framebuffer_id;
    DeviceResource<FrameBuffer>::instance().increaseRef(texture_id);
    DeviceResource<FrameBuffer>::instance().increaseRef(renderbuffer_id);
    DeviceResource<FrameBuffer>::instance().increaseRef(framebuffer_id);
    return *this;
}

void FrameBuffer::resize(int width, int height) {
    // no need to recreate framebuffer
    if (_width == width && _height == height)
        return;
    // decrease old resource id
    DeviceResource<Texture2D>::instance().decreaseRef(texture_id);
    DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id);
    DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id);
    createFramebuffer(width, height);
}

void FrameBuffer::releaseResource(GLuint framebuffer_id) {
    VernonOpenGLBackend.glDeleteFramebuffers(1, &framebuffer_id);
}

void FrameBuffer::bind() { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id); }

void FrameBuffer::unbind() { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, 0); }

FrameBuffer::~FrameBuffer() {
    DeviceResource<Texture2D>::instance().decreaseRef(texture_id);
    DeviceResource<RenderBuffer>::instance().decreaseRef(renderbuffer_id);
    DeviceResource<FrameBuffer>::instance().decreaseRef(framebuffer_id);
}

} // namespace Render
} // namespace Vernon