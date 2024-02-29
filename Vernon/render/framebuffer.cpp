#include "framebuffer.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

FrameBuffer::FrameBuffer(int width, int height) {
    VernonOpenGLBackend.glGenFramebuffers(1, &framebuffer_id);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id);

    VernonOpenGLBackend.glGenTextures(1, &texture_id);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, texture_id);
    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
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
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, 0);
    VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, 0);
}

void FrameBuffer::resize(int width, int height) {
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, texture_id);
    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, texture_id, 0);

    VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, renderbuffer_id);
    VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
    VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                                                  renderbuffer_id);
}

void FrameBuffer::deleteBuffer() {
    VernonOpenGLBackend.glDeleteRenderbuffers(1, &renderbuffer_id);
    VernonOpenGLBackend.glDeleteFramebuffers(1, &framebuffer_id);
}

void FrameBuffer::bind() { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_id); }

void FrameBuffer::unbind() { VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, 0); }

FrameBuffer::~FrameBuffer() { deleteBuffer(); }

} // namespace Render
} // namespace Vernon