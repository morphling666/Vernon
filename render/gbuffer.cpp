#include "gbuffer.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

GBuffer::GBuffer() {}

GBuffer::GBuffer(const GBuffer &buffer) {
    normalTextureID = buffer.normalTextureID;
    diffuseTextureID = buffer.diffuseTextureID;
    shadowTextureID = buffer.shadowTextureID;
    depthTextureID = buffer.depthTextureID;
    posTextureID = buffer.posTextureID;
}

GBuffer &GBuffer::operator=(const GBuffer &buffer) {
    normalTextureID = buffer.normalTextureID;
    diffuseTextureID = buffer.diffuseTextureID;
    shadowTextureID = buffer.shadowTextureID;
    depthTextureID = buffer.depthTextureID;
    posTextureID = buffer.posTextureID;
    return *this;
}

GBufferStatus GBuffer::prepareGBufferTexture(GLuint &frameBufferID, int width, int height) {
    //    GLint qt_buffer;
    //    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &qt_buffer);
    VernonOpenGLBackend.glGenFramebuffers(1, &frameBufferID);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, frameBufferID);
    frameBuffers.emplace_back(frameBufferID);
    // diffuse texture
    VernonOpenGLBackend.glGenTextures(1, &diffuseTextureID);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, diffuseTextureID);

    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, 0);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, diffuseTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT0);
    activeTextureID.emplace_back(diffuseTextureID);
    // depth texture
    VernonOpenGLBackend.glGenTextures(1, &depthTextureID);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, depthTextureID);

    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, 0);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, depthTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT1);
    activeTextureID.emplace_back(depthTextureID);
    // normal texture
    VernonOpenGLBackend.glGenTextures(1, &normalTextureID);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, normalTextureID);

    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, 0);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT2, normalTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT2);
    activeTextureID.emplace_back(normalTextureID);
    // shadow texture
    VernonOpenGLBackend.glGenTextures(1, &shadowTextureID);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, shadowTextureID);
    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, 0);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT3, shadowTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT3);
    activeTextureID.emplace_back(shadowTextureID);
    // position texture
    VernonOpenGLBackend.glGenTextures(1, &posTextureID);
    VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, posTextureID);

    VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, 0);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT4, posTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT4);
    activeTextureID.emplace_back(posTextureID);
    // draw buffers
    VernonOpenGLBackend.glDrawBuffers(tex_attach.size(), tex_attach.data());

    VernonOpenGLBackend.glGenRenderbuffers(1, &rboDepth);
    VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, width, height);
    VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rboDepth);
    if (VernonOpenGLBackend.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        VernonLogging.getLogger("GBuffer").VWarning("framebuffer not complete");
        release();
        return GBufferFail;
    }
    return GBufferSuccess;
}

void GBuffer::release() {
    VernonOpenGLBackend.glDeleteBuffers(tex_attach.size(), tex_attach.data());
    VernonOpenGLBackend.glDeleteRenderbuffers(1, &rboDepth);
    VernonOpenGLBackend.glDeleteTextures(activeTextureID.size(), activeTextureID.data());
    VernonOpenGLBackend.glDeleteFramebuffers(frameBuffers.size(), frameBuffers.data());
    activeTextureID.clear();
}

} // namespace Render
} // namespace Vernon
