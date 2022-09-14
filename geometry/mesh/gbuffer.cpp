#include "gbuffer.h"
using namespace std;

namespace Vernon {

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

GBufferStatus GBuffer::prepareGBufferTexture(GLuint &frameBufferID, int width,
                                             int height) {
    //    GLint qt_buffer;
    //    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &qt_buffer);
    glGenFramebuffers(1, &frameBufferID);
    glBindFramebuffer(GL_FRAMEBUFFER, frameBufferID);
    frameBuffers.emplace_back(frameBufferID);
    // diffuse texture
    glGenTextures(1, &diffuseTextureID);
    glBindTexture(GL_TEXTURE_2D, diffuseTextureID);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA,
                 GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, diffuseTextureID,
                         0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT0);
    activeTextureID.emplace_back(diffuseTextureID);
    // depth texture
    glGenTextures(1, &depthTextureID);
    glBindTexture(GL_TEXTURE_2D, depthTextureID);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA,
                 GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, depthTextureID,
                         0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT1);
    activeTextureID.emplace_back(depthTextureID);
    // normal texture
    glGenTextures(1, &normalTextureID);
    glBindTexture(GL_TEXTURE_2D, normalTextureID);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA,
                 GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT2, normalTextureID,
                         0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT2);
    activeTextureID.emplace_back(normalTextureID);
    // shadow texture
    glGenTextures(1, &shadowTextureID);
    glBindTexture(GL_TEXTURE_2D, shadowTextureID);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA,
                 GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT3, shadowTextureID,
                         0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT3);
    activeTextureID.emplace_back(shadowTextureID);
    // position texture
    glGenTextures(1, &posTextureID);
    glBindTexture(GL_TEXTURE_2D, posTextureID);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA,
                 GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT4, posTextureID, 0);
    tex_attach.emplace_back(GL_COLOR_ATTACHMENT4);
    activeTextureID.emplace_back(posTextureID);
    // draw buffers
    glDrawBuffers(tex_attach.size(), tex_attach.data());
    GLuint rboDepth;
    glGenRenderbuffers(1, &rboDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                              GL_RENDERBUFFER, rboDepth);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        cerr << "framebuffer not complete" << endl;
        release();
        return GBufferFail;
    }
    return GBufferSuccess;
}

void GBuffer::release() {
    glDeleteBuffers(tex_attach.size(), tex_attach.data());
    glDeleteTextures(activeTextureID.size(), activeTextureID.data());
    glDeleteFramebuffers(frameBuffers.size(), frameBuffers.data());
    activeTextureID.clear();
}

}
