#include "gbuffer.h"
using namespace std;

GBuffer::GBuffer() {}

GBufferStatus GBuffer::prepareGBufferTexture(GLuint &frameBufferID, int width,
                                             int height, unsigned tex_type) {
    //    GLint qt_buffer;
    //    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &qt_buffer);
    glGenFramebuffers(1, &frameBufferID);
    glBindFramebuffer(GL_FRAMEBUFFER, frameBufferID);
    frameBuffers.emplace_back(frameBufferID);
    vector<GLenum> tex_attach;
    if (tex_type & NORMAL_TEXTURE) {
        glGenTextures(1, &normalTextureID);
        glBindTexture(GL_TEXTURE_2D, normalTextureID);

        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA,
                     GL_UNSIGNED_BYTE, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                             normalTextureID, 0);
        tex_attach.emplace_back(GL_COLOR_ATTACHMENT0);
        activeTextureID.emplace_back(normalTextureID);
    }
    if (tex_type & DIFFUSE_TEXTURE) {
        glGenTextures(1, &diffuseTextureID);
        glBindTexture(GL_TEXTURE_2D, diffuseTextureID);

        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA,
                     GL_UNSIGNED_BYTE, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1,
                             diffuseTextureID, 0);
        tex_attach.emplace_back(GL_COLOR_ATTACHMENT1);
        activeTextureID.emplace_back(diffuseTextureID);
    }
    if (tex_type & SHADOW_TEXTURE) {
        glGenTextures(1, &shadowTextureID);
        glBindTexture(GL_TEXTURE_2D, shadowTextureID);

        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, width, height, 0,
                     GL_DEPTH_COMPONENT, GL_FLOAT, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                             shadowTextureID, 0);
        activeTextureID.emplace_back(shadowTextureID);
    }
    if (tex_type & DEPTH_TEXTURE) {
        glGenTextures(1, &depthTextureID);
        glBindTexture(GL_TEXTURE_2D, depthTextureID);

        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA,
                     GL_UNSIGNED_BYTE, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT2,
                             depthTextureID, 0);
        tex_attach.emplace_back(GL_COLOR_ATTACHMENT2);
        activeTextureID.emplace_back(depthTextureID);
    }
    if (tex_type & POS_TEXTURE) {
        glGenTextures(1, &posTextureID);
        glBindTexture(GL_TEXTURE_2D, posTextureID);

        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA,
                     GL_UNSIGNED_BYTE, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT3, posTextureID,
                             0);
        tex_attach.emplace_back(GL_COLOR_ATTACHMENT3);
        activeTextureID.emplace_back(posTextureID);
    }
    if (tex_attach.size())
        glDrawBuffers(tex_attach.size(), tex_attach.data());
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        cerr << "framebuffer not complete" << endl;
        // glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);
        return GBufferFail;
    }
    // glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);
    return GBufferSuccess;
}

void GBuffer::release() {
    glDeleteBuffers(activeTextureID.size(), activeTextureID.data());
    glDeleteFramebuffers(frameBuffers.size(), frameBuffers.data());
    activeTextureID.clear();
}
