#ifndef GBUFFER_H
#define GBUFFER_H

#include "texture.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>

#define NORMAL_TEXTURE 0x00001
#define DIFFUSE_TEXTURE 0x00010
#define SHADOW_TEXTURE 0x00100
#define DEPTH_TEXTURE 0x01000
#define POS_TEXTURE 0x10000

enum GBufferStatus { GBufferSuccess, GBufferFail };
class GBuffer {
public:
    GBuffer();
    GBufferStatus prepareGBufferTexture(GLuint &frameBufferID, int width,
                                        int height, unsigned tex_type);
    void release();
    Texture texture;
    GLuint normalTextureID;
    GLuint diffuseTextureID;
    GLuint shadowTextureID;
    GLuint depthTextureID;
    GLuint posTextureID;
    std::vector<GLuint> activeTextureID;
    std::vector<GLuint> frameBuffers;
};

#endif
