#ifndef GBUFFER_H
#define GBUFFER_H

#include "render/texture.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>

namespace Vernon {
namespace Render {

#define DIFFUSE_TEXTURE 0x00001
#define DEPTH_TEXTURE 0x00010
#define NORMAL_TEXTURE 0x00100
#define SHADOW_TEXTURE 0x01000
#define POS_TEXTURE 0x10000

enum GBufferStatus { GBufferSuccess, GBufferFail };
class GBuffer {
public:
    GBuffer();
    GBuffer(const GBuffer &buffer);
    GBuffer &operator=(const GBuffer &buffer);
    GBufferStatus prepareGBufferTexture(GLuint &frameBufferID, int width, int height);
    void release();
    Texture2D texture;
    GLuint normalTextureID;
    GLuint diffuseTextureID;
    GLuint shadowTextureID;
    GLuint depthTextureID;
    GLuint posTextureID;
    // render buffer object
    GLuint rboDepth;
    std::vector<GLuint> activeTextureID;
    std::vector<GLenum> tex_attach;
    std::vector<GLuint> frameBuffers;
};

} // namespace Render
} // namespace Vernon

#endif
