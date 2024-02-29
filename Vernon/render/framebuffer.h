#ifndef FRAMEBUFFER_H
#define FRAMEBUFFER_H

#include "texture.h"

namespace Vernon {
namespace Render {

class FrameBuffer {
public:
    FrameBuffer(int width, int height);
    void resize(int width, int height);
    const GLuint &texture() const { return texture_id; }
    const GLuint &framebuffer() const { return framebuffer_id; }
    void bind();
    void unbind();
    ~FrameBuffer();

protected:
    void deleteBuffer();
    GLuint texture_id;
    GLuint framebuffer_id;
    GLuint renderbuffer_id;
};

} // namespace Render
} // namespace Vernon

#endif