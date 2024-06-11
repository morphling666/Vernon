#ifndef FRAMEBUFFER_H
#define FRAMEBUFFER_H

#include "texture.h"

namespace Vernon {
namespace Render {

template <typename T> class DeviceResource {
public:
    static DeviceResource &instance() {
        static DeviceResource resource;
        return resource;
    }
    void increaseRef(GLuint resource_id) {
        if (!resource_refcount.count(resource_id))
            resource_refcount[resource_id] = 0;
        ++resource_refcount[resource_id];
    }
    void decreaseRef(GLuint resource_id) {
        if (resource_refcount.count(resource_id)) {
            resource_refcount[resource_id] -= 1;
            if (!resource_refcount[resource_id]) {
                T::releaseResource(resource_id);
                resource_refcount.erase(resource_id);
            }
        }
    }
    void releaseAllResource() {
        for (auto it = resource_refcount.begin(); it != resource_refcount.end(); ++it) {
            T::releaseResource(it->first);
        }
    }
    ~DeviceResource() { releaseAllResource(); }

protected:
    std::unordered_map<GLuint, int> resource_refcount;
};

class RenderBuffer {
public:
    RenderBuffer();
    RenderBuffer(const RenderBuffer &renderbuffer);
    RenderBuffer &operator=(const RenderBuffer &renderbuffer);
    void createRenderbuffer(int width, int height, GLenum internalformat);
    GLuint renderbufferId() const { return renderbuffer_id.value(); }
    GLenum internalFormat() const { return _internalformat; }
    static void releaseResource(GLuint renderbuffer_id);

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
    FrameBuffer &attachRenderBuffer(GLenum internalformat, GLenum attachment);
    /// \breif complete framebuffer
    FrameBuffer &build();

    void resize(int width, int height);
    int width() const { return _width; }
    int height() const { return _height; }
    const Texture2D &texture(GLenum attachment) const { return attach_textures.at(attachment); }
    GLuint framebufferId() const { return framebuffer_id; }
    static void releaseResource(GLuint framebuffer_id);
    void bind();
    void unbind();
    ~FrameBuffer();

protected:
    bool _complete;
    int _width;
    int _height;
    GLuint framebuffer_id;
    std::unordered_map<GLenum, Texture2D> attach_textures;
    std::unordered_map<GLenum, RenderBuffer> attach_renderbuffer;
};

} // namespace Render
} // namespace Vernon

#endif