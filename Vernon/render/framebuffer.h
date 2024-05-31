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
    static void releaseResource(GLuint renderbuffer_id);
};
class FrameBuffer {
public:
    FrameBuffer(int width = 1280, int height = 960);
    FrameBuffer(const FrameBuffer &framebuffer);
    FrameBuffer &operator=(const FrameBuffer &framebuffer);
    void resize(int width, int height);
    int width() const { return _width; }
    int height() const { return _height; }
    const Texture2D &texture() const { return _texture; }
    GLuint framebufferId() const { return framebuffer_id; }
    static void releaseResource(GLuint framebuffer_id);
    void bind();
    void unbind();
    ~FrameBuffer();

protected:
    void createFramebuffer(int width, int height);
    int _width;
    int _height;
    Texture2D _texture;
    GLuint framebuffer_id;
    GLuint renderbuffer_id;
};

} // namespace Render
} // namespace Vernon

#endif