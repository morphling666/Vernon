#ifndef VERNON_RENDERER_H
#define VERNON_RENDERER_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "render/framebuffer.h"
#include "utils/event.h"
#include <unordered_map>
#include <unordered_set>

using vernon::geometry::VertexAttrTag;

namespace vernon::render {

/// TODO: current mode is from OpenGL3.3, should consider vulkan, dx in the future
enum class DrawMode : u8 {
    Points,
    LineStrip,
    LineLoop,
    Lines,
    LineStripAdjacency,
    LinesAdjacency,
    TriangleStrip,
    TriangleFan,
    Triangles,
    TriangleStripAdjacency,
    TrianglesAdjacency,
    Patches
};

enum class GPUBufferTarget : u8 { StreamBuffer, IndexBuffer };

/// \brief base class of vertex buffer object and element buffer object
class GPUBufferObject : public utils::DeviceResource<GPUBufferObject> {
    using BaseType = utils::DeviceResource<GPUBufferObject>;

public:
    bool valid() const;
    void bind() const;
    void unbind() const;

    static void releaseResource(u32 id);
    virtual ~GPUBufferObject();

protected:
    GPUBufferObject(GPUBufferTarget target);
    GPUBufferObject(const GPUBufferObject &buffer);
    GPUBufferObject(GPUBufferObject &&buffer) noexcept;
    GPUBufferObject &operator=(const GPUBufferObject &buffer);
    GPUBufferObject &operator=(GPUBufferObject &&buffer) noexcept;

    void releaseBuffer();
    void initBufferObject(GLenum target, usize bytes, const void *src, bool dynamic);
    // orphan + map + memcpy + unmap (fast path for GL3.3)
    void orphanAndUpload(usize bytes, usize offset, const void *src);

    u32 getBufferId() const;

private:
    u32 id_{0};
    usize buffer_bytes_{0};
    GPUBufferTarget target_;
};
struct AttributeLayout {
    usize attributeBytes() const { return stride * count; }
    u32 stride{0};
    u32 count{0};
    std::unordered_map<VertexAttrTag, u32> attr_offset;
};

struct AttributeStream {

    AttributeLayout layout;
    // data base ptr
    const void *base_ptr{nullptr};
    // 0 is vertex, 1 is instance
    i32 divisor{0};
    // buffer will be runtime updated
    bool dynamic{false};
};

class StreamBufferObject : public GPUBufferObject {
public:
    StreamBufferObject();
    StreamBufferObject(const StreamBufferObject &buffer);
    StreamBufferObject(StreamBufferObject &&buffer) noexcept;
    StreamBufferObject &operator=(const StreamBufferObject &buffer);
    StreamBufferObject &operator=(StreamBufferObject &&buffer) noexcept;

    const AttributeStream &streamBuffer() const;

    void createStreamBuffer(const AttributeStream &stream);
    void updateStreamBuffer(const void *start_ptr, usize bytes);
    void releaseStreamBuffer();
    ~StreamBufferObject() = default;

private:
    AttributeStream stream_;
};

struct IndexBuffer {
    const void *base_ptr{nullptr};
    usize index_count{0};
    bool dynamic{false};
};

/// \brief index buffer
class IndexBufferObject : public GPUBufferObject {
public:
    IndexBufferObject();
    IndexBufferObject(const IndexBufferObject &buffer);
    IndexBufferObject(IndexBufferObject &&buffer) noexcept;
    IndexBufferObject &operator=(const IndexBufferObject &buffer);
    IndexBufferObject &operator=(IndexBufferObject &&buffer) noexcept;
    void createIndexBuffer(const IndexBuffer &index_buffer);

    const IndexBuffer &indexBuffer() const;

    void updateIndexBuffer(const void *start_ptr, usize bytes);
    void releaseIndexBuffer();
    ~IndexBufferObject() = default;

private:
    IndexBuffer index_buffer_;
};

struct ShaderInput {
    VertexAttrTag key;
    i32 location{0};
    i32 count{1};
};

class GPUVertexArrayObject : public utils::DeviceResource<GPUVertexArrayObject> {
    using BaseType = utils::DeviceResource<GPUVertexArrayObject>;

public:
    GPUVertexArrayObject() = default;
    GPUVertexArrayObject(const GPUVertexArrayObject &array);
    GPUVertexArrayObject(GPUVertexArrayObject &&array) noexcept;
    GPUVertexArrayObject &operator=(const GPUVertexArrayObject &array);
    GPUVertexArrayObject &operator=(GPUVertexArrayObject &&array) noexcept;

    void createArray(const IndexBufferObject &ebo, const std::vector<ShaderInput> &inputs,
                     const std::unordered_map<VertexAttrTag, StreamBufferObject> &vbos);

    bool valid() const;
    void bind() const;
    void unbind() const;

    static void releaseResource(u32 id);
    ~GPUVertexArrayObject();

private:
    void releaseBuffer();

    u32 id_{0};
};

struct AttrStreamHandle {
    u32 index{0};
    u32 version{0};
};

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    AttrStreamHandle addStreamBuffer(const StreamBufferObject &buffer);

    void removeStreamBuffer(const AttrStreamHandle &h);

    void setIndexBuffer(const IndexBufferObject &buffer);

    /// \brief create and bind VAO on stream, auto calc localtion in sequence
    void bindVertexAttrs(u32 prog_id, const std::vector<ShaderInput> &inputs);

    void drawCall(DrawMode mode, int instance_count = 1);

    bool valid(const AttrStreamHandle &h) const;

    bool empty() const;
    void clear();

    ~RenderCommandEmitter();

private:
    struct StreamRecord {
        const StreamBufferObject *buffer{nullptr};
        u32 version{0};
        bool alive{false};
    };
    // vbos
    std::vector<StreamRecord> streams_;
    // index buffer
    const IndexBufferObject *ebo_{nullptr};
    std::unordered_map<VertexAttrTag, AttrStreamHandle> attr_to_stream_;
    std::unordered_map<u32, GPUVertexArrayObject> vaos_;
    std::vector<u32> free_list_;
};

using StreamBuffers = std::unordered_map<VertexAttrTag, StreamBufferObject>;

struct RenderCommand {
    StreamBuffers stream_buffers_;
    IndexBufferObject index_buffer_;
    i32 instance_count{1};
};

class RenderCommandQueue {
public:
    void enqueue(RenderCommand cmd) {
        // cmds_[cmd.key()].emplace_back(std::move(cmd));
    }

private:
    // std::unordered_map<RenderKey, std::vector<RenderCommand>> cmds_;
};

class Renderer : public utils::EventBundle {
public:
    virtual void collect(RenderCommandQueue &queue) {}

protected:
    Renderer() = default;
};

// struct RenderContext {
//     FrameBuffer current_framebuffer;
//     PipelineConfig config;
// };

// class RenderPassNew {
// public:
//     void submit(Renderer *renderer) { renderer->collect(queue_); }
//     void render(RenderContext &ctx) {}

// private:
//     RenderCommandQueue queue_;
// };

// void render() {
//     for (auto renderer : scene->getRenderers()) {
//         if (renderer->support(pass)) {
//             renderer->collect(pass);
//         }
//         shadow_pass->render();
//     }
// }

} // namespace vernon::render

#endif