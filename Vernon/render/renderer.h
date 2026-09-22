#ifndef VERNON_RENDERER_H
#define VERNON_RENDERER_H

#include "render/buffer.h"
#include "render/material/material.h"
#include "scene/component/primitive.h"
#include "utils/event.h"
#include "utils/resource.h"
#include <VernonRHI.h>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon::render {

class BoneBuffer;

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

// ---------------------------------------------------------------------------
// Instance key: GPU-level generalization for auto-instancing.
// Defined at the buffer level so that any renderer (mesh, collider, gizmo)
// can produce unified batch data regardless of its internal data model.
// ---------------------------------------------------------------------------

struct InstanceKey {
    ShaderFeatureSet features;
    const Material *material{nullptr};
    const StreamBuffers *stream_buffers{nullptr};
    const IndexBufferObject *index_buffer{nullptr};
    const BoneBuffer *bone_buffer{nullptr};

    bool operator==(const InstanceKey &other) const {
        return features == other.features && material == other.material && stream_buffers == other.stream_buffers &&
               index_buffer == other.index_buffer && bone_buffer == other.bone_buffer;
    }
    bool operator!=(const InstanceKey &other) const { return !(*this == other); }

    struct Hash {
        size_t operator()(const InstanceKey &k) const {
            size_t h = k.features.hash();
            hashCombine(h, k.material);
            hashCombine(h, k.stream_buffers);
            hashCombine(h, k.index_buffer);
            hashCombine(h, k.bone_buffer);
            return h;
        }
    };
};

struct MeshRenderBatch {
    InstanceKey key;
    DrawMode draw_mode{DrawMode::Triangles};
    std::unordered_set<const Primitive3f *> components;
};

// Output from MeshPreProcessor to RenderPass
struct DrawBatch {
    InstanceKey key;
    DrawMode draw_mode{DrawMode::Triangles};
    RenderCommandEmitter *emitter{nullptr};
    const std::vector<StreamBufferObject> *instance_bos{nullptr};
    u32 instance_count{1};
};

// ---------------------------------------------------------------------------
// Events: Renderer → PreProcessor communication
// ---------------------------------------------------------------------------

struct BatchAdded {
    InstanceKey key;
    DrawMode draw_mode{DrawMode::Triangles};
    const Primitive3f *comp{nullptr};
};

struct BatchRemoved {
    InstanceKey key;
    const Primitive3f *comp{nullptr};
};

struct BatchRemovedAll {
    const Primitive3f *comp{nullptr};
};

struct BuffersInvalidated {
    InstanceKey key;
};

// ---------------------------------------------------------------------------
// Renderer base class (Layer 1 interface)
// ---------------------------------------------------------------------------

enum class DataCategory : u8 {
    None,
    Mesh,
};

struct BatchView {
    const void *data{nullptr};
    usize count{0};
};

class Renderer : public utils::EventBundle {
public:
    virtual DataCategory category() const;
    virtual BatchView collect();
    virtual ~Renderer() = default;

protected:
    Renderer() = default;
};

} // namespace vernon::render

#endif