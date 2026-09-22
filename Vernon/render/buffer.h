#ifndef VERNON_RENDER_BUFFER_H
#define VERNON_RENDER_BUFFER_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "utils/types.h"

#include <VernonRHI.h>

#include <memory>
#include <unordered_map>

namespace vernon::render {

using geometry::VertexAttrTag;

enum class GPUBufferTarget : u8 { StreamBuffer, IndexBuffer, TextureBuffer };

class GPUBufferObject {
public:
    bool valid() const;
    void bind() const;
    void unbind() const;

    virtual ~GPUBufferObject();

    u32 getBufferId() const;
    VernonRhiBuffer bufferHandle() const;
    usize byteSize() const { return buffer_bytes_; }

protected:
    explicit GPUBufferObject(GPUBufferTarget target);
    GPUBufferObject(const GPUBufferObject &buffer);
    GPUBufferObject(GPUBufferObject &&buffer) noexcept;
    GPUBufferObject &operator=(const GPUBufferObject &buffer);
    GPUBufferObject &operator=(GPUBufferObject &&buffer) noexcept;

    void releaseBuffer();
    void initBufferObject(usize bytes, const void *src, bool dynamic);
    void orphanAndUpload(usize bytes, usize offset, const void *src);

private:
    struct Resource;
    std::shared_ptr<Resource> resource_;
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
    const void *base_ptr{nullptr};
    i32 divisor{0};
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

class TextureBufferObject : public GPUBufferObject {
public:
    TextureBufferObject();
    TextureBufferObject(const TextureBufferObject &other);
    TextureBufferObject(TextureBufferObject &&other) noexcept;
    TextureBufferObject &operator=(const TextureBufferObject &other);
    TextureBufferObject &operator=(TextureBufferObject &&other) noexcept;

    void createBuffer(usize byte_size, const void *data = nullptr);
    void updateData(const void *data, usize bytes);
    void releaseTextureBuffer();
    ~TextureBufferObject() = default;
};

} // namespace vernon::render

#endif
