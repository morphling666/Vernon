#include "renderer.h"

#include "backends/OpenGL/opengl_impl.h"

#include "backends/runtime.h"

namespace vernon::render {

const GLenum gl_modes[] = {GL_POINTS,
                           GL_LINE_STRIP,
                           GL_LINE_LOOP,
                           GL_LINES,
                           GL_LINE_STRIP_ADJACENCY,
                           GL_LINES_ADJACENCY,
                           GL_TRIANGLE_STRIP,
                           GL_TRIANGLE_FAN,
                           GL_TRIANGLES,
                           GL_TRIANGLE_STRIP_ADJACENCY,
                           GL_TRIANGLES_ADJACENCY,
                           GL_PATCHES};

const GLenum gl_buffer_target[] = {GL_ARRAY_BUFFER, GL_ELEMENT_ARRAY_BUFFER, GL_TEXTURE_BUFFER};

struct GPUBufferObject::Resource {
    VernonRhiDevice device{};
    VernonRhiBuffer buffer{};

    ~Resource() {
        if (buffer.index != VERNON_RHI_INVALID_HANDLE_INDEX) {
            (void)vernonRhiDeviceDestroyBuffer(device, buffer);
        }
    }
};

namespace {

std::string rhiBufferError(VernonRhiDevice device, const char *fallback) {
    const VernonStringView error = vernonRhiDeviceGetLastError(device);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

u32 nativeBufferName(const GPUBufferObject &buffer) {
    if (!buffer.valid()) {
        return 0;
    }
    void *native = nullptr;
    const VernonRhiDevice device = backend::Runtime::rhiDevice();
    if (vernonRhiDeviceGetBufferNativeHandle(device, buffer.bufferHandle(), &native) != VERNON_RHI_STATUS_OK) {
        utils::raw_panic(rhiBufferError(device, "VernonRHI failed to query an OpenGL buffer handle"));
    }
    return static_cast<u32>(reinterpret_cast<uintptr_t>(native));
}

} // namespace

GPUBufferObject::GPUBufferObject(GPUBufferTarget target) : target_(target) {}

GPUBufferObject::GPUBufferObject(const GPUBufferObject &buffer) : target_(buffer.target_) { *this = buffer; }

GPUBufferObject::GPUBufferObject(GPUBufferObject &&buffer) noexcept : target_(buffer.target_) {
    *this = std::move(buffer);
}

GPUBufferObject &GPUBufferObject::operator=(const GPUBufferObject &buffer) {
    resource_ = buffer.resource_;
    buffer_bytes_ = buffer.buffer_bytes_;
    target_ = buffer.target_;
    return *this;
}

GPUBufferObject &GPUBufferObject::operator=(GPUBufferObject &&buffer) noexcept {
    resource_ = std::move(buffer.resource_);
    buffer_bytes_ = buffer.buffer_bytes_;
    target_ = buffer.target_;
    buffer.buffer_bytes_ = 0;
    return *this;
}

bool GPUBufferObject::valid() const {
    return resource_ != nullptr && vernonRhiDeviceIsBufferValid(resource_->device, resource_->buffer) != 0;
}

void GPUBufferObject::bind() const {
    if (valid()) {
        glBindBuffer(gl_buffer_target[static_cast<u32>(target_)], nativeBufferName(*this));
    }
}

void GPUBufferObject::unbind() const { glBindBuffer(gl_buffer_target[static_cast<u32>(target_)], 0); }

GPUBufferObject::~GPUBufferObject() { releaseBuffer(); }

void GPUBufferObject::releaseBuffer() {
    resource_.reset();
    buffer_bytes_ = 0;
}

void GPUBufferObject::initBufferObject(usize bytes, const void *src, bool) {
    if (bytes == 0) {
        utils::raw_panic("VernonRHI buffer size must be non-zero");
    }
    if (!valid() || bytes != buffer_bytes_) {
        const VernonRhiDevice device = backend::Runtime::rhiDevice();
        VernonRhiBufferDescriptor descriptor{};
        descriptor.struct_size = sizeof(descriptor);
        descriptor.size = bytes;
        descriptor.alignment = alignof(std::max_align_t);
        descriptor.usage =
            VERNON_RHI_BUFFER_TRANSFER_SOURCE | VERNON_RHI_BUFFER_TRANSFER_DESTINATION | VERNON_RHI_BUFFER_STORAGE;
        if (target_ == GPUBufferTarget::StreamBuffer) {
            descriptor.usage |= VERNON_RHI_BUFFER_VERTEX;
        } else if (target_ == GPUBufferTarget::IndexBuffer) {
            descriptor.usage |= VERNON_RHI_BUFFER_INDEX;
        }
        descriptor.memory_class = VERNON_RHI_MEMORY_DEVICE;
        auto resource = std::make_shared<Resource>();
        resource->device = device;
        resource->buffer = {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
        if (vernonRhiDeviceCreateBuffer(device, &descriptor, &resource->buffer) != VERNON_RHI_STATUS_OK) {
            utils::raw_panic(rhiBufferError(device, "VernonRHI failed to create a buffer"));
        }
        resource_ = std::move(resource);
        buffer_bytes_ = bytes;
    }
    if (src != nullptr &&
        vernonRhiDeviceUploadBuffer(resource_->device, resource_->buffer, 0, src, bytes) != VERNON_RHI_STATUS_OK) {
        utils::raw_panic(rhiBufferError(resource_->device, "VernonRHI failed to upload a buffer"));
    }
}

void GPUBufferObject::orphanAndUpload(usize bytes, usize offset, const void *src) {
    if (!valid() || src == nullptr || offset > buffer_bytes_ || bytes > buffer_bytes_ - offset) {
        return;
    }
    if (vernonRhiDeviceUploadBuffer(resource_->device, resource_->buffer, offset, src, bytes) != VERNON_RHI_STATUS_OK) {
        utils::raw_panic(rhiBufferError(resource_->device, "VernonRHI failed to update a buffer"));
    }
}

u32 GPUBufferObject::getBufferId() const { return nativeBufferName(*this); }

VernonRhiBuffer GPUBufferObject::bufferHandle() const {
    return resource_ != nullptr ? resource_->buffer
                                : VernonRhiBuffer{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
}

StreamBufferObject::StreamBufferObject() : GPUBufferObject(GPUBufferTarget::StreamBuffer) {}

StreamBufferObject::StreamBufferObject(const StreamBufferObject &buffer)
    : GPUBufferObject(GPUBufferTarget::StreamBuffer) {
    *this = buffer;
}

StreamBufferObject::StreamBufferObject(StreamBufferObject &&buffer) noexcept
    : GPUBufferObject(GPUBufferTarget::StreamBuffer) {
    *this = std::move(buffer);
}

StreamBufferObject &StreamBufferObject::operator=(const StreamBufferObject &buffer) {
    GPUBufferObject::operator=(buffer);
    stream_ = buffer.stream_;
    return *this;
}

StreamBufferObject &StreamBufferObject::operator=(StreamBufferObject &&buffer) noexcept {
    GPUBufferObject::operator=(std::move(buffer));
    stream_ = std::move(buffer.stream_);
    return *this;
}

const AttributeStream &StreamBufferObject::streamBuffer() const { return stream_; }

void StreamBufferObject::createStreamBuffer(const AttributeStream &stream) {
    stream_ = stream;
    initBufferObject(stream.layout.attributeBytes(), stream.base_ptr, stream.dynamic);
    std::cout << "create stream id=" << getBufferId() << ",bytes=" << stream.layout.attributeBytes() << std::endl;
}

void StreamBufferObject::updateStreamBuffer(const void *start_ptr, usize bytes) {
    // check data range is in origin address space
    if ((start_ptr >= stream_.base_ptr) &&
        (reinterpret_cast<usize>(start_ptr) + bytes <=
         reinterpret_cast<usize>(stream_.base_ptr) + stream_.layout.attributeBytes())) {
        // std::cout << "start_ptr=" << start_ptr << ",base_ptr=" << stream_.base_ptr << std::endl;
        orphanAndUpload(bytes, reinterpret_cast<usize>(start_ptr) - reinterpret_cast<usize>(stream_.base_ptr),
                        start_ptr);
    }
}

void StreamBufferObject::releaseStreamBuffer() { releaseBuffer(); }

IndexBufferObject::IndexBufferObject() : GPUBufferObject(GPUBufferTarget::IndexBuffer) {}

IndexBufferObject::IndexBufferObject(const IndexBufferObject &buffer) : GPUBufferObject(GPUBufferTarget::IndexBuffer) {
    *this = buffer;
}

IndexBufferObject::IndexBufferObject(IndexBufferObject &&buffer) noexcept
    : GPUBufferObject(GPUBufferTarget::IndexBuffer) {
    *this = std::move(buffer);
}

IndexBufferObject &IndexBufferObject::operator=(const IndexBufferObject &buffer) {
    GPUBufferObject::operator=(buffer);
    index_buffer_ = buffer.index_buffer_;
    return *this;
}

IndexBufferObject &IndexBufferObject::operator=(IndexBufferObject &&buffer) noexcept {
    GPUBufferObject::operator=(std::move(buffer));
    index_buffer_ = buffer.index_buffer_;
    return *this;
}

const IndexBuffer &IndexBufferObject::indexBuffer() const { return index_buffer_; }

void IndexBufferObject::createIndexBuffer(const IndexBuffer &index_buffer) {
    index_buffer_ = index_buffer;
    initBufferObject(index_buffer.index_count * sizeof(unsigned int), index_buffer.base_ptr, index_buffer.dynamic);
    std::cout << "index buffer length=" << index_buffer.index_count << ", elem bytes=" << sizeof(unsigned int)
              << std::endl;
    std::cout << "index buffer id=" << getBufferId() << std::endl;
}

void IndexBufferObject::updateIndexBuffer(const void *start_ptr, usize bytes) {
    // check data range is in origin address space
    if ((start_ptr >= index_buffer_.base_ptr) &&
        (reinterpret_cast<usize>(start_ptr) + bytes <=
         reinterpret_cast<usize>(index_buffer_.base_ptr) + index_buffer_.index_count * sizeof(unsigned int))) {
        orphanAndUpload(bytes, reinterpret_cast<usize>(start_ptr) - reinterpret_cast<usize>(index_buffer_.base_ptr),
                        start_ptr);
    }
}

void IndexBufferObject::releaseIndexBuffer() { releaseBuffer(); }

// ---- TextureBufferObject ----

TextureBufferObject::TextureBufferObject() : GPUBufferObject(GPUBufferTarget::TextureBuffer) {}

TextureBufferObject::TextureBufferObject(const TextureBufferObject &other)
    : GPUBufferObject(GPUBufferTarget::TextureBuffer) {
    *this = other;
}

TextureBufferObject::TextureBufferObject(TextureBufferObject &&other) noexcept
    : GPUBufferObject(GPUBufferTarget::TextureBuffer) {
    *this = std::move(other);
}

TextureBufferObject &TextureBufferObject::operator=(const TextureBufferObject &other) {
    GPUBufferObject::operator=(other);
    return *this;
}

TextureBufferObject &TextureBufferObject::operator=(TextureBufferObject &&other) noexcept {
    GPUBufferObject::operator=(std::move(other));
    return *this;
}

void TextureBufferObject::createBuffer(usize byte_size, const void *data) { initBufferObject(byte_size, data, true); }

void TextureBufferObject::updateData(const void *data, usize bytes) { orphanAndUpload(bytes, 0, data); }

void TextureBufferObject::releaseTextureBuffer() { releaseBuffer(); }

GPUVertexArrayObject::GPUVertexArrayObject(const GPUVertexArrayObject &array) { *this = array; }

GPUVertexArrayObject::GPUVertexArrayObject(GPUVertexArrayObject &&array) noexcept { *this = std::move(array); }

GPUVertexArrayObject &GPUVertexArrayObject::operator=(const GPUVertexArrayObject &array) {
    if (valid()) {
        // release ref of current id
        BaseType::instance().decreaseRef(id_);
    }
    id_ = array.id_;
    if (valid()) {
        // only when buffer id is valid, increase count
        BaseType::instance().increaseRef(id_);
    }
    return *this;
}

GPUVertexArrayObject &GPUVertexArrayObject::operator=(GPUVertexArrayObject &&array) noexcept {
    if (valid()) {
        // release ref of current id
        BaseType::instance().decreaseRef(id_);
    }
    // move won't increase ref count
    id_ = array.id_;
    // make buffer id invalid
    array.id_ = 0;
    return *this;
}

void GPUVertexArrayObject::createArray(const IndexBufferObject &ebo, const std::vector<ShaderInput> &inputs,
                                       const std::unordered_map<VertexAttrTag, StreamBufferObject> &vbos) {

    // release old vao first
    releaseBuffer();
    // create new vao
    glGenVertexArrays(1, &id_);

    glBindVertexArray(id_);

    std::cout << "create vao id=" << id_ << std::endl;
    // bind element buffer
    ebo.bind();
    // declare layout in vbo
    for (const auto &input : inputs) {
        // const auto &handle = attr_to_stream_[input.key];
        // auto &slot = streams_[handle.index];
        const auto &vbo = vbos.at(input.key);
        const auto &stream = vbo.streamBuffer();
        vbo.bind();
        i32 loc = input.location;
        u32 offset = stream.layout.attr_offset.at(input.key);
        std::cout << "loc =" << loc << std::endl;
        // 4x4 should use 4 location
        // normal case is 1x1,2x1,3x1,4x1, only loop once
        auto dtype = input.key.getDataType();
        u32 elem_num_per_loc = input.key.elemNum() / input.count;
        u32 bytes_per_loc = elem_num_per_loc * getBytes(dtype);
        std::cout << "elem num =" << input.key.elemNum() << std::endl;
        std::cout << "elem_num_per_loc =" << elem_num_per_loc << std::endl;
        std::cout << "dtype bytes =" << getBytes(dtype) << std::endl;
        std::cout << "input count =" << input.count << std::endl;
        std::cout << "stream stride =" << stream.layout.stride << std::endl;
        std::cout << "bytes_per_loc =" << bytes_per_loc << std::endl;
        bool is_integer = (dtype == DataType::I8 || dtype == DataType::I16 || dtype == DataType::I32 ||
                           dtype == DataType::U8 || dtype == DataType::U16 || dtype == DataType::U32);
        GLenum gl_type = GL_FLOAT;
        if (is_integer) {
            switch (dtype) {
            case DataType::U8:
                gl_type = GL_UNSIGNED_BYTE;
                break;
            case DataType::U16:
                gl_type = GL_UNSIGNED_SHORT;
                break;
            case DataType::U32:
                gl_type = GL_UNSIGNED_INT;
                break;
            case DataType::I8:
                gl_type = GL_BYTE;
                break;
            case DataType::I16:
                gl_type = GL_SHORT;
                break;
            case DataType::I32:
                gl_type = GL_INT;
                break;
            default:
                break;
            }
        }
        for (int i = 0; i < input.count; ++i) {
            glEnableVertexAttribArray(loc + i);
            if (is_integer) {
                glVertexAttribIPointer(loc + i, elem_num_per_loc, gl_type, stream.layout.stride,
                                       reinterpret_cast<void *>(offset + i * bytes_per_loc));
            } else {
                glVertexAttribPointer(loc + i, elem_num_per_loc, GL_FLOAT, GL_FALSE, stream.layout.stride,
                                      reinterpret_cast<void *>(offset + i * bytes_per_loc));
            }
            glVertexAttribDivisor(loc + i, stream.divisor);
        }
    }
    // increase recount
    BaseType::instance().increaseRef(id_);
}

bool GPUVertexArrayObject::valid() const { return id_ != 0; }

void GPUVertexArrayObject::bind() const {
    if (valid()) {
        glBindVertexArray(id_);
    }
}

void GPUVertexArrayObject::unbind() const { glBindVertexArray(0); }

void GPUVertexArrayObject::releaseResource(u32 id) {
    std::cout << "vao delete=" << id << std::endl;
    glDeleteVertexArrays(1, &id);
}

GPUVertexArrayObject::~GPUVertexArrayObject() { releaseBuffer(); }

void GPUVertexArrayObject::releaseBuffer() {
    if (valid()) {
        // decrease ref count
        BaseType::instance().decreaseRef(id_);
        id_ = 0;
    }
}

void RenderCommandEmitter::drawCall(DrawMode mode, int instance_count) {
    const auto &buffer = ebo_->indexBuffer();
    glDrawElementsInstanced(gl_modes[static_cast<int>(mode)], buffer.index_count, GL_UNSIGNED_INT, 0, instance_count);
}

AttrStreamHandle RenderCommandEmitter::addStreamBuffer(const StreamBufferObject &buffer) {

    u32 index = 0;
    if (!free_list_.empty()) {
        index = free_list_.back();
        free_list_.pop_back();
    } else {
        index = streams_.size();
        streams_.emplace_back();
    }
    auto &slot = streams_[index];
    slot.buffer = &buffer;
    slot.alive = true;
    // create attr map
    AttrStreamHandle handle{index, slot.version};
    for (const auto &vattr : buffer.streamBuffer().layout.attr_offset) {
        attr_to_stream_[vattr.first] = handle;
    }

    return handle;
}

void RenderCommandEmitter::removeStreamBuffer(const AttrStreamHandle &h) {
    if (!valid(h)) {
        return;
    }
    // reuse slot and update version
    auto &slot = streams_[h.index];
    slot.alive = false;
    slot.version++; // invalidate old handles
    free_list_.push_back(h.index);

    // remove attribute mappings
    std::vector<VertexAttrTag> tags;
    for (auto &[attr, handle] : attr_to_stream_) {
        if (handle.index == h.index) {
            tags.emplace_back(attr);
        }
    }
    for (const auto &tag : tags) {
        attr_to_stream_.erase(tag);
    }
    // remove vao caches
    vaos_.clear();
}

bool RenderCommandEmitter::valid(const AttrStreamHandle &h) const {
    return h.index < streams_.size() && streams_[h.index].alive && h.version == streams_[h.index].version;
}

void RenderCommandEmitter::setIndexBuffer(const IndexBufferObject &buffer) { ebo_ = &buffer; }

void RenderCommandEmitter::bindVertexAttrs(u32 prog_id, const std::vector<ShaderInput> &inputs) {
    // find cache first
    auto iter = vaos_.find(prog_id);
    if (iter != vaos_.end()) {
        iter->second.bind();
        return;
    }
    // create VAO for this program
    GPUVertexArrayObject &vao = vaos_[prog_id];

    std::unordered_map<VertexAttrTag, StreamBufferObject> vbos;
    for (const auto &input : inputs) {
        const auto &handle = attr_to_stream_[input.key];
        auto &slot = streams_[handle.index];
        vbos[input.key] = *slot.buffer;
    }

    vao.createArray(*ebo_, inputs, vbos);
}

RenderCommandEmitter::~RenderCommandEmitter() { clear(); }

bool RenderCommandEmitter::empty() const { return streams_.empty() && ebo_ == nullptr; }

void RenderCommandEmitter::clear() {
    streams_.clear();
    attr_to_stream_.clear();
    vaos_.clear();
    free_list_.clear();
}

DataCategory Renderer::category() const { return DataCategory::None; }

BatchView Renderer::collect() { return BatchView{nullptr, 0}; }

} // namespace vernon::render