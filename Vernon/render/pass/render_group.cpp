#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "logger/logger.h"
#include "scene/scene.h"
#include "utils/utils.h"

using namespace vernon::geometry;

namespace vernon {
namespace render {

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

const GLenum gl_buffer_target[] = {GL_ARRAY_BUFFER, GL_ELEMENT_ARRAY_BUFFER};

GPUBufferObject::GPUBufferObject(GPUBufferTarget target) : target_(target) {}

GPUBufferObject::GPUBufferObject(const GPUBufferObject &buffer) : target_(buffer.target_) { *this = buffer; }

GPUBufferObject::GPUBufferObject(GPUBufferObject &&buffer) noexcept : target_(buffer.target_) {
    *this = std::move(buffer);
}

GPUBufferObject &GPUBufferObject::operator=(const GPUBufferObject &buffer) {
    if (valid()) {
        // release ref of current id
        BaseType::instance().decreaseRef(id_);
    }
    id_ = buffer.id_;
    buffer_bytes_ = buffer.buffer_bytes_;
    target_ = buffer.target_;
    if (valid()) {
        // only when buffer id is valid, increase count
        BaseType::instance().increaseRef(id_);
    }
    return *this;
}

GPUBufferObject &GPUBufferObject::operator=(GPUBufferObject &&buffer) noexcept {
    if (valid()) {
        // release ref of current id
        BaseType::instance().decreaseRef(id_);
    }
    // move won't increase ref count
    id_ = buffer.id_;
    buffer_bytes_ = buffer.buffer_bytes_;
    target_ = buffer.target_;
    // make buffer id invalid
    buffer.id_ = 0;
    return *this;
}

bool GPUBufferObject::valid() const { return id_ != 0; }

void GPUBufferObject::bind() const {
    if (valid()) {
        std::cout << "bind vbo=" << id_ << std::endl;
        glBindBuffer(gl_buffer_target[static_cast<u32>(target_)], id_);
    }
}

void GPUBufferObject::unbind() const { glBindBuffer(gl_buffer_target[static_cast<u32>(target_)], 0); }

void GPUBufferObject::releaseResource(u32 id) {
    std::cout << "delete vbo=" << id << std::endl;
    glDeleteBuffers(1, &id);
}

GPUBufferObject::~GPUBufferObject() { releaseBuffer(); }

void GPUBufferObject::releaseBuffer() {
    if (valid()) {
        // decrease ref count
        BaseType::instance().decreaseRef(id_);
        id_ = 0;
    }
}

void GPUBufferObject::initBufferObject(GLenum target, usize bytes, const void *src, bool dynamic) {
    if (!valid()) {
        glGenBuffers(1, &id_);
        glBindBuffer(target, id_);
        // allocate storage now; for dynamic: GL_DYNAMIC_DRAW
        glBufferData(target, bytes, src, dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW);
        buffer_bytes_ = bytes;
        // unbind array buffer (keep element buffer bound on VAO creation later)
        glBindBuffer(target, 0);
        // increase ref count when create
        BaseType::instance().increaseRef(id_);
        return;
    }
    // if capacity changed, reallocate (rare); else just upload content
    if (bytes != buffer_bytes_) {
        glBindBuffer(target, id_);
        glBufferData(target, bytes, src, dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW); // reallocate
        buffer_bytes_ = bytes;
        glBindBuffer(target, 0);
    } else {
        // optional: same size: initial upload using glBufferSubData
        // glBindBuffer(target, id_);
        // glBufferSubData(target, 0, bytes, src);
        // glBindBuffer(target, 0);
        orphanAndUpload(bytes, 0, src);
    }
}

// orphan + map + memcpy + unmap (fast path for GL3.3)
void GPUBufferObject::orphanAndUpload(usize bytes, usize offset, const void *src) {
    GLenum target = gl_buffer_target[static_cast<u32>(target_)];
    glBindBuffer(target, id_);
    // orphan old storage
    // glBufferData(target, bytes, nullptr, GL_DYNAMIC_DRAW);
    // partial write map the buffer for writing
    void *dst = glMapBufferRange(target, offset, bytes, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_RANGE_BIT);
    if (dst != nullptr) {
        std::memcpy(dst, src, bytes);
        glUnmapBuffer(target);
    } else {
        // fallback: glBufferSubData (should be rare)
        glBufferSubData(target, offset, bytes, src);
    }
    glBindBuffer(target, 0);
}

u32 GPUBufferObject::getBufferId() const { return id_; }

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
    initBufferObject(GL_ARRAY_BUFFER, stream.layout.attributeBytes(), stream.base_ptr, stream.dynamic);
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
    initBufferObject(GL_ELEMENT_ARRAY_BUFFER, index_buffer.index_count * sizeof(unsigned int), index_buffer.base_ptr,
                     index_buffer.dynamic);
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
        for (int i = 0; i < input.count; ++i) {
            glEnableVertexAttribArray(loc + i);
            glVertexAttribPointer(loc + i, elem_num_per_loc, GL_FLOAT, GL_FALSE, stream.layout.stride,
                                  reinterpret_cast<void *>(offset + i * bytes_per_loc));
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

bool RenderCommandEmitter::empty() const { return false; }

void RenderCommandEmitter::clear() {
    streams_.clear();
    attr_to_stream_.clear();
    vaos_.clear();
    free_list_.clear();
}

// shader0: draw comp0-mesh0,comp1-mesh1,comp2-mesh0, instance=2
// shader1: draw comp0-mesh0,comp1-mesh1, instance=1
// mesh vertex attr is shader unrelated, but instance attr is shader related

MaterialRenderGroup::MaterialRenderGroup(Material *mat, float transp) : material_(mat), transparency_(transp) {}

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material_ = mat;
    transparency_ = transp;
}

void MaterialRenderGroup::addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                   const std::string &group_name, const PrimitiveDrawBuffer &buffer) {
    if (!cmd_emitter_.count(mesh) || !cmd_emitter_[mesh].count(group_name)) {
        auto &emitter = cmd_emitter_[mesh][group_name];
        for (const auto &buffer : buffer.getStreamBuffers()) {
            emitter.addStreamBuffer(buffer.second);
        }
        emitter.setIndexBuffer(buffer.getIndexBuffer());
    }
    comps_map_[mesh].insert(comp);
}

void MaterialRenderGroup::removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                      const std::string &group_name) {
    cmd_emitter_[mesh].erase(group_name);
    comps_map_[mesh].erase(comp);
}

void MaterialRenderGroup::addInstanceGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                           const std::string &group_name) {
    instance_batch_.instance[mesh].emplace_back(comp);
    instance_batch_.transform[mesh].emplace_back(comp->model());
}

void MaterialRenderGroup::buildInstanceData() {
    if (transparency_ > utils::epsilon<float>()) {
        // transparent group only use instance_count=1
        for (const auto &[mesh, comps] : instance_batch_.instance) {
            for (usize i = 0; i < comps.size(); ++i) {
                const auto &transform = instance_batch_.transform[mesh][i];
                // make id as slot id
                VertexAttrTag tag(VertexAttrTag::Transform, i);
                AttributeLayout layout{sizeof(Eigen::Matrix4f), static_cast<u32>(transform.size()), {}};
                layout.attr_offset[tag] = 0;
                AttributeStream stream{layout, transform.data(), 1, true};
                StreamBufferObject instance_bo;
                instance_bo.createStreamBuffer(stream);
                instance_batch_.bos[mesh].emplace_back(instance_bo);
                for (auto &emitter : cmd_emitter_[mesh]) {
                    auto handle = emitter.second.addStreamBuffer(instance_batch_.bos[mesh].back());
                    instance_batch_.handles[mesh][emitter.first].emplace_back(handle);
                }
                // connect transform event
                Primitive3f *comp = const_cast<Primitive3f *>(comps[i]);
                utils::EventBundle::connect<Primitive3f::TransformUpdate>(
                    comp, this, [this, i, mesh](const Primitive3f::TransformUpdate &event) {
                        instance_batch_.transform[mesh][i] = instance_batch_.instance[mesh][i]->model();
                        const auto &transform = instance_batch_.transform[mesh][i];
                        instance_batch_.bos[mesh][i].updateStreamBuffer(transform.data(), sizeof(Eigen::Matrix4f));
                    });
            }
        }
    } else {
        // opaque
        for (const auto &[mesh, comps] : instance_batch_.instance) {
            const auto &transform = instance_batch_.transform[mesh];
            // make id as slot id
            VertexAttrTag tag(VertexAttrTag::Transform);
            AttributeLayout layout{sizeof(Eigen::Matrix4f), static_cast<u32>(transform.size()), {}};
            layout.attr_offset[tag] = 0;
            AttributeStream stream{layout, transform.data(), 1, true};
            StreamBufferObject instance_bo;
            instance_bo.createStreamBuffer(stream);
            instance_batch_.bos[mesh].emplace_back(instance_bo);
            for (auto &emitter : cmd_emitter_[mesh]) {
                auto handle = emitter.second.addStreamBuffer(instance_batch_.bos[mesh].back());
                instance_batch_.handles[mesh][emitter.first].emplace_back(handle);
            }
            // connect transform event
            for (usize i = 0; i < comps.size(); ++i) {
                Primitive3f *comp = const_cast<Primitive3f *>(comps[i]);
                utils::EventBundle::connect<Primitive3f::TransformUpdate>(
                    comp, this, [this, i, mesh](const Primitive3f::TransformUpdate &event) {
                        instance_batch_.transform[mesh][i] = instance_batch_.instance[mesh][i]->model();
                        const auto &transform = instance_batch_.transform[mesh][i];
                        instance_batch_.bos[mesh][0].updateStreamBuffer(transform.data(), sizeof(Eigen::Matrix4f));
                    });
            }
        }
    }
}

void MaterialRenderGroup::clearInstanceData() {
    for (auto &[mesh, groups] : instance_batch_.handles) {
        for (auto &[gname, handles] : groups) {
            auto &emitter = cmd_emitter_[mesh][gname];
            for (auto &handle : handles) {
                emitter.removeStreamBuffer(handle);
            }
        }
    }
    instance_batch_.handles.clear();
    instance_batch_.instance.clear();
    instance_batch_.bos.clear();
    instance_batch_.transform.clear();
}

usize MaterialRenderGroup::getComponentsNum(const geometry::SurfaceMesh *mesh) const {
    return comps_map_.at(mesh).size();
}

const std::unordered_set<const Primitive3f *> &
MaterialRenderGroup::getComponents(const geometry::SurfaceMesh *mesh) const {
    return comps_map_.at(mesh);
}

const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
MaterialRenderGroup::getComponents() const {
    return comps_map_;
}

MaterialId MaterialRenderGroup::getMaterialId() const { return reinterpret_cast<MaterialId>(material_); }

const std::unordered_map<const geometry::SurfaceMesh *, std::vector<StreamBufferObject>> &
MaterialRenderGroup::getInstanceBatch() const {
    return instance_batch_.bos;
}

usize MaterialRenderGroup::getInstanceBatchNum(const geometry::SurfaceMesh *mesh) const {
    if (!instance_batch_.bos.count(mesh)) {
        // no instance now
        return 0;
    }
    if (instance_batch_.bos.at(mesh).size() == 1) {
        return instance_batch_.instance.at(mesh).size();
    }
    // transparent group use instance 1
    return 1;
}

std::unordered_map<std::string, RenderCommandEmitter> &
MaterialRenderGroup::getEmitter(const geometry::SurfaceMesh *mesh) {
    return cmd_emitter_[mesh];
}

void PrimitiveDrawBuffer::createBuffers(const geometry::PrimitiveAttrBuffer &attr_buffer, bool is_dynamic) {
    clear();
    for (const auto &[tag, buf] : attr_buffer.attributeBuffer()) {
        AttributeStream stream;
        stream.base_ptr = buf.data();
        stream.dynamic = is_dynamic;
        // setup layout
        stream.layout.stride = buf.elemNum() * getBytes(tag.getDataType());
        stream.layout.count = buf.size();
        stream.layout.attr_offset[tag] = 0;
        // create stream buffer
        stream_buffers_[tag].createStreamBuffer(stream);
    }
    // create index buffer
    const auto &index_buffer = attr_buffer.indexBuffer();
    IndexBuffer buf{index_buffer.data(), index_buffer.size(), is_dynamic};
    index_buffer_.createIndexBuffer(buf);
}

void PrimitiveDrawBuffer::clear() {
    for (auto &stream : stream_buffers_) {
        stream.second.releaseStreamBuffer();
    }
    index_buffer_.releaseIndexBuffer();
}

const StreamBuffers &PrimitiveDrawBuffer::getStreamBuffers() const { return stream_buffers_; }

const IndexBufferObject &PrimitiveDrawBuffer::getIndexBuffer() const { return index_buffer_; }

void SurfaceMeshPass::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { addSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        addObject(sub_obj);
    }
}

void SurfaceMeshPass::removeObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { removeSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        removeObject(sub_obj);
    }
}

void SurfaceMeshPass::createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                          const std::string &group_name) {

    if (!mesh_draw_buffer_.count(mesh) || !mesh_draw_buffer_[mesh].count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].createBuffers(mesh->attributeBuffer(group_name));
    }
}

void SurfaceMeshPass::releaseStreamBuffers(const geometry::SurfaceMesh *mesh, const std::string &group_name) {

    if (mesh_draw_buffer_.count(mesh) && mesh_draw_buffer_.at(mesh).count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].clear();
        mesh_draw_buffer_[mesh].erase(group_name);
    }
}

void SurfaceMeshPass::bindEvents(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic) {
    if (is_dynamic) {
        // deformable/editable mesh may change vertex data runtime
        // when mesh change, update/reset stream
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            comp, this, [this, mesh](const Primitive3f::TransformUpdate &event) {
                /// TODO: updateAttrStream if DeformableMesh/EditableMesh update attr or EditableMesh update topo
                for (const auto &group : mesh->meshGroups()) {
                    // emitter.updateAttrStream(tag, stream);
                    // mesh_draw_buffer_[mesh][group.first]
                }
            });
    }
    /// TODO: add material/mesh change handler (component may set new material and mesh)
}

void SurfaceMeshPass::unbindEvents(Primitive3f *comp) {
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
}

void SurfaceMeshPass::addInstanceComponent(const Primitive3f *comp) {
    const SurfaceMesh *mesh = nullptr;
    if (const auto *mesh_comp = dynamic_cast<const NonDeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    } else if (const auto *mesh_comp = dynamic_cast<const DeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    } else if (const auto *mesh_comp = dynamic_cast<const EditableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    }
}

void SurfaceMeshPass::buildInstanceData() {
    for (auto &[id, group] : opaque_groups_) {
        group.buildInstanceData();
    }
    for (auto &[id, group] : transparent_groups_) {
        group.buildInstanceData();
    }
}

void SurfaceMeshPass::clearInstanceData() {
    for (auto &[id, group] : opaque_groups_) {
        group.clearInstanceData();
    }
    for (auto &[id, group] : transparent_groups_) {
        group.clearInstanceData();
    }
}

} // namespace render
} // namespace vernon
