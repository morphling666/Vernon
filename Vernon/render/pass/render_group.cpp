#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "logger/logger.h"
#include "scene/scene.h"
#include <vector>

using namespace vernon::geometry;

namespace vernon {
namespace render {

GLenum gl_modes[] = {GL_POINTS,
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

// orphan + map + memcpy + unmap (fast path for GL3.3)
void orphanAndUpload(GLuint buffer, usize bytes, const void *src) {
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    // orphan old storage
    glBufferData(GL_ARRAY_BUFFER, bytes, nullptr, GL_DYNAMIC_DRAW);
    // map the buffer for writing
    void *dst = glMapBufferRange(GL_ARRAY_BUFFER, 0, bytes, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
    if (dst != nullptr) {
        std::memcpy(dst, src, bytes);
        glUnmapBuffer(GL_ARRAY_BUFFER);
    } else {
        // fallback: glBufferSubData (should be rare)
        glBufferSubData(GL_ARRAY_BUFFER, 0, bytes, src);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

// initBufferObject: create or resize VBO and upload initial content
void initBufferObject(BufferObjectItem &bo, usize bytes, const void *src, bool dynamic) {
    if (bo.id == 0) {
        glGenBuffers(1, &bo.id);
        glBindBuffer(bo.target, bo.id);
        // allocate storage now; for dynamic: GL_DYNAMIC_DRAW
        glBufferData(bo.target, bytes, src, dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW);
        bo.size_bytes = bytes;
        // unbind array buffer (keep element buffer bound on VAO creation later)
        glBindBuffer(bo.target, 0);
        return;
    }
    // if capacity changed, reallocate (rare); else just upload content
    if (bytes != bo.size_bytes) {
        glBindBuffer(bo.target, bo.id);
        glBufferData(bo.target, bytes, src, dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW); // reallocate
        bo.size_bytes = bytes;
        glBindBuffer(bo.target, 0);
    } else {
        // same size: initial upload using glBufferSubData
        // glBindBuffer(bo.target, bo.id);
        // glBufferSubData(bo.target, 0, bytes, src);
        // glBindBuffer(bo.target, 0);
        orphanAndUpload(bo.id, bytes, src);
    }
}

// updateAttrData: fast per-frame update for dynamic meshes (positions/normals changed)
void RenderCommandEmitter::updateAttrData(const std::unordered_set<VertexAttrTag> &tags) {

    // update each attribute VBO using orphan+map (fast GL3.3)
    for (const auto &tag : tags) {
        const VertexAttrBuffer &arr = attr_buffer->attributeBuffer().at(tag);
        size_t bytes = arr.size() * arr.elemNum() * sizeof(float);

        auto it = vbos.find(tag);
        if (it == vbos.end()) {
            // attribute was not present before -> create it
            initBufferObject(vbos[tag], bytes, arr.attr().data(), /*dynamic=*/true);
        } else {
            // orphan+upload
            orphanAndUpload(it->second.id, bytes, arr.attr().data());
        }
    }
}

void RenderCommandEmitter::updateInstanceData(GLuint prog_id, const std::vector<Eigen::Matrix4f> &transforms) {
    // Create VBO if have no vbo or buffer size changed, otherwise update data only
    initBufferObject(instance_vbo[prog_id], transforms.size() * sizeof(Eigen::Matrix4f), transforms.data(), true);
}

void RenderCommandEmitter::bindVertexAttrs(GLuint prog_id, const std::unordered_map<VertexAttrTag, int> &locations) {
    if (empty()) {
        // if no data or no binding, direct return
        return;
    }
    auto iter = vao_map.find(prog_id);
    if (iter != vao_map.end()) {
        glBindVertexArray(iter->second);
        return;
    }

    // create VAO for this program
    GLuint vao = 0;
    glGenVertexArrays(1, &vao);
    glBindVertexArray(vao);

    // bind element buffer
    if (ebo.id != 0) {
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo.id);
    }

    // bind each attribute VBO to attrib location
    int max_loc = -1;
    for (const auto &kv : locations) {
        const VertexAttrTag &tag = kv.first;
        int loc = kv.second;

        max_loc = loc > max_loc ? loc : max_loc;

        auto v_it = vbos.find(tag);
        if (v_it == vbos.end()) {
            continue; // attribute missing
        }

        GLuint vbo = v_it->second.id;
        const VertexAttrBuffer &arr = attr_buffer->attributeBuffer().at(tag);

        glBindBuffer(GL_ARRAY_BUFFER, vbo);

        // stride = elemNum * sizeof(float), offset = 0 (non-interleaved)
        glEnableVertexAttribArray(loc);
        glVertexAttribPointer(loc, arr.elemNum(), GL_FLOAT, GL_FALSE, arr.elemNum() * sizeof(float), (void *)0);
    }

    if (instance_vbo.count(prog_id)) {
        max_loc += 1;
        glBindBuffer(GL_ARRAY_BUFFER, instance_vbo[prog_id].id);

        // mat4 occupies 4 locations
        for (int i = 0; i < 4; i++) {
            int loc = max_loc + i;
            glEnableVertexAttribArray(loc);

            glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, sizeof(Eigen::Matrix4f), (void *)(sizeof(float) * 4 * i));
            // THIS makes it per-instance
            glVertexAttribDivisor(loc, 1);
        }
    }

    // unbind array buffer and bind VAO
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(vao);

    vao_map[prog_id] = vao;
}

void RenderCommandEmitter::setAttrBuffer(const geometry::PrimitiveAttrBuffer *attrs, bool dynamic) {
    attr_buffer = attrs;
    is_dynamic = dynamic;

    // create VBOs for each attribute
    for (const auto &kv : attrs->attributeBuffer()) {
        const VertexAttrTag &tag = kv.first;
        const VertexAttrBuffer &buffer = kv.second;
        size_t bytes = buffer.size() * buffer.elemNum() * sizeof(float);
        initBufferObject(vbos[tag], bytes, buffer.attr().data(), dynamic);
    }

    // index buffer
    const auto &idx = attrs->indexBuffer();
    size_t idx_bytes = idx.size() * sizeof(uint32_t);
    ebo.target = GL_ELEMENT_ARRAY_BUFFER;
    initBufferObject(ebo, idx_bytes, idx.data(), dynamic);
}

void RenderCommandEmitter::drawCall(DrawMode mode, int instance_count) {
    const auto &index_buffer = attr_buffer->indexBuffer();
    glDrawElementsInstanced(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0, instance_count);
    // glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderCommandEmitter::clear() {
    // delete old buffer when attr buffer update
    // Best practice: unbind before deleting to avoid any potential issues
    // Unbind EBO first (EBO binding is stored in VAO state)
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    // Unbind any bound VAO
    glBindVertexArray(0);
    // Unbind array buffer
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    // Delete VAOs first
    for (auto &vao : vao_map) {
        if (vao.second) {
            GLuint tmp = vao.second;
            glDeleteVertexArrays(1, &tmp);
        }
    }
    vao_map.clear();

    // Delete VBOs (attribute buffers)
    for (auto &vbo : vbos) {
        if (vbo.second.id) {
            glDeleteBuffers(1, &vbo.second.id);
        }
    }
    vbos.clear();

    // Delete instance VBOs
    for (auto &vbo : instance_vbo) {
        if (vbo.second.id) {
            glDeleteBuffers(1, &vbo.second.id);
        }
    }
    instance_vbo.clear();

    // Delete EBO last
    if (ebo.id) {
        glDeleteBuffers(1, &ebo.id);
        ebo.id = 0;
    }
    attr_buffer = nullptr;
}

Option<AttrStreamHandle> RenderCommandEmitter::getHandle(const VertexAttrTag &tag) const {
    auto it = attr_to_stream_.find(tag);
    if (it != attr_to_stream_.end()) {
        if (valid(it->second)) {
            return it->second;
        }
    }
    return std::nullopt;
}

AttrStreamHandle RenderCommandEmitter::registerAttrStream(const AttributeStream &stream) {
    u32 index = 0;
    if (!free_list_.empty()) {
        index = free_list_.back();
        free_list_.pop_back();
    } else {
        index = streams_.size();
        streams_.emplace_back();
    }
    auto &slot = streams_[index];
    slot.stream = stream;
    slot.alive = true;
    // create attr map
    AttrStreamHandle handle{index, slot.version};
    for (const auto &vattr : stream.layout.vertex_attrs) {
        attr_to_stream_[vattr.first] = handle;
    }
    // create attribute buffer
    initBufferObject(slot.bo, stream.layout.attributeBytes(), stream.base_ptr, stream.dynamic);
    return handle;
}

bool RenderCommandEmitter::updateAttrStream(const VertexAttrTag &tag, const AttributeStream &stream) {
    auto handle = getHandle(tag);
    if (handle.has_value()) {
        auto &slot = streams_[handle.value().index];
        if (stream.base_ptr != slot.stream.base_ptr) {
            // already different memory data, release origin data and create new
            releaseAttrStream(handle.value());
            registerAttrStream(stream);
        } else {
            // same memory, update vbo
            slot.stream = stream;
            initBufferObject(slot.bo, stream.layout.attributeBytes(), stream.base_ptr, stream.dynamic);
        }
        return true;
    }
    return false;
}

void RenderCommandEmitter::releaseAttrStream(const AttrStreamHandle &h) {
    if (!valid(h)) {
        return;
    }
    // reuse slot and update version
    auto &slot = streams_[h.index];
    slot.alive = false;
    slot.version++; // invalidate old handles
    free_list_.push_back(h.index);
    // delete buffer
    glDeleteBuffers(1, &slot.bo.id);

    // remove attribute mappings
    VertexAttrTag tag;
    for (auto &[attr, handle] : attr_to_stream_) {
        if (handle.index == h.index) {
            tag = attr;
            break;
        }
    }
    attr_to_stream_.erase(tag);
}

void RenderCommandEmitter::setIndexBuffer(const IndexBuffer &index_buffer) {
    // index buffer
    usize idx_bytes = index_buffer.index_count * sizeof(u32);
    ebo.target = GL_ELEMENT_ARRAY_BUFFER;
    initBufferObject(ebo, idx_bytes, index_buffer.base_ptr, index_buffer.dynamic);
}

void RenderCommandEmitter::bindVertexAttr(GLuint prog_id, const std::vector<ShaderInput> &inputs) {
    // find cache first
    auto iter = vao_map.find(prog_id);
    if (iter != vao_map.end()) {
        glBindVertexArray(iter->second);
        return;
    }
    // create VAO for this program
    GLuint vao = 0;
    glGenVertexArrays(1, &vao);
    glBindVertexArray(vao);
    // bind element buffer
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo.id);

    for (const auto &input : inputs) {
        const auto &handle = attr_to_stream_[input.key];
        auto &slot = streams_[handle.index];
        glBindBuffer(GL_ARRAY_BUFFER, slot.bo.id);
        i32 loc = input.location;
        auto &vattr = slot.stream.layout.vertex_attrs[input.key];
        // 4x4 should use 4 location
        // normal case is 1x1,2x1,3x1,4x1, only loop once
        for (int i = 0; i < input.count; ++i) {
            glEnableVertexAttribArray(loc);
            glVertexAttribPointer(loc, vattr.elem_num, GL_FLOAT, GL_FALSE, slot.stream.layout.stride,
                                  (void *)vattr.offset);

            glVertexAttribDivisor(loc, slot.stream.divisor);
        }
    }

    vaos_[prog_id] = vao;
}

RenderCommandEmitter::~RenderCommandEmitter() { clear(); }

bool RenderCommandEmitter::empty() const { return !attr_buffer || !attr_buffer->size(); }

// shader0: draw comp0-mesh0,comp1-mesh1,comp2-mesh0, instance=2
// shader1: draw comp0-mesh0,comp1-mesh1, instance=1
// mesh vertex attr is shader unrelated, but instance attr is shader related

MaterialRenderGroup::MaterialRenderGroup(Material *mat, float transp) : material_(mat), transparency_(transp) {}

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material_ = mat;
    transparency_ = transp;
}

void MaterialRenderGroup::addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                   const std::string &group_name) {

    mesh_groups_[mesh].insert(group_name);
    auto &instance = instance_map_[mesh];
    // update instance data
    if (!instance.comp_to_index.count(comp)) {
        usize idx = instance.transform.size();
        instance.comp_to_index[comp] = idx;
        instance.index_to_comp[idx] = comp;
        instance.transform.emplace_back(comp->model());
    }
}

void MaterialRenderGroup::removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                      const std::string &group_name) {
    mesh_groups_[mesh].erase(group_name);
    auto &instance = instance_map_[mesh];
    auto it = instance.comp_to_index.find(comp);
    if (it != instance.comp_to_index.end()) {
        // swap and pop
        usize idx = it->second;
        usize last_idx = instance.transform.size() - 1;
        if (idx != last_idx) {
            const Primitive3f *last_comp = instance.index_to_comp[last_idx];
            std::swap(instance.transform[idx], instance.transform[last_idx]);
            instance.comp_to_index[last_comp] = idx;
            instance.index_to_comp.erase(last_idx);
        }
        instance.comp_to_index.erase(comp);
        instance.transform.pop_back();
        // disconnect event
        utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
    }
}

usize MaterialRenderGroup::getInstanceNum(const geometry::SurfaceMesh *mesh) const {
    return instance_map_.at(mesh).comp_to_index.size();
}

const std::vector<Eigen::Matrix4f> &MaterialRenderGroup::getTransform(const geometry::SurfaceMesh *mesh) const {
    return instance_map_.at(mesh).transform;
}

const std::unordered_set<std::string> &MaterialRenderGroup::getMeshGroups(const geometry::SurfaceMesh *mesh) const {
    return mesh_groups_.at(mesh);
}

const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<std::string>> &
MaterialRenderGroup::getInstanceMap() const {
    return mesh_groups_;
}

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

void SurfaceMeshPass::promoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                                  const MaterialRenderGroup &mat_group, bool is_dynamic,
                                                  const std::string &group_name) {

    if (!cmd_emitter_.count(mesh) || !cmd_emitter_[mesh].count(group_name)) {
        const auto &buffer = mesh->attributeBuffer(group_name);
        RenderCommandEmitter &emitter = cmd_emitter_[mesh][group_name];
        // register vertex streams
        for (const auto &[tag, buf] : buffer.attributeBuffer()) {
            AttributeStream stream;
            stream.base_ptr = buf.attr().data();
            stream.dynamic = is_dynamic;
            DataType dtype = tag.getDataType();
            stream.layout.stride = buf.elemNum() * getBytes(dtype);
            stream.layout.count = buf.size();
            VertexAttribute vattr{tag, 0, tag.elemNum(), dtype};
            stream.layout.vertex_attrs[tag] = std::move(vattr);
            emitter.registerAttrStream(stream);
        }
        if (is_dynamic) {
            // deformable/editable mesh may change vertex data runtime
            // when mesh change, update/reset stream
            utils::EventBundle::connect<Primitive3f::TransformUpdate>(
                comp, this, [this, mesh](const Primitive3f::TransformUpdate &event) {
                    /// TODO: updateAttrStream if DeformableMesh/EditableMesh update attr or EditableMesh update topo
                    for (const auto &group : mesh->meshGroups()) {
                        RenderCommandEmitter &emitter = cmd_emitter_[mesh][group.first];
                        // emitter.updateAttrStream(tag, stream);
                    }
                });
        }
        // register instance streams
        const auto &transforms = mat_group.getTransform(mesh);
        VertexAttrTag tag(VertexAttrTag::Transform);
        VertexAttribute vattr{tag, 0, tag.elemNum(), tag.getDataType()};
        AttributeLayout layout;
        layout.stride = sizeof(Eigen::Matrix4f);
        layout.count = transforms.size();
        layout.vertex_attrs[tag] = std::move(vattr);
        AttributeStream stream{std::move(layout), transforms.data(), 1, true};

        if (!emitter.updateAttrStream(tag, stream)) {
            // register stream when stream not exist
            emitter.registerAttrStream(stream);
        }
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            comp, this, [this, tag, stream, mesh](const Primitive3f::TransformUpdate &event) {
                /// TODO: only need to change the data of transformed comp
                for (const auto &group : mesh->meshGroups()) {
                    RenderCommandEmitter &emitter = cmd_emitter_[mesh][group.first];
                    emitter.updateAttrStream(tag, stream);
                }
            });
    }
}

void SurfaceMeshPass::demoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                                 const MaterialRenderGroup &mat_group, const std::string &group_name) {

    // when mesh change, reset command buffer
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
}

RenderCommandEmitter &SurfaceMeshPass::getEmitter(const geometry::SurfaceMesh *mesh, const std::string &group_name) {
    return cmd_emitter_[mesh][group_name];
}

} // namespace render
} // namespace vernon
