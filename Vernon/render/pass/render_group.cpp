#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
#include "logger/logger.h"
#include "scene/scene.h"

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

// ensureVBO: create or resize VBO and upload initial content
void initBufferObject(BufferObjectItem &bo, size_t bytes, const void *src, bool dynamic) {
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
        glBindBuffer(bo.target, bo.id);
        glBufferSubData(bo.target, 0, bytes, src);
        glBindBuffer(bo.target, 0);
    }
}

// orphan + map + memcpy + unmap (fast path for GL3.3)
void orphanAndUpload(GLuint buffer, size_t bytes, const void *src) {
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
    for (const auto &kv : locations) {
        const VertexAttrTag &tag = kv.first;
        int loc = kv.second;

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

    // unbind array buffer and bind VAO
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(vao);

    vao_map[prog_id] = vao;
}

void RenderCommandEmitter::setAttrBuffer(const geometry::SurfaceMeshAttrBuffer *attrs, bool dynamic) {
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
    current_index_count = static_cast<size_t>(idx.size());
}

void RenderCommandEmitter::drawCall(DrawMode mode) {
    const auto &index_buffer = attr_buffer->indexBuffer();
    glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderCommandEmitter::clear() {
    // delete old buffer when attr buffer update
    for (auto &vao : vao_map) {
        if (vao.second) {
            GLuint tmp = vao.second;
            glDeleteVertexArrays(1, &tmp);
        }
    }
    vao_map.clear();

    for (auto &vbo : vbos) {
        if (vbo.second.id) {
            glDeleteBuffers(1, &vbo.second.id);
        }
    }
    vbos.clear();

    if (ebo.id) {
        glDeleteBuffers(1, &ebo.id);
        ebo.id = 0;
    }
    attr_buffer = nullptr;
    current_index_count = 0;
}

RenderCommandEmitter::~RenderCommandEmitter() { clear(); }

bool RenderCommandEmitter::empty() const { return !attr_buffer || !attr_buffer->size(); }

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material = mat;
    transparency = transp;
}

void MaterialRenderGroup::addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                   const std::string &group_name) {
    instance_map[mesh].insert(comp);
    components.insert(comp);
    if (!cmd_emitter.count(mesh)) {
        if (!cmd_emitter[mesh].count(group_name)) {
            // avoid dup set attr buffer
            cmd_emitter[mesh][group_name].setAttrBuffer(&mesh->attributeBuffer(group_name), is_dynamic);
        }
    }
    // when mesh change, reset command buffer
    utils::EventBundle::connect<Primitive3f::TransformUpdate>(
        comp, this, [this, mesh, is_dynamic, group_name](const Primitive3f::TransformUpdate &event) {
            /// TODO: setAttrBuffer if DeformableMesh/EditableMesh update attr or EditableMesh update topo
            // if update attr use 'updateAttrData', if update topo use 'setAttrBuffer'
            // cmd_emitter[mesh][group_name].setAttrBuffer(&mesh->attributeBuffer(group_name), is_dynamic);
        });
}

void MaterialRenderGroup::removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                      const std::string &group_name) {
    instance_map[mesh].erase(comp);
    cmd_emitter[mesh].erase(group_name);
    components.erase(comp);
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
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

} // namespace render
} // namespace vernon
