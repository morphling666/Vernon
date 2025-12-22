#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "scene/component/mesh_component.h"
#include <type_traits>

using vernon::geometry::VertexAttrTag;

namespace vernon {

class Object;

namespace render {

/// TODO: current mode is from OpenGL3.3, should consider vulkan, dx in the future
enum class DrawMode {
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

struct BufferObjectItem {
    // reserves 0 as “no buffer bound”
    GLuint id{0};
    // 1. vertex buffer object: GL_ARRAY_BUFFER, 2. element buffer object: GL_ELEMENT_ARRAY_BUFFER
    GLenum target{GL_ARRAY_BUFFER};
    size_t size_bytes{0}; // capacity in bytes
};

struct VertexAttribute {
    size_t offset{0};
    VertexAttrTag tag;
};

struct AttributeLayout {
    size_t attributeBytes() const { return stride * size; }

    size_t stride;
    // can get elem num/data type
    DataType dtype;
    size_t size;
    std::vector<VertexAttribute> vertex_attrs;
};

struct AttributeStream {

    AttributeLayout layout;
    // data base ptr
    void *base_ptr{nullptr};
    // 0 is vertex, 1 is instance
    int divisor{0};
};

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    void bindVertexAttrs(GLuint prog_id, const std::unordered_map<VertexAttrTag, int> &locations);
    /// \brief create or update
    void updateInstanceData(GLuint prog_id, const std::vector<Eigen::Matrix4f> &transforms);

    void setAttrBuffer(const geometry::PrimitiveAttrBuffer *attrs, bool dynamic = false);
    void updateAttrData(const std::unordered_set<VertexAttrTag> &tags);

    /// \brief add stream
    void addSharedAttrStream(const AttributeStream &stream, bool dynamic = false);

    /// \brief add stream
    void addAttrStream(const AttributeStream &stream, GLuint prog_id, bool dynamic = false);

    /// \brief create and bind VAO on stream, auto calc localtion in sequence
    void bindSharedVertexAttr(const std::vector<VertexAttrTag> &attr_tags);

    void bindVertexAttr(const std::vector<VertexAttrTag> &attr_tags, GLuint prog_id);

    void drawCall(DrawMode mode, int instance_count = 1);

    bool empty() const;
    void clear();

    ~RenderCommandEmitter();

    const geometry::PrimitiveAttrBuffer *attr_buffer{nullptr};
    // shader_id, offset
    std::unordered_map<GLuint, size_t> vao_map;
    // index buffer
    BufferObjectItem ebo;
    // attribute buffer
    std::unordered_map<VertexAttrTag, BufferObjectItem> vbos;
    // instance buffer per shader
    std::unordered_map<GLuint, BufferObjectItem> instance_vbo;

    bool is_dynamic{false};
};

/// \brief static group's have the same transform, dynamic group can have different transform
class MaterialRenderGroup : public utils::EventBundle {
public:
    MaterialRenderGroup() = default;
    void setMaterial(Material *mat, float transp = 0);

    template <typename MeshTy> void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        addGroup(comp, mesh.get(), is_dynamic, group_name);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        removeGroup(comp, mesh.get(), group_name);
    }

    const std::unordered_set<const Primitive3f *> &getInstance(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_set<std::string> &getMeshGroups(const geometry::SurfaceMesh *mesh) const;

    ~MaterialRenderGroup() = default;

    float transparency{0};
    Material *material{nullptr};
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> instance_map;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<std::string>> mesh_groups;

private:
    void addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name);
    void removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
};

class SurfaceMeshPass : public utils::EventBundle {
public:
    SurfaceMeshPass() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);
    /// \brief add surface mesh component to material group
    template <typename MeshTy> void addSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        auto mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            // setup command emitter when met new mesh
            promoteRenderCommandEmitter(comp, mesh.get(), is_dynamic, group_name);
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                transparent_groups_[id].setMaterial(const_cast<Material *>(mat_ptr), 1.0);
                transparent_groups_[id].addGroup(comp, group_name);
            } else {
                opaque_groups_[id].setMaterial(const_cast<Material *>(mat_ptr));
                opaque_groups_[id].addGroup(comp, group_name);
            }
        }
        /// TODO: add material change handler
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        auto mesh = comp->getMesh();
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            if (mat_ptr->isTransparent()) {
                transparent_groups_[id].removeGroup(comp, group_name);
                if (transparent_groups_[id].getInstance(mesh.get()).size() == 0) {
                    cmd_emitter_.erase(mesh.get());
                }
            } else {
                opaque_groups_[id].removeGroup(comp, group_name);
                if (opaque_groups_[id].getInstance(mesh.get()).size() == 0) {
                    cmd_emitter_.erase(mesh.get());
                }
            }
            demoteRenderCommandEmitter(comp, mesh.get(), group_name);
        }
    }

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups_; }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups_; }

    RenderCommandEmitter &getEmitter(const geometry::SurfaceMesh *mesh, const std::string &group_name);

private:
    void promoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                     const std::string &group_name);
    void demoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                    const std::string &group_name);

    std::unordered_map<render::MaterialId, MaterialRenderGroup> opaque_groups_;
    std::unordered_map<render::MaterialId, MaterialRenderGroup> transparent_groups_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter_;
};

} // namespace render
} // namespace vernon

#endif