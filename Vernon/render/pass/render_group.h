#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "scene/component/mesh_component.h"
#include "utils/types.h"
#include <type_traits>
#include <unordered_map>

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
    usize size_bytes{0}; // capacity in bytes
};

struct ShaderInput {
    VertexAttrTag key;
    i32 location{0};
    i32 count{1};
};
struct VertexAttribute {
    VertexAttrTag tag;
    u32 offset{0};
    u32 elem_num{0};
    DataType dtype{DataType::F32};
};

struct AttributeLayout {
    usize attributeBytes() const { return stride * count; }
    u32 stride{0};
    u32 count{0};
    std::unordered_map<VertexAttrTag, VertexAttribute> vertex_attrs;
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

struct IndexBuffer {
    void *base_ptr{nullptr};
    u32 index_count{0};
    bool dynamic{false};
};

struct AttrStreamHandle {
    u32 index{0};
    u32 version{0};
};

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    void bindVertexAttrs(GLuint prog_id, const std::unordered_map<VertexAttrTag, int> &locations);
    /// \brief create or update
    void updateInstanceData(GLuint prog_id, const std::vector<Eigen::Matrix4f> &transforms);

    void setAttrBuffer(const geometry::PrimitiveAttrBuffer *attrs, bool dynamic = false);
    void updateAttrData(const std::unordered_set<VertexAttrTag> &tags);

    bool valid(const AttrStreamHandle &h) const {
        return h.index < streams_.size() && streams_[h.index].alive && streams_[h.index].version == h.version;
    }
    Option<AttrStreamHandle> getHandle(const VertexAttrTag &tag) const;
    /// \brief add stream
    AttrStreamHandle registerAttrStream(const AttributeStream &stream);
    /// \brief update stream, return false when tag not exist
    bool updateAttrStream(const VertexAttrTag &tag, const AttributeStream &stream);

    void releaseAttrStream(const AttrStreamHandle &h);

    void setIndexBuffer(const IndexBuffer &index_buffer);

    /// \brief create and bind VAO on stream, auto calc localtion in sequence
    void bindVertexAttr(GLuint prog_id, const std::vector<ShaderInput> &inputs);

    void drawCall(DrawMode mode, int instance_count = 1);

    bool empty() const;
    void clear();

    ~RenderCommandEmitter();
    const geometry::PrimitiveAttrBuffer *attr_buffer{nullptr};
    // shader_id, offset
    std::unordered_map<GLuint, size_t> vao_map;
    // attribute buffer
    std::unordered_map<VertexAttrTag, BufferObjectItem> vbos;
    // instance buffer per shader
    std::unordered_map<GLuint, BufferObjectItem> instance_vbo;

    bool is_dynamic{false};

private:
    struct StreamRecord {
        AttributeStream stream;
        BufferObjectItem bo;
        u32 version{0};
        bool alive{false};
    };
    // vbos
    std::vector<StreamRecord> streams_;
    // index buffer
    BufferObjectItem ebo;
    std::unordered_map<VertexAttrTag, AttrStreamHandle> attr_to_stream_;
    std::unordered_map<GLuint, GLuint> vaos_;
    std::vector<u32> free_list_;
};

/// \brief static group's have the same transform, dynamic group can have different transform
class MaterialRenderGroup : public utils::EventBundle {
public:
    MaterialRenderGroup() = default;
    MaterialRenderGroup(Material *mat, float transp = 0);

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

    Material *getMateral() { return material_; }

    const f32 &getTransparent() const { return transparency_; }

    usize getInstanceNum(const geometry::SurfaceMesh *mesh) const;

    const std::vector<Eigen::Matrix4f> &getTransform(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_set<std::string> &getMeshGroups(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<std::string>> &getInstanceMap() const;

private:
    void addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name);
    void removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
    /// \brief instance info
    struct InstanceInfo {
        std::vector<Eigen::Matrix4f> transform;
        std::unordered_map<const Primitive3f *, usize> comp_to_index;
        std::unordered_map<usize, const Primitive3f *> index_to_comp;
    };

    f32 transparency_{0};
    Material *material_{nullptr};
    // {mesh, [instance data]}
    std::unordered_map<const geometry::SurfaceMesh *, InstanceInfo> instance_map_;
    // {mesh, {group_names}}
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<std::string>> mesh_groups_;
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
            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
                mat_group->setMaterial(const_cast<Material *>(mat_ptr), 1.0);
            } else {
                mat_group = &opaque_groups_[id];
                mat_group->setMaterial(const_cast<Material *>(mat_ptr));
            }
            mat_group->addGroup(comp, group_name);
            // setup command emitter when met new mesh
            promoteRenderCommandEmitter(comp, mesh.get(), *mat_group, is_dynamic, group_name);
        }
        /// TODO: add material change handler
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        auto mesh = comp->getMesh();
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->removeGroup(comp, group_name);
            if (mat_group->getInstanceNum(mesh.get()) == 0) {
                cmd_emitter_.erase(mesh.get());
            }
            demoteRenderCommandEmitter(comp, mesh.get(), *mat_group, group_name);
        }
    }

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups_; }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups_; }

    RenderCommandEmitter &getEmitter(const geometry::SurfaceMesh *mesh, const std::string &group_name);

private:
    void promoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                     const MaterialRenderGroup &mat_group, bool is_dynamic,
                                     const std::string &group_name);
    void demoteRenderCommandEmitter(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                    const MaterialRenderGroup &mat_group, const std::string &group_name);

    std::unordered_map<render::MaterialId, MaterialRenderGroup> opaque_groups_;
    std::unordered_map<render::MaterialId, MaterialRenderGroup> transparent_groups_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter_;
};

} // namespace render
} // namespace vernon

#endif