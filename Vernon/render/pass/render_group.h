#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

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

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    void bindVertexAttrs(GLuint prog_id, const std::unordered_map<VertexAttrTag, int> &locations);
    void setAttrBuffer(const geometry::SurfaceMeshAttrBuffer *attrs, bool dynamic = false);
    void updateAttrData(const std::unordered_set<VertexAttrTag> &tags);

    void drawCall(DrawMode mode);

    bool empty() const;
    void clear();
    ~RenderCommandEmitter();

    const geometry::SurfaceMeshAttrBuffer *attr_buffer{nullptr};
    // shader_id, offset
    std::unordered_map<GLuint, size_t> vao_map;
    BufferObjectItem ebo;
    std::unordered_map<VertexAttrTag, BufferObjectItem> vbos;
    size_t current_index_count{0};
    bool is_dynamic{false};
};

/// \brief static group's have the same transform, dynamic group can have different transform
class MaterialRenderGroup : public utils::EventBundle {
public:
    MaterialRenderGroup() = default;
    void setMaterial(Material *mat, float transp = 0);
    void addGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);

    template <typename MeshTy> void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        addGroup(comp, mesh.get(), is_dynamic, group_name);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        removeGroup(comp, mesh.get(), group_name);
    }

    ~MaterialRenderGroup() = default;

    float transparency{0};
    Material *material{nullptr};
    std::unordered_set<const Primitive3f *> components;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> instance_map;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter;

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
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                transparent_groups_[id].setMaterial(const_cast<Material *>(mat_ptr), 1.0);
                transparent_groups_[id].addGroup(comp, mat.first);
            } else {
                opaque_groups_[id].setMaterial(const_cast<Material *>(mat_ptr));
                opaque_groups_[id].addGroup(comp, mat.first);
            }
        }
        /// TODO: add material change handler
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            if (mat_ptr->isTransparent()) {
                transparent_groups_[id].removeGroup(comp, mat.first);
            } else {
                opaque_groups_[id].removeGroup(comp, mat.first);
            }
        }
    }

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups_; }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups_; }

private:
    std::unordered_map<render::MaterialId, MaterialRenderGroup> opaque_groups_;
    std::unordered_map<render::MaterialId, MaterialRenderGroup> transparent_groups_;
};

} // namespace render
} // namespace vernon

#endif