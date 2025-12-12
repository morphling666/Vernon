#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "scene/component/mesh_component.h"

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

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    void bindVertexAttrs(const std::unordered_map<VertexAttrTag, int> &locations);

    void drawCall(DrawMode mode);
    void unbindVertexAttrs();
    bool empty() const;

    const geometry::SurfaceMeshAttrBuffer *attr_buffer{nullptr};
    GLuint VAO;
    GLuint EBO;
    std::vector<GLuint> VBOs;
};

/// \brief static group's have the same transform, dynamic group can have different transform
struct MaterialRenderGroup {
    MaterialRenderGroup() = default;
    void setMaterial(Material *mat, float transp = 0);
    void addGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);

    template <typename MeshTy> void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        instance_map[mesh.get()].insert(comp);
        components.insert(comp);
        cmd_emitter[mesh.get()][group_name].attr_buffer = &mesh->attributeBuffer(group_name);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        instance_map[mesh.get()].erase(comp);
        cmd_emitter[mesh.get()].erase(group_name);
        components.erase(comp);
    }

    ~MaterialRenderGroup() = default;

    float transparency{0};
    Material *material{nullptr};
    std::unordered_set<const Primitive3f *> components;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> instance_map;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter;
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