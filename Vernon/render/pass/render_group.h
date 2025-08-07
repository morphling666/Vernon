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

class NonDeformableMeshBatcher : public geometry::SurfaceMeshManagerTrait {
public:
    /// \brief if existing, update position, otherwise, record in positions
    void addVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid, const Eigen::Vector3f &position) override;

    void removeVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid) override;

    /// \brief add face
    void addFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face,
                 const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs = {},
                 const std::string &group_name = "") override;
    /// \brief remove face
    void removeFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face) override;

    /// \brief remove 'from' mesh but make memory owned by 'to' mesh
    void substitute(geometry::SurfaceMesh *old_mesh, geometry::SurfaceMesh *new_mesh) override;

    void updateFaceVertexAttr(geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, geometry::FaceId fid,
                              geometry::VertexId vid, const Eigen::VectorXf &data) override;
    void updateFaceVertexAttr(geometry::SurfaceMesh *mesh, geometry::FaceId fid,
                              const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs) override;
    void clear(geometry::SurfaceMesh *mesh) override;
    /// \brief get vertex position
    Eigen::Vector3f vertex(const geometry::SurfaceMesh *mesh, geometry::VertexId vid) const override;
    /// \brief get face vertex attr
    std::unordered_map<geometry::VertexId, geometry::VertexAttr> faceVertexAttr(const geometry::SurfaceMesh *mesh,
                                                                                geometry::FaceId fid) const override;

    geometry::VertexAttr faceVertexAttr(const geometry::SurfaceMesh *mesh, geometry::FaceId fid,
                                        geometry::VertexId vid) const override;
    /// \brief get face vertex specific attr
    Eigen::VectorXf faceVertexAttr(const geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, geometry::FaceId fid,
                                   geometry::VertexId vid) const;

private:
    geometry::BufferId getBufferId(const geometry::SurfaceMesh *mesh, geometry::FaceId fid) const;
    IDManager buffer_id_manager_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, int>> buffer_id_map_;
};

/// \brief static group's have the same transform, dynamic group can have different transform
struct MaterialRenderGroup {
    MaterialRenderGroup();
    void setMaterial(Material *mat, float transp = 0);
    void addGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);

    template <typename MeshTy> void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        components.insert(comp);
        if constexpr (std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            // static batcher
            mesh->setDataManager(batcher, group_name);

            const auto &group = mesh->meshGroups().at(group_name);
            for (const auto &fid : group.face_index) {
                const auto &face = mesh->indexFace(fid);
                batcher->addFace(mesh.get(), face, mesh->faceVertexAttr(fid), group_name);
            }
            nondeformable_emitter.attr_buffer = &batcher->attributeBuffer();
        } else {
            deformable_emitter[comp][group_name].attr_buffer = &mesh->attributeBuffer(group_name);
        }
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        auto mesh = comp->getMesh();
        if constexpr (std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            // static batcher
            const auto &group = mesh->meshGroups().at(group_name);
            for (const auto &fid : group.face_index) {
                const auto &face = mesh->indexFace(fid);
                batcher->removeFace(mesh.get(), face);
            }
        } else {
            deformable_emitter[comp].erase(group_name);
        }
        components.erase(comp);
    }

    ~MaterialRenderGroup();

    float transparency{0};
    Material *material{nullptr};
    std::shared_ptr<NonDeformableMeshBatcher> batcher;
    std::unordered_set<const Primitive3f *> components;
    // idenity transformed mesh
    RenderCommandEmitter nondeformable_emitter;
    std::unordered_map<const Primitive3f *, std::unordered_map<std::string, RenderCommandEmitter>> deformable_emitter;
};

class SurfaceMeshPass : public utils::EventBundle {
public:
    SurfaceMeshPass();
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