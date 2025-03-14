#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/surface_mesh.h"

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
    void bindVertexAttrs(const std::unordered_map<VertexAttrTag, int, VertexAttrTag::Hash> &locations);

    void drawCall(DrawMode mode);
    void unbindVertexAttrs();

    geometry::SurfaceMeshFaceBuffer attr_buffer;
    GLuint VAO;
    GLuint EBO;
    std::vector<GLuint> VBOs;
};

class SurfaceMeshMaterialBatcher;

/// \brief static group's have the same transform, dynamic group can have different transform
struct MaterialRenderGroup {
    void addGroup(geometry::SurfaceMesh *mesh, const std::string &group_name, bool force_dyn = false);
    void removeGroup(geometry::SurfaceMesh *mesh, const std::string &group_name);
    void addVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid, const Eigen::Vector3f &position,
                   const std::string &group_name);
    void addFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face,
                 const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs,
                 const std::string &group_name);
    void removeFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face, const std::string &group_name);
    void updateTransform(geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model, const std::string &group_name);
    void updateFaceVertexAttr(const geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, geometry::FaceId fid,
                              geometry::VertexId vid, const Eigen::VectorXf &data, const std::string &group_name);
    Eigen::Matrix4f getTransform(int buffer_id) const;
    void clear(geometry::SurfaceMesh *mesh);
    ~MaterialRenderGroup();
    float transparency{0};
    Material *material{nullptr};
    SurfaceMeshMaterialBatcher *batcher{nullptr};
    IDManager buffer_id_manager;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, int>> buffer_id_map;
    // idenity transformed mesh
    // geometry::SurfaceMeshFaceBuffer static_mesh_buffer;
    RenderCommandEmitter static_render_emmiter;
    // transformed mesh, mesh whose topo can be modfied runtime
    // std::unordered_map<int, geometry::SurfaceMeshFaceBuffer> dynamic_mesh_buffer;
    std::unordered_map<int, RenderCommandEmitter> dynamic_render_emmiter;
};

class SurfaceMeshMaterialBatcher : public geometry::SurfaceMeshManagerTrait {
public:
    /// \brief allocate id for mesh and fill buffer
    void addMesh(geometry::SurfaceMesh *mesh) override;
    /// \brief remove mesh and clear buffer
    void removeMesh(geometry::SurfaceMesh *mesh) override;
    /// \brief if existing, update position, otherwise, change static mesh to dynamic mesh and add face
    void addVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid, const Eigen::Vector3f &position) override;
    /// \brief add face
    void addFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face,
                 const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs = {},
                 const std::string &group_name = "") override;
    /// \brief remove face
    void removeFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face) override;

    void updateTransform(geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model) override;
    /// \brief substitute 'old_mesh' with 'new_mesh'
    void substitute(geometry::SurfaceMesh *old_mesh, geometry::SurfaceMesh *new_mesh) override;
    /// \brief update face vertex attr
    void updateFaceVertexAttr(geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, geometry::FaceId fid,
                              geometry::VertexId vid, const Eigen::VectorXf &data) override;

    /// \brief clear mesh data but not equal to remove mesh
    void clear(geometry::SurfaceMesh *mesh) override;

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups; }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups; }

private:
    std::unordered_map<render::MaterialId, MaterialRenderGroup> opaque_groups;
    std::unordered_map<render::MaterialId, MaterialRenderGroup> transparent_groups;
};

class MeshManager : public utils::EventBundle {
public:
    MeshManager() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addSurfaceMesh(geometry::SurfaceMesh *mesh);
    void removeSurfaceMesh(geometry::SurfaceMesh *mesh);

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return batcher.opaqueGroups(); }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() {
        return batcher.transparentGroups();
    }
    const std::unordered_set<geometry::SurfaceMesh *> &getMeshes() const { return meshes; }

private:
    std::unordered_set<geometry::SurfaceMesh *> meshes;
    SurfaceMeshMaterialBatcher batcher;
};

} // namespace render
} // namespace vernon

#endif