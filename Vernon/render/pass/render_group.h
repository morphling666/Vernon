#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/surface_mesh.h"

using Vernon::Geometry::VertexAttrTag;

namespace Vernon {

class Object;

namespace Render {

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

    Geometry::SurfaceMeshFaceBuffer attr_buffer;
    GLuint VAO;
    GLuint EBO;
    std::vector<GLuint> VBOs;
};

class SurfaceMeshMaterialBatcher;

/// \brief static group's have the same transform, dynamic group can have different transform
struct MaterialRenderGroup {
    void addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name, bool force_dyn = false);
    void removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name);
    void addVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid, const Eigen::Vector3f &position,
                   const std::string &group_name);
    void addFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face,
                 const std::unordered_map<Geometry::VertexId, Geometry::VertexAttr> &attrs,
                 const std::string &group_name);
    void removeFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face, const std::string &group_name);
    void updateTransform(Geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model, const std::string &group_name);
    void updateFaceVertexAttr(const Geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, Geometry::FaceId fid,
                              Geometry::VertexId vid, const Eigen::VectorXf &data, const std::string &group_name);
    Eigen::Matrix4f getTransform(int buffer_id) const;
    void clear(Geometry::SurfaceMesh *mesh);
    ~MaterialRenderGroup();
    float transparency{0};
    Material *material{nullptr};
    SurfaceMeshMaterialBatcher *batcher{nullptr};
    IDManager buffer_id_manager;
    std::unordered_map<const Geometry::SurfaceMesh *, std::unordered_map<std::string, int>> buffer_id_map;
    // idenity transformed mesh
    // Geometry::SurfaceMeshFaceBuffer static_mesh_buffer;
    RenderCommandEmitter static_render_emmiter;
    // transformed mesh, mesh whose topo can be modfied runtime
    // std::unordered_map<int, Geometry::SurfaceMeshFaceBuffer> dynamic_mesh_buffer;
    std::unordered_map<int, RenderCommandEmitter> dynamic_render_emmiter;
};

class SurfaceMeshMaterialBatcher : public Geometry::SurfaceMeshManagerTrait {
public:
    /// \brief allocate id for mesh and fill buffer
    void addMesh(Geometry::SurfaceMesh *mesh) override;
    /// \brief remove mesh and clear buffer
    void removeMesh(Geometry::SurfaceMesh *mesh) override;
    /// \brief if existing, update position, otherwise, change static mesh to dynamic mesh and add face
    void addVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid, const Eigen::Vector3f &position) override;
    /// \brief add face
    void addFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face,
                 const std::unordered_map<Geometry::VertexId, Geometry::VertexAttr> &attrs = {},
                 const std::string &group_name = "") override;
    /// \brief remove face
    void removeFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face) override;

    void updateTransform(Geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model) override;
    /// \brief substitute 'old_mesh' with 'new_mesh'
    void substitute(Geometry::SurfaceMesh *old_mesh, Geometry::SurfaceMesh *new_mesh) override;
    /// \brief update face vertex attr
    void updateFaceVertexAttr(Geometry::SurfaceMesh *mesh, const VertexAttrTag &tag, Geometry::FaceId fid,
                              Geometry::VertexId vid, const Eigen::VectorXf &data) override;

    /// \brief clear mesh data but not equal to remove mesh
    void clear(Geometry::SurfaceMesh *mesh) override;

    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups; }
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups; }

private:
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> opaque_groups;
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> transparent_groups;
};

class MeshManager : public Utils::EventBundle {
public:
    MeshManager() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addSurfaceMesh(Geometry::SurfaceMesh *mesh);
    void removeSurfaceMesh(Geometry::SurfaceMesh *mesh);

    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return batcher.opaqueGroups(); }
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &transparentGroups() {
        return batcher.transparentGroups();
    }
    const std::unordered_set<Geometry::SurfaceMesh *> &getMeshes() const { return meshes; }

private:
    std::unordered_set<Geometry::SurfaceMesh *> meshes;
    SurfaceMeshMaterialBatcher batcher;
};

} // namespace Render
} // namespace Vernon

#endif