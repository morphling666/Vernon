#ifndef VERNON_SURFACE_MESH_H
#define VERNON_SURFACE_MESH_H

#include "bmesh.h"
#include "geometry/primitive.h"
#include "mesh_manager.h"
#include "render/material/material.h"
#include "utils/bvh.h"

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace render {

class RenderAttrBuffer;
class MeshGroupBase;
class MeshManager;

} // namespace render
namespace geometry {

struct MeshMaterialGroup : public MeshGroup {
    MeshMaterialGroup();
    // copy on write material
    render::MaterialCOW material;
};

struct MaterialChange {
    render::MaterialCOW material;
};

/// \ brief update vertex data or new vertex data
struct VertexUpdate {
    VertexId id;
    bool is_new;
};

class SurfaceMesh : public Primitive {
    friend class render::MeshManager;

public:
    SurfaceMesh(std::string name = "");

    SurfaceMesh(const SurfaceMesh &mesh);
    SurfaceMesh &operator=(const SurfaceMesh &mesh);
    // move constructor/assignable
    SurfaceMesh(SurfaceMesh &&mesh) noexcept;
    SurfaceMesh &operator=(SurfaceMesh &&mesh) noexcept;

    VertexId addVertex(Eigen::Vector3f position);
    /// \brief add vertex with id, if id already exists, will overwrite vertex data
    void addVertex(VertexId id, Eigen::Vector3f position);
    /// \brief make manager to take memory
    void addManager(SurfaceMeshManagerTrait *manager);
    /// \brief remove manager to take memory
    void removeManager(SurfaceMeshManagerTrait *manager);

    std::unordered_set<FaceId> adjacentFaceIndice(VertexId id) const;

    /// \brief support n-polygon face with ccw sequence
    FaceId addFace(const std::vector<VertexId> &ccw_vids, std::unordered_map<VertexId, VertexAttr> attrs = {},
                   const std::string &group_name = "");
    void addFace(FaceId id, const std::vector<VertexId> &ccw_vids, std::unordered_map<VertexId, VertexAttr> attrs = {},
                 const std::string &group_name = "");
    void removeFace(FaceId id);

    std::unordered_map<std::string, MeshMaterialGroup> &materialGroup() { return material_group; }
    const std::unordered_map<std::string, MeshMaterialGroup> &materialGroup() const { return material_group; }

    /// \brief add material
    void applyMaterial(const render::MaterialCOW &material);

    void applyMaterial(const render::MaterialCOW &material, const std::string &group_name);

    void setSmoothLevel(int level, const std::string &mesh_group_name) {
        material_group[mesh_group_name].smooth_level = level;
    }

    /// \brief infer face normal from vertex position if normal data is not available
    void inferNormalFromPosition(bool flatten = false);

    void updateNormalFromTransform(const Eigen::Matrix4f &trs);

    /// \brief build bvh if neccessary
    void buildBVH();
    void buildBounds();

    const BMesh &topology() const { return mesh_topo; }
    size_t vertexNum() const { return mesh_topo.vertexNum(); }
    size_t edgeNum() const { return mesh_topo.edgeNum(); }
    size_t faceNum() const { return mesh_topo.faceNum(); }

    Eigen::Matrix4f model() const;

    /// \brief static mesh does not change topo or transform runtime
    bool isStaticMesh() const;

    Eigen::Vector3f vertex(VertexId vid) const;
    const std::unordered_set<VertexId> &vertexIndice() const;
    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data);

    const Eigen::Vector3f &center() const { return _center; }

    /// \brief face triangles index of vertex attr
    const IndexFace &face(FaceId id) const;

    const std::unordered_map<FaceId, IndexFace> &faces() const;
    // clear up mesh
    void clear();
    ~SurfaceMesh() override;

protected:
    /// \brief convert n-polygon to triangle faces
    void triangulate(FaceId id);
    void bindEvents();

    // transform model
    void frameUpdate() override;
    void chasingFrame(const utils::Frame3f &from_frame, const utils::Frame3f &to_frame) override;
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override;

private:
    // id manager, data will be add to lod buffers
    IDManager vertex_id_manager;
    IDManager face_id_manager;

    Eigen::Vector3f _center{0, 0, 0};
    // face data
    std::unordered_map<FaceId, IndexFace> index_faces;
    // [slot num, uvs]
    std::unordered_map<std::string, MeshMaterialGroup> material_group;
    // topo information
    BMesh mesh_topo;
    // bvh
    std::unique_ptr<utils::BVHTree> bvh;
    // store face data, used in render to avoid too much dup data
    SurfaceMeshProxy _proxy;
};

} // namespace geometry
} // namespace vernon

#endif
