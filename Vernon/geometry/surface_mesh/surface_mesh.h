#ifndef VERNON_SURFACE_MESH_H
#define VERNON_SURFACE_MESH_H

#include "bmesh.h"
#include "geometry/primitive.h"
#include "render/material/material.h"
#include "utils/bvh.h"

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Vernon {
namespace Render {

class RenderAttrBuffer;
class MeshGroupBase;
class MeshManager;

} // namespace Render
namespace Geometry {

struct MeshMaterialGroup : public MeshGroup {
    MeshMaterialGroup();
    // copy on write material
    Render::MaterialCOW material;
};

struct IndexTriangle {
    std::string triangleKey() const;
    // ccw sequence
    VertexId a, b, c;
    Eigen::Vector3f normal;
};

struct IndexFace {
    FaceId fid;
    std::vector<IndexTriangle> triangles;
    Eigen::Vector3f normal;
};

struct FaceVertexAttr {
    // helper functions
    size_t uvSlotNum() const { return uvs.size(); }
    Eigen::VectorXf &uv(int slot_id) { return uvs[slot_id]; }
    const Eigen::VectorXf &uv(int slot_id) const { return uvs[slot_id]; }

    VertexId id;
    // each face vertex can have multiple uvs
    std::vector<Eigen::VectorXf> uvs;
    // each face vertex can have one normal
    std::optional<Eigen::Vector3f> normal;
};

struct IndexVertex {
    VertexId vid;
    /// adjacent face vertex attr, uv, normal, ... can be different in adjacent face
    std::unordered_map<FaceId, FaceVertexAttr> adj_attr;
    Eigen::Vector3f position;
    std::optional<float> curvate;
};

struct MaterialChange {
    Render::MaterialCOW material;
};

/// \ brief update vertex data or new vertex data
struct VertexUpdate {
    VertexId id;
    bool is_new;
};

class SurfaceMesh : public Primitive {
    friend class Render::MeshManager;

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

    /// \brief support n-polygon face with ccw sequence
    FaceId addFace(const std::vector<FaceVertexAttr> &ccw_vertex_attr, const std::string &group_name = "");
    void addFace(FaceId id, const std::vector<FaceVertexAttr> &ccw_vertex_attr, const std::string &group_name = "");
    void removeFace(FaceId id);

    std::unordered_map<std::string, MeshMaterialGroup> &materialGroup() { return material_group; }
    const std::unordered_map<std::string, MeshMaterialGroup> &materialGroup() const { return material_group; }

    /// \brief add material
    void applyMaterial(const Render::MaterialCOW &material);

    void applyMaterial(const Render::MaterialCOW &material, const std::string &group_name);

    void setSmoothLevel(int level, const std::string &mesh_group_name) {
        material_group[mesh_group_name].smooth_level = level;
    }

    /// \brief infer face normal from vertex position if normal data is not available
    void inferNormalFromPosition(bool flatten = false);
    void updateNormalFromTransform(const Eigen::Matrix4f &trs);

    /// \brief build bvh if neccessary
    void buildBVH();
    void buildBounds();

    bool isStaticMesh() const { return _static_mesh; }

    const BMesh &topology() const { return mesh_topo; }
    size_t vertexNum() const { return mesh_topo.vertexNum(); }
    size_t edgeNum() const { return mesh_topo.edgeNum(); }
    size_t faceNum() const { return mesh_topo.faceNum(); }

    Eigen::Matrix4f model() const;

    const IndexVertex &vertex(Geometry::VertexId vid) const;

    const Eigen::Vector3f &center() const { return _center; }

    /// \brief face triangles index of vertex attr
    const IndexFace &face(FaceId id) const;

    const std::unordered_map<FaceId, IndexFace> &faces() const;
    // clear up mesh
    void clear();
    ~SurfaceMesh();

protected:
    /// \brief convert n-polygon to triangle faces
    void triangulate(FaceId id);
    void bindEvents();

    // transform model
    void chasingFrame(const Utils::Frame3f &from_frame, const Utils::Frame3f &to_frame) override;
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const Utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const Utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const Utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const Utils::Frame3f &ref_frame) override;

private:
    // id manager, data will be add to lod buffers
    IDManager vertex_id_manager;
    IDManager face_id_manager;

    Eigen::Vector3f _center{0, 0, 0};
    // vertex data
    std::unordered_map<VertexId, IndexVertex> index_vertices;
    // face data
    std::unordered_map<FaceId, IndexFace> index_faces;
    // [slot num, uvs]
    std::unordered_map<std::string, MeshMaterialGroup> material_group;
    // topo information
    BMesh mesh_topo;
    // bvh
    std::unique_ptr<Utils::BVHTree> bvh;
    // static mesh have no skin data
    bool _static_mesh{true};
};

} // namespace Geometry
} // namespace Vernon

#endif
