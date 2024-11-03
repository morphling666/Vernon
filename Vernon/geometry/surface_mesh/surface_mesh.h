#ifndef VERNON_POLYGON_MESH_H
#define VERNON_POLYGON_MESH_H

#include "bmesh.h"
// #include "utils/bvh.h"
#include "utils/container.h"
#include "utils/graph.h"

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Vernon {
namespace Render {
class Material;
class RenderGroup;
} // namespace Render
namespace Geometry {

struct MeshGroup {
    std::unordered_set<VertexId> vertex_indices;
    std::unordered_set<FaceId> face_indices;
};

struct MaterialGroup : public MeshGroup {
    std::unique_ptr<Render::Material> material;
};

struct IndexTriangle {
    // ccw sequence
    VertexId a, b, c;
    Eigen::Vector3f normal;
};

struct IndexFace {
    FaceId fid;
    std::vector<IndexTriangle> triangles;
    Eigen::Vector3f normal;
};

class SurfaceMesh : public Primitive {
public:
    SurfaceMesh(std::string name = "");

    VertexId addVertex(const Eigen::Vector3f &position);
    void addVertex(VertexId id, const Eigen::Vector3f &position);

    /// \brief support n-polygon face with ccw sequence
    FaceId addFace(const std::vector<VertexId> &vertex_indices, std::string group_name = "");
    void addFace(FaceId id, const std::vector<VertexId> &vertex_indices, std::string group_name = "");
    void removeFace(FaceId id);

    const std::unordered_map<std::string, MaterialGroup> &materialGroup() const { return material_group; }
    /// \brief add material
    template <typename T, typename... Args> void applyMaterial(const std::string &group_name, Args &&...args) {
        auto it = material_group.find(group_name);
        if (it != material_group.end())
            it->second.material = std::make_unique<T>(std::forward<Args>(args)...);
    }
    template <typename T, typename... Args> void applyMaterial(Args &&...args) {
        for (auto &group : material_group)
            group.second.material = std::make_unique<T>(std::forward<Args>(args)...);
    }
    // runtime modify vertex data
    void setVertexTextureCoord(VertexId id, const Eigen::VectorXf &uv, int slot_id = 0);
    void setVertexPosition(VertexId id, const Eigen::Vector3f &position);
    void setVertexNormal(VertexId id, const Eigen::Vector3f &normal);
    /// \brief build bvh if neccessary
    void buildBVH();
    void buildBounds();

    bool isStaticMesh() const { return _static_mesh; }

    size_t vertexNum() const { return mesh_topo.vertexNum(); }
    size_t edgeNum() const { return mesh_topo.edgeNum(); }
    size_t faceNum() const { return mesh_topo.faceNum(); }
    // clear up mesh
    void clear();

protected:
    /// \brief convert n-polygon to triangle faces
    void triangulate(FaceId id);
    void inferNormalFromPosition();
    Eigen::Map<Eigen::Vector3f> vertexPosition(VertexId id);
    // transform model
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const Utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const Utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const Utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const Utils::Frame3f &ref_frame) override;

private:
    // id manager, data will be add to lod buffers
    IDManager vertex_id_manager;
    IDManager face_id_manager;

    // triangle data
    std::unordered_map<FaceId, IndexFace> index_faces;
    // [slot num, uvs]
    std::unordered_map<std::string, MaterialGroup> material_group;
    // topo information
    BMesh mesh_topo;
    // bvh
    // std::unique_ptr<Utils::BVHTree> bvh;
    // static mesh have no skin data
    bool _static_mesh;
};

} // namespace Geometry
} // namespace Vernon

#endif
