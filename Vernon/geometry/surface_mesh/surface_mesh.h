#ifndef VERNON_GEOMETRY_SURFACE_MESH_H
#define VERNON_GEOMETRY_SURFACE_MESH_H

#include "bmesh.h"
#include "geometry/shape.hpp"
#include "mesh_manager.h"
#include "utils/bvh.hpp"

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon::geometry {

// vertex, edge, face intersetion info
struct VertexRayIntersection : public RayIntersectionf {
    VertexId id{-1};
    SurfaceMesh *mesh{nullptr};
};

struct EdgeRayIntersection : public RayIntersectionf {
    UndirectedEdge edge;
    SurfaceMesh *mesh{nullptr};
};

struct FaceRayIntersection : public RayIntersectionf {
    FaceId id{-1};
    SurfaceMesh *mesh{nullptr};
};

struct FaceData {
    std::vector<VertexId> outer_loop;
    std::unordered_map<VertexId, VertexAttr> face_attrs;
    std::string group_name;
    // optional: face can support holes
    std::vector<std::vector<VertexId>> holes;
};

class SurfaceMeshDescriptor {
public:
    SurfaceMeshDescriptor(SurfaceMeshProxy *proxy) : proxy_(proxy) {}
    SurfaceMeshDescriptor(const SurfaceMeshDescriptor &desc);
    SurfaceMeshDescriptor(SurfaceMeshDescriptor &&desc) noexcept;
    SurfaceMeshDescriptor &operator=(const SurfaceMeshDescriptor &desc);
    SurfaceMeshDescriptor &operator=(SurfaceMeshDescriptor &&desc) noexcept;

    size_t vertexNum() const { return topo_.vertexNum(); }
    size_t edgeNum() const { return topo_.edgeNum(); }
    size_t faceNum() const { return topo_.faceNum(); }
    const BMesh &topo() const { return topo_; }

    /// \brief add vertex
    VertexId addVertex(const Eigen::Vector3f &position);
    /// \brief add vertex with id, if id already exists, will overwrite vertex data
    void addVertex(VertexId id, const Eigen::Vector3f &position);

    std::unordered_set<FaceId> adjacentFaceIndice(VertexId id) const;

    /// \brief support n-polygon face with ccw sequence
    FaceId addFace(const std::vector<VertexId> &ccw_vids, const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                   const std::string &group_name = "");
    void addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                 const std::unordered_map<VertexId, VertexAttr> &attrs = {}, const std::string &group_name = "");
    void removeFace(FaceId id);
    void clear();

private:
    /// \brief convert n-polygon to triangle faces
    void triangulate(FaceId id, const std::vector<std::vector<VertexId>> &boundries);
    BMesh topo_;
    SurfaceMeshProxy *proxy_{nullptr};
};

class SurfaceMesh : public ShapeTrait3f {
public:
    Eigen::Vector3f vertex(VertexId vid) const;

    const std::unordered_map<std::string, MeshGroup> &meshGroups() const { return proxy_.meshGroups(); }

    const std::unordered_set<VertexId> &vertexIndice() const { return proxy_.vertexIndice(); }
    /// \brief face triangles index of vertex attr
    const std::unordered_set<FaceId> &faceIndice() const { return proxy_.faceIndice(); }

    const IndexFace &indexFace(FaceId fid) const { return proxy_.indexFace(fid); }

    void setDataManager(const std::shared_ptr<SurfaceMeshManagerTrait> &manager, const std::string &group_name = "") {
        proxy_.setManager(manager, group_name);
    }

    /// \brief expose descriptor to be editored, return nullptr when cooked
    const SurfaceMeshDescriptor *getDescriptor() const;

    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;
    std::unordered_map<VertexId, VertexAttr> faceVertexAttr(FaceId fid) const;

    const Eigen::Vector3f &center() const { return center_; }

    const SurfaceMeshAttrBuffer &attributeBuffer(const std::string &group_name = "") const;

    void buildBounds();
    /// \brief build bvh if neccessary
    void buildBVH();

    void rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const;

    void regionSelection(const Frustum3f &region, ShapeRelationResult &relation,
                         std::function<bool(ShapeRelation)> filter) const;

protected:
    SurfaceMesh(std::string name = "");
    SurfaceMesh(const SurfaceMesh &mesh);
    SurfaceMesh(SurfaceMesh &&mesh) noexcept;
    SurfaceMesh &operator=(const SurfaceMesh &mesh);
    SurfaceMesh &operator=(SurfaceMesh &&mesh) noexcept;
    /// \brief infer vertices normals
    Eigen::Vector3f calcNormal(VertexId vid) const;
    std::unordered_map<VertexId, Eigen::Vector3f> calcNormals() const;

    void faceRayIntersection(FaceId fid, const Ray3f &ray, RayIntersectionf &intersection) const;

    // clear up mesh
    void clear();

    void bindEvents();

    Eigen::Vector3f center_{0, 0, 0};

    SurfaceMeshProxy proxy_;

    utils::BVHTree bvh_;
    // data cache, when face is added into manager, the correspond data can be removed
    std::unique_ptr<SurfaceMeshDescriptor> desc_;
};

/// \brief Surface mesh which cannot change attributes runtime
class NonDeformableMesh : public SurfaceMesh {
public:
    NonDeformableMesh(std::string name = "");
    NonDeformableMesh(const NonDeformableMesh &mesh) noexcept;
    NonDeformableMesh(NonDeformableMesh &&mesh) noexcept;
    NonDeformableMesh &operator=(const NonDeformableMesh &mesh) noexcept;
    NonDeformableMesh &operator=(NonDeformableMesh &&mesh) noexcept;

    /// \brief mutable descriptor
    SurfaceMeshDescriptor *getDescriptor();
    /// \brief commit the changes of descriptor
    void commitDescriptor();
    /// \brief cook mesh, descriptor cannot been modified
    virtual void build();
};

/// \brief Surface mesh which can change attribute data and skinned data, but cannot modify mesh topo
class DeformableMesh : public NonDeformableMesh {
public:
    using NonDeformableMesh::NonDeformableMesh;
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data);
    void updatePosition(VertexId vid, const Eigen::Vector3f &pos);
    void updateNormalFromTransform(const Eigen::Matrix4f &trs);
};

/// \brief Surface mesh which support runtime topology modification
class EditableMesh : public DeformableMesh {
public:
    using DeformableMesh::DeformableMesh;

    /// \brief add vertex
    VertexId addVertex(const Eigen::Vector3f &position);
    /// \brief add vertex with id, if id already exists, will overwrite vertex data
    void addVertex(VertexId id, const Eigen::Vector3f &position);

    /// \brief support n-polygon face with ccw sequence
    FaceId addFace(const std::vector<VertexId> &ccw_vids, const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                   const std::string &group_name = "");
    void addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                 const std::unordered_map<VertexId, VertexAttr> &attrs = {}, const std::string &group_name = "");
    void removeFace(FaceId id);
    /// \brief Editable mesh won't remove topology information
    void build() override {}
};

class SurfaceMeshCreator {
public:
    template <typename MeshTy> void build(MeshTy *mesh) {
        buildMeshDesc(mesh->getDescriptor());
        mesh->commitDescriptor();
        mesh->build();
    }
    virtual ~SurfaceMeshCreator() = default;

private:
    virtual void buildMeshDesc(SurfaceMeshDescriptor *desc) {}
};

} // namespace vernon::geometry

#endif