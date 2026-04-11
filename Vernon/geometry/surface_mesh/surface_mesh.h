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
struct GeoRayIntersection : public RayIntersectionf {
    enum ElementInfo { NoneInfo, VertexInfo, EdgeInfo, FaceInfo };
    Option<VertexId> getVertexInfo() const {
        if (info == VertexInfo) {
            return id1_;
        }
        return std::nullopt;
    }
    Option<UndirectedEdge> getEdgeInfo() const {
        if (info == EdgeInfo) {
            return UndirectedEdge{id1_, id2_};
        }
        return std::nullopt;
    }
    Option<FaceId> getFaceInfo() const {
        if (info == FaceInfo) {
            return id1_;
        }
        return std::nullopt;
    }
    bool setVertexInfo(VertexId id) {
        if (info == VertexInfo) {
            id1_ = id;
            return true;
        }
        return false;
    }
    bool setEdgeInfo(VertexId v1, VertexId v2) {
        if (info == EdgeInfo) {
            id1_ = v1;
            id2_ = v2;
            return true;
        }
        return false;
    }
    bool setFaceInfo(FaceId id) {
        if (info == FaceInfo) {
            id1_ = id;
            return true;
        }
        return false;
    }
    ElementInfo info{NoneInfo};
    SurfaceMesh *mesh{nullptr};

private:
    // if vertex/face, id1 is vertex id/face id, if edge, id1 and id2 are edge's vertices id
    int id1_{-1};
    int id2_{-1};
};

class SurfaceMeshDescriptor {
public:
    SurfaceMeshDescriptor(SurfaceMeshProxy *proxy);
    SurfaceMeshDescriptor(const SurfaceMeshDescriptor &desc);
    SurfaceMeshDescriptor(SurfaceMeshDescriptor &&desc) noexcept;
    SurfaceMeshDescriptor &operator=(const SurfaceMeshDescriptor &desc);
    SurfaceMeshDescriptor &operator=(SurfaceMeshDescriptor &&desc) noexcept;

    size_t vertexNum() const { return topo_.vertexNum(); }
    size_t edgeNum() const { return topo_.edgeNum(); }
    size_t faceNum() const { return topo_.faceNum(); }

    Eigen::Vector3f vertex(VertexId vid) const;

    const std::unordered_set<VertexId> &vertexIndice() const;

    const IndexFace &indexFace(FaceId fid) const;

    const std::unordered_map<FaceId, const BMeshFace *> &faces() const;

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

    void contractPair(VertexId vid_keep, VertexId vid_kill, const Eigen::Vector3f &new_pos);

private:
    /// \brief convert n-polygon to triangle faces
    IndexFace triangulate(FaceId id, const std::vector<VertexId> &boundry);
    BMesh topo_;
    BMeshMonitor monitor_;
    std::unordered_map<FaceId, const BMeshFace *> id_to_face_;
    std::unordered_map<const BMeshFace *, FaceId> face_to_id_;
    SurfaceMeshProxy *proxy_{nullptr};
};

class SurfaceMesh : public ShapeTrait3f {
public:
    // events for surface mesh
    struct TopologyUpdate {};

    struct AttributeUpdate {
        std::unordered_set<VertexAttrTag> attr_tags;
    };

    Eigen::Vector3f vertex(VertexId vid) const;

    const std::unordered_map<std::string, MeshGroup> &meshGroups() const { return proxy_.meshGroups(); }

    const std::unordered_set<VertexId> &vertexIndice() const { return proxy_.vertexIndice(); }
    /// \brief face triangles index of vertex attr
    const std::unordered_set<FaceId> &faceIndice() const { return proxy_.faceIndice(); }

    const IndexFace &indexFace(FaceId fid) const { return proxy_.indexFace(fid); }

    /// \brief expose descriptor to be editored, return nullptr when cooked
    const SurfaceMeshDescriptor *immutableDescriptor() const;

    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;
    std::unordered_map<VertexId, VertexAttr> faceVertexAttr(FaceId fid) const;

    const Eigen::Vector3f &center() const { return center_; }

    const SurfaceMeshAttrBuffer &attributeBuffer(const std::string &group_name = "") const;

    void buildBounds();
    /// \brief build bvh if neccessary
    void buildBVH();

    void buildCenter();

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

/// \brief Surface mesh which can only translate/rotate/scale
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
    void updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr);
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

    void contractPair(VertexId vid_keep, VertexId vid_kill, const Eigen::Vector3f &new_pos);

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