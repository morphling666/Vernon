#ifndef VERNON_MESH_TOPO_H
#define VERNON_MESH_TOPO_H

#include "geometry/common.h"
#include "utils/graph.h"
#include "utils/result.hpp"

namespace vernon {
namespace geometry {

/// \brief reference to blender bmesh https://developer.blender.org/docs/features/objects/mesh/bmesh/

struct BMeshVertex;
struct BMeshEdge;
struct BMeshPartialEdge;
struct BMeshFace;

struct BMeshVertex {
    BMeshVertex(VertexId vid) : vertex_id(vid) {}
    /// \brief check vertex adjacent region
    [[nodiscard]] bool isAdjacentManifold() const;

    VertexId vertex_id;
    // disk circle
    utils::DirectedGraph<BMeshVertex *> disk_link;

private:
    bool recursiveVisit(BMeshVertex *v, std::unordered_set<BMeshVertex *> &visited) const;
};

struct BMeshEdge {
    [[nodiscard]] UndirectedEdge edgeIndex() const;
    BMeshVertex *v1;
    BMeshVertex *v2;
    BMeshPartialEdge *pe;
};

/// \brief extension to halfedge, support radial circle info instead of edge pair
struct BMeshPartialEdge {
    std::vector<BMeshPartialEdge *> radialCircle();

    std::vector<BMeshPartialEdge *> faceCircle();

    [[nodiscard]] DirectedEdge edgeIndex() const;
    /// \brief radial circle edge number, must be larger and equal than 1
    [[nodiscard]] int radialSize() const;

    [[nodiscard]] int faceSize() const;

    [[nodiscard]] bool existInFaceCircle(const BMeshPartialEdge *pe) const;

    void appendToRadialCircle(BMeshPartialEdge *new_edge);

    BMeshVertex *v;
    BMeshEdge *e;
    BMeshFace *f;
    // radial circle
    BMeshPartialEdge *radial_prev;
    BMeshPartialEdge *radial_next;
    // face circle
    BMeshPartialEdge *prev;
    BMeshPartialEdge *next;
};

struct BMeshFace {
    FaceId face_id;
    // at least have a loop which is bound, others are holes
    // each loop only store one partial edge
    std::list<BMeshPartialEdge *> loops;
    // face may have holes, 1 + holes num
    int bound_count;
    // vertex number around the face
    int vertex_count;
};

class BMesh {
public:
    BMesh() = default;

    BMesh(const BMesh &mesh);

    BMesh(BMesh &&mesh) noexcept;

    BMesh &operator=(const BMesh &mesh);

    BMesh &operator=(BMesh &&mesh) noexcept;

    void addVertex(VertexId vid);

    void deleteVertex(VertexId vid);

    /// \brief add face in right-hand vertex sequence with holes
    void addFace(FaceId fid, const std::vector<VertexId> &ccw_bound,
                 const std::vector<std::vector<VertexId>> &holes = std::vector<std::vector<VertexId>>{});

    /// \brief delete face by id
    /// \return ok: vertex to be delete, err: face not exist, need not to delete
    Result<std::unordered_set<VertexId>, bool> removeFace(FaceId fid);

    /// \brief delete edge
    void removeEdge(const UndirectedEdge &undir_edge);

    void removeEdge(VertexId v1, VertexId v2);

    void clear();

    /// \brief check whether mesh is manifold, when all vertex is manifold on its adjacent region, mesh is manifold
    [[nodiscard]] bool isManifold() const;

    [[nodiscard]] const std::vector<std::unique_ptr<BMeshVertex>> &vertices() const;

    [[nodiscard]] const std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>> &edges() const;

    [[nodiscard]] const BMeshVertex *vertex(VertexId id) const;

    [[nodiscard]] const BMeshPartialEdge *partialEdge(VertexId a, VertexId b, FaceId fid) const;

    [[nodiscard]] std::vector<const BMeshPartialEdge *> partialEdges(VertexId a, VertexId b) const;

    [[nodiscard]] const BMeshEdge *edge(VertexId a, VertexId b) const;

    [[nodiscard]] const BMeshFace *face(FaceId id) const;

    /// \brief make vertex id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<VertexId, size_t> flattenVertexIndex() const;

    /// \brief make edge id to 0,1,2,3,..., assume key as positive direction
    [[nodiscard]] std::unordered_map<DirectedEdge, size_t> flattenEdgeIndex() const;

    /// \brief make face id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<FaceId, size_t> flattenFaceIndex() const;

    [[nodiscard]] size_t vertexNum() const;

    [[nodiscard]] size_t edgeNum() const;

    [[nodiscard]] size_t faceNum() const;

    ~BMesh() = default;

private:
    /// \brief add face in right-hand vertex sequence without holes
    void addLoopToFace(BMeshFace *f, const std::vector<VertexId> &bound_loop);

    // vertex
    std::vector<std::unique_ptr<BMeshVertex>> vertex_data_;
    std::unordered_map<VertexId, size_t> vid_to_offset_;
    // face
    std::vector<std::unique_ptr<BMeshFace>> face_data_;
    std::unordered_map<FaceId, size_t> fid_to_offset_;
    // partial edge
    std::unordered_map<DirectedEdge, std::unordered_map<FaceId, std::unique_ptr<BMeshPartialEdge>>> partial_edge_data_;
    // edge
    std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>> edge_data_;
};

} // namespace geometry
} // namespace vernon

#endif