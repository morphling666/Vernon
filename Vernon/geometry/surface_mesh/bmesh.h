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
    bool isAdjacentManifold() const {
        // no adjacent vertex which is manifold
        if (!disk_link.size())
            return false;

        for (auto &node : disk_link.nodes()) {
            std::unordered_set<BMeshVertex *> visited;
            BMeshVertex *adj_v = node.first;
            visited.insert(adj_v);
            bool res = recursiveVisit(adj_v, visited);
            if (!res)
                return false;
            // if exist one node can access all node with succ(), it is manifold
            if (visited.size() == disk_link.size())
                return true;
        }
        return false;
    }

    VertexId vertex_id;
    // disk circle
    utils::DirectedGraph<BMeshVertex *> disk_link;

private:
    bool recursiveVisit(BMeshVertex *v, std::unordered_set<BMeshVertex *> &visited) const {
        auto succ_nodes = disk_link.succ(v);
        if (!succ_nodes.size())
            return true;
        else if (succ_nodes.size() == 1) {
            BMeshVertex *adj_v = succ_nodes.begin()->first;
            if (visited.count(adj_v)) {
                // loop found
                return true;
            }
            visited.insert(adj_v);
            return recursiveVisit(adj_v, visited);
        }
        // have multiple succ node, must not be manifold
        return false;
    }
};

struct BMeshEdge {
    UndirectedEdge edgeIndex() const { return UndirectedEdge{v1->vertex_id, v2->vertex_id}; }
    BMeshVertex *v1;
    BMeshVertex *v2;
    BMeshPartialEdge *pe;
};

/// \brief extension to halfedge, support radial circle info instead of edge pair
struct BMeshPartialEdge {
    DirectedEdge edgeIndex() const {
        // std::cout << "v="<<v <<",e="<<e<<",f=" << f << std::endl;
        BMeshVertex *bv = (e->v1 == v) ? e->v2 : e->v1;
        // std::cout << "vid="<<v->vertex_id << std::endl;
        // std::cout << "bv="<<bv<<",id="<<bv->vertex_id << std::endl;
        return DirectedEdge{v->vertex_id, bv->vertex_id};
    }
    /// \brief radial circle edge number, must be larger and equal than 1
    int radialSize() const {
        const BMeshPartialEdge *tmp = this;
        int loop_size = 0;
        do {
            tmp = tmp->radial_next;
            ++loop_size;
        } while (tmp != this);
        return loop_size;
    }
    std::vector<BMeshPartialEdge *> radialCircle() {
        std::vector<BMeshPartialEdge *> circle;
        BMeshPartialEdge *tmp = this;
        do {
            circle.emplace_back(tmp);
            tmp = tmp->radial_next;
        } while (tmp != this);
        return circle;
    }
    int faceSize() const {
        const BMeshPartialEdge *tmp = this;
        int loop_size = 0;
        do {
            tmp = tmp->next;
            ++loop_size;
        } while (tmp != this);
        return loop_size;
    }
    std::vector<BMeshPartialEdge *> faceCircle() {
        std::vector<BMeshPartialEdge *> circle;
        BMeshPartialEdge *tmp = this;
        do {
            circle.emplace_back(tmp);
            // std::cout << "face=" << tmp << std::endl;
            tmp = tmp->next;
        } while (tmp != this);
        return circle;
    }
    bool existInFaceCircle(BMeshPartialEdge *pe) const {
        const BMeshPartialEdge *tmp = this;
        do {
            if (pe == tmp) {
                return true;
            }
            tmp = tmp->next;
        } while (tmp != this);
        return false;
    }
    void appendToRadialCircle(BMeshPartialEdge *new_edge) {
        // append after radial_prev
        BMeshPartialEdge *prev = radial_prev;
        prev->radial_next = new_edge;
        new_edge->radial_prev = prev;

        radial_prev = new_edge;
        new_edge->radial_next = this;
    }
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

    [[nodiscard]] const BMeshVertex *vertex(VertexId id) const;

    [[nodiscard]] const BMeshPartialEdge *partialEdge(VertexId a, VertexId b, FaceId fid) const;

    [[nodiscard]] std::vector<const BMeshPartialEdge *> partialEdges(VertexId a, VertexId b) const;

    [[nodiscard]] const BMeshEdge *edge(VertexId a, VertexId b) const;

    [[nodiscard]] const BMeshFace *face(FaceId id) const;

    /// \brief make vertex id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<VertexId, size_t> flattenVertexIndex() const;

    /// \brief make edge id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<UndirectedEdge, size_t> flattenEdgeIndex() const;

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