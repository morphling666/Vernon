#ifndef VERNON_MESH_TOPO_H
#define VERNON_MESH_TOPO_H

#include "geometry/common.h"
#include "utils/graph.h"

namespace vernon::geometry {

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
    /// Disk link (link of the vertex): a directed graph whose nodes are the *adjacent*
    /// vertices (neighbors connected by an edge). An edge (a, b) exists iff a and b
    /// are consecutive on some face (i.e. there is a face containing this vertex with
    /// ... a - this - b ... in CCW order). Example: face {0,1,2,3,4} and edge {0,5}
    /// give vertex 0 three nodes (1, 4, 5) but only one edge (1, 4). Manifold at this
    /// vertex: walk the graph from any node; if one cycle visits every node, it is manifold.
    utils::DirectedGraph<BMeshVertex *> disk_link;

private:
    bool recursiveVisit(BMeshVertex *v, std::unordered_set<BMeshVertex *> &visited) const;
};

struct BMeshEdge {
    [[nodiscard]] UndirectedEdge edgeIndex() const;

    void appendToRadialCircle(BMeshPartialEdge *new_pe);

    BMeshVertex *v1{nullptr};
    BMeshVertex *v2{nullptr};
    BMeshPartialEdge *pe{nullptr};
};

/// \brief Loop(L), extension to halfedge, support radial circle info instead of edge pair
struct BMeshPartialEdge {
    std::vector<BMeshPartialEdge *> radialCircle();

    std::vector<BMeshPartialEdge *> faceCircle();

    std::vector<const BMeshPartialEdge *> radialCircle() const;

    std::vector<const BMeshPartialEdge *> faceCircle() const;

    [[nodiscard]] DirectedEdge edgeIndex() const;
    /// \brief radial circle edge number, must be larger and equal than 1
    [[nodiscard]] int radialSize() const;

    [[nodiscard]] int faceSize() const;

    [[nodiscard]] bool existInFaceCircle(const BMeshPartialEdge *pe) const;

    void appendToRadialCircle(BMeshPartialEdge *new_edge);

    BMeshVertex *v{nullptr};
    BMeshEdge *e{nullptr};
    BMeshFace *f{nullptr};
    // radial circle
    BMeshPartialEdge *radial_prev{nullptr};
    BMeshPartialEdge *radial_next{nullptr};
    // face circle
    BMeshPartialEdge *prev{nullptr};
    BMeshPartialEdge *next{nullptr};
};

struct BMeshFace {
    [[nodiscard]] int loopNum() const;
    [[nodiscard]] int holeNum() const;

    std::vector<VertexId> getBoundaryLoop() const;
    std::vector<std::vector<VertexId>> getLoops() const;
    // at least have a loop which is bound, others are holes
    // each loop only store one partial edge
    // each loop is simple without vertex repeat and at least 3 vertex
    std::list<BMeshPartialEdge *> loops;
};

struct BMeshMonitor {
    void reset() {
        killed_faces.clear();
        killed_edges.clear();
        killed_vertices.clear();

        maked_faces.clear();
        maked_edges.clear();
        maked_vertices.clear();
    }
    // killed face/edge/vertices
    std::unordered_set<const BMeshFace *> killed_faces;
    std::unordered_set<UndirectedEdge> killed_edges;
    std::unordered_set<VertexId> killed_vertices;

    // maked face/edge/vertices
    std::unordered_set<const BMeshFace *> maked_faces;
    std::unordered_set<UndirectedEdge> maked_edges;
    std::unordered_set<VertexId> maked_vertices;
};

/// \brief non-manifold compatible mesh
/// Invariants: Each face has no hole(loop size always 1),
/// each loop should be simple loop(not allow repeated vertex and at leat 3 vertex)
class BMesh {
public:
    BMesh() = default;

    BMesh(const BMesh &mesh);

    BMesh(BMesh &&mesh) noexcept;

    BMesh &operator=(const BMesh &mesh);

    BMesh &operator=(BMesh &&mesh) noexcept;

    /// \brief dump changes
    void setMonitor(BMeshMonitor *monitor);

    // === Editing operations ===
    void addVertex(VertexId vid);

    /// \brief add face in right-hand vertex sequence with boundry
    BMeshFace *addFace(const std::vector<VertexId> &ccw_bound);

    /// \brief remove face, if aggressive is true, will remove all dangling edges and vertices
    /// otherwise, will only remove the face and keep the adjacent edges and vertices
    void removeFace(const BMeshFace *face, bool aggressive = true);

    /// \brief joint faces and remove internal edges
    /// Pre-condition: faces must be connected
    BMeshFace *joinFaces(const std::vector<BMeshFace *> &faces);

    /// \brief Join two faces of shared edge. Requires exactly 2 adjacent faces that share only this one
    /// edge. Reject otherwise
    BMeshFace *dissolveEdge(VertexId v1, VertexId v2);

    /// \brief Removes the edge AND all adjacent faces.
    void killEdge(VertexId v1, VertexId v2);

    /// \brief merge two vertices and keep the vertex with id vid_keep
    void mergeVertices(VertexId vid_keep, VertexId vid_remove);

    /// Returns empty string when all invariants hold, otherwise a description
    /// of the first violation found.
    [[nodiscard]] std::string validate() const;

    void clear();

    /// \brief check whether mesh is manifold, when all vertex is manifold on its adjacent region, mesh is manifold
    [[nodiscard]] bool isManifold() const;

    [[nodiscard]] const std::vector<std::unique_ptr<BMeshVertex>> &vertices() const;

    [[nodiscard]] const std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>> &edges() const;

    [[nodiscard]] const std::vector<std::unique_ptr<BMeshFace>> &faces() const;

    [[nodiscard]] const BMeshVertex *vertex(VertexId id) const;

    [[nodiscard]] const BMeshEdge *edge(VertexId a, VertexId b) const;

    [[nodiscard]] const BMeshPartialEdge *partialEdge(VertexId a, VertexId b, const BMeshFace *face) const;

    [[nodiscard]] std::vector<const BMeshPartialEdge *> partialEdges(VertexId a, VertexId b) const;

    [[nodiscard]] size_t vertexNum() const;

    [[nodiscard]] size_t edgeNum() const;

    [[nodiscard]] size_t faceNum() const;

    ~BMesh() = default;

private:
    /// Euler-like operators: M represents make, K represents kill
    /// E represents edge, V represents vertex, F represents face, L represents loop

    /// \brief Create vertex if not exist, otherwise return existing vertex
    /// Post-condition:
    /// Case0: vertex exists, ∆(V)=0, ∆(E)=0, ∆(F)=0
    /// Case1: vertex not exists, ∆(V)=1, ∆(E)=0, ∆(F)=0
    BMeshVertex *makeVertex(VertexId vid);

    /// \brief Kill vertex and kill all adjacent edges and faces
    /// Post-condition:
    /// Case0: vertex not exists, ∆(V)=0, ∆(E)=0, ∆(F)=0
    /// Case1: vertex exists, ∆(V)=-1, ∆(E)=-NE, ∆(F)=-NF, NE: adjacent edges, NF: adjacent faces
    void killVertex(VertexId vid);

    /// \brief Create edge if not exist, otherwise return existing edge
    /// Post-condition:
    /// Case0: edge exists, ∆(V)=0, ∆(E)=0, ∆(F)=0
    /// Case1: edge not exists, ∆(V)=0, ∆(E)=1, ∆(F)=0
    [[nodiscard]] BMeshEdge *makeEdge(BMeshVertex *v1, BMeshVertex *v2);

    /// \brief Kill edge and kill all radial faces
    /// Post-condition:
    /// Case0: edge not exists, ∆(V)=0, ∆(E)=0, ∆(F)=0
    /// Case1: edge exists, ∆(V)=0, ∆(E)=-1, ∆(F)=-NF, NF: radial faces
    void killEdge(const BMeshEdge *edge);

    /// \brief Create face with boundry loop
    /// Post-condition: ∆(V)=0, ∆(E)=0, ∆(F)=1, ∆(L)=1
    BMeshFace *makeFace(const std::vector<VertexId> &ccw_boun);

    /// \brief Kill face but keep edges and vertices
    /// Post-condition: ∆(V)=0, ∆(E)=0, ∆(F)=-1, ∆(L)=-1
    void killFace(const BMeshFace *face);

    /// \brief Kill face and kill dangling edges and vertices
    /// Post-condition: ∆(V)=-NV, ∆(E)=-NE, ∆(F)=-1, ∆(L)=-1,
    /// NV: dangling vertex, NE: dangling edges
    void killFaceAggressive(const BMeshFace *face);

    /// \brief Create loop with vertex sequence in face, add edges if not exist
    /// Pre-condition: Vertex sequence must be simple loop(not allow repeated vertex and at leat 3 vertex)
    /// Post-condition: ∆(V)=0, ∆(E)=NE, ∆(F)=0, ∆(L)=1, NE: number of edges have not been created
    void makeLoop(BMeshFace *face, const std::vector<VertexId> &simple_loop);

    /// \brief Split edge and make vertex
    /// Pre-condition: v_new is not endpoint of edge and not exist
    /// Post-condition: ∆(V)=1, ∆(E)=1, ∆(F)=0, ∆(L)=0
    BMeshVertex *splitEdgeMakeVertex(BMeshEdge *edge, VertexId v_new);

    /// \brief Split face and make edge
    /// Pre-condition: face without holes and v1 and v2 are not adjacent
    /// Post-condition: ∆(V)=0, ∆(E)=1, ∆(F)=1, ∆(L)=0
    BMeshEdge *splitFaceMakeEdge(BMeshFace *face, VertexId v1, VertexId v2);

    /// \brief Edge contraction
    /// Pre-condition: v_keep is one of vertex on e_kill
    /// Post-condition: ∆(V)=-1, ∆(E)=-1, ∆(F)=-NF
    void joinVertexKillEdge(BMeshEdge *e_kill, BMeshVertex *v_keep);

    /// \brief Connect two disjoint vertices
    /// Pre-condition: v_keep and v_kill are disjoint
    /// Post-condition: ∆(V)=-1, ∆(E)=0, ∆(F)=-NF
    bool spliceVertex(BMeshVertex *v_keep, BMeshVertex *v_kill);

    // vertex
    std::vector<std::unique_ptr<BMeshVertex>> vertex_data_;
    std::unordered_map<VertexId, size_t> vid_to_offset_;
    // face
    std::vector<std::unique_ptr<BMeshFace>> face_data_;
    std::unordered_map<const BMeshFace *, size_t> face_offset_;
    // partial edge
    std::unordered_map<DirectedEdge, std::unordered_map<const BMeshFace *, std::unique_ptr<BMeshPartialEdge>>>
        partial_edge_data_;
    // edge
    std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>> edge_data_;

    BMeshMonitor *monitor_{nullptr};
};

} // namespace vernon::geometry

#endif