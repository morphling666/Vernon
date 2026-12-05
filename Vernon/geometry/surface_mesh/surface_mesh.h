#ifndef VERNON_GEOMETRY_SURFACE_MESH_H
#define VERNON_GEOMETRY_SURFACE_MESH_H

#include "geometry/surface_mesh/mesh_attributes.h"
#include "geometry/surface_mesh/mesh_change.h"

#include <array>
#include <functional>

namespace vernon::geometry {

class SurfaceMesh;

/// \brief the next corner of the corner's face
struct FaceStep {
    const SurfaceMesh *mesh;
    CornerIndex operator()(CornerIndex corner) const;
};
/// \brief the next edge around `point`
struct DiskStep {
    const SurfaceMesh *mesh;
    PointIndex point;
    EdgeIndex operator()(EdgeIndex edge) const;
};
/// \brief the next corner on the corner's edge
struct RadialStep {
    const SurfaceMesh *mesh;
    CornerIndex operator()(CornerIndex corner) const;
};

using FaceCorners = CycleRange<CornerIndex, FaceStep>;
using PointEdges = CycleRange<EdgeIndex, DiskStep>;
using EdgeCorners = CycleRange<CornerIndex, RadialStep>;

/// \brief The points of a face's corners in ccw order.
class FacePoints {
public:
    class Iterator {
    public:
        Iterator(FaceCorners::Iterator corner, const SurfaceMesh *mesh) : corner_(corner), mesh_(mesh) {}
        PointIndex operator*() const;
        Iterator &operator++() {
            ++corner_;
            return *this;
        }
        bool operator!=(const Iterator &other) const { return corner_ != other.corner_; }

    private:
        FaceCorners::Iterator corner_;
        const SurfaceMesh *mesh_;
    };

    FacePoints(FaceCorners corners, const SurfaceMesh *mesh) : corners_(std::move(corners)), mesh_(mesh) {}

    Iterator begin() const { return {corners_.begin(), mesh_}; }
    Iterator end() const { return {corners_.end(), mesh_}; }
    std::vector<PointIndex> collect() const;

private:
    FaceCorners corners_;
    const SurfaceMesh *mesh_;
};

/// \brief Navigation over a mesh's radial-edge adjacency (Weiler): a disk cycle of edges around each point and a
/// radial cycle of corners around each edge, any number of faces per edge. It borrows the mesh, which must keep the
/// adjacency and its topology while the view is used.
class RadialEdgeAdjacency {
public:
    FaceIndex cornerFace(CornerIndex corner) const;
    CornerIndex cornerPrev(CornerIndex corner) const;
    /// \brief any edge at the point, invalid for an isolated point
    EdgeIndex pointEdge(PointIndex point) const;
    /// \brief any corner on the edge, invalid for a wire
    CornerIndex edgeCorner(EdgeIndex edge) const;

    PointEdges pointEdges(PointIndex point) const;
    EdgeCorners edgeCorners(EdgeIndex edge) const;
    /// \brief the corners at the point, one per face around it
    std::vector<CornerIndex> pointCorners(PointIndex point) const;
    std::vector<FaceIndex> pointFaces(PointIndex point) const;
    std::vector<PointIndex> pointNeighbors(PointIndex point) const;
    usize edgeFaceCount(EdgeIndex edge) const;
    Option<EdgeIndex> findEdge(PointIndex a, PointIndex b) const;

    /// \brief true when the faces around the point form a single fan (open or closed) that covers every edge of the
    /// point; a point without edges is not manifold
    bool isManifold(PointIndex point) const;
    bool isManifold() const;

private:
    friend class SurfaceMesh;
    explicit RadialEdgeAdjacency(const SurfaceMesh &mesh) : mesh_(&mesh) {}

    const SurfaceMesh *mesh_;
};

/// \brief A polygon surface whose topology and data are all columns of one `MeshAttributes` store (see
/// specs/geometry/design.md, "Surface mesh"). Every domain is dense, [0, count): removing an element moves the
/// domain's last element into its slot. A face is a ccw cycle of at least 3 corners over distinct points; each corner
/// names its point and the edge to the next corner's point. Isolated points, edges without faces and edges with
/// any number of faces are valid.
///
/// Local edits keep the radial-edge adjacency, building it when absent; bulk edits rebuild it when it was present.
/// Copies share every column until either side writes it.
class SurfaceMesh {
public:
    enum class Dangling : u8 {
        /// \brief keep the edges and points the removed faces used, as wires and isolated points
        Keep,
        /// \brief remove the edges and points the removed faces used that nothing uses any more
        Remove,
    };

    struct FaceEdit {
        FaceIndex face;
        ElementMoves moves;
    };

    SurfaceMesh();

    /// \brief face f has `face_sizes[f]` corners, taken in order from `corner_points`, so the corners of face f are
    /// numbered contiguously in the given order. Edges are numbered in the order corners first use them.
    static Result<SurfaceMesh, std::string> fromPolygons(std::vector<Eigen::Vector3f> positions,
                                                         const std::vector<u32> &face_sizes,
                                                         const std::vector<PointIndex> &corner_points);

    usize pointCount() const { return attributes_.size(AttributeDomain::Point); }
    usize edgeCount() const { return attributes_.size(AttributeDomain::Edge); }
    usize cornerCount() const { return attributes_.size(AttributeDomain::Corner); }
    usize faceCount() const { return attributes_.size(AttributeDomain::Face); }

    IndexSpan<PointIndex> points() const { return {0, static_cast<u32>(pointCount())}; }
    IndexSpan<EdgeIndex> edges() const { return {0, static_cast<u32>(edgeCount())}; }
    IndexSpan<CornerIndex> corners() const { return {0, static_cast<u32>(cornerCount())}; }
    IndexSpan<FaceIndex> faces() const { return {0, static_cast<u32>(faceCount())}; }

    const std::vector<PointIndex> &cornerPoints() const { return column<PointIndex>(Reserved::CornerPoint); }
    const std::vector<EdgeIndex> &cornerEdges() const { return column<EdgeIndex>(Reserved::CornerEdge); }
    /// \brief unordered: each pair holds the points in the order they were joined
    const std::vector<std::array<PointIndex, 2>> &edgePoints() const {
        return column<std::array<PointIndex, 2>>(Reserved::EdgePoints);
    }

    PointIndex cornerPoint(CornerIndex corner) const { return cornerPoints()[corner.value]; }
    /// \brief the edge from this corner's point to the next corner's point
    EdgeIndex cornerEdge(CornerIndex corner) const { return cornerEdges()[corner.value]; }
    CornerIndex cornerNext(CornerIndex corner) const { return column<CornerIndex>(Reserved::CornerNext)[corner.value]; }
    const std::array<PointIndex, 2> &edgePoints(EdgeIndex edge) const { return edgePoints()[edge.value]; }
    PointIndex otherPoint(EdgeIndex edge, PointIndex point) const;

    CornerIndex faceFirst(FaceIndex face) const { return column<CornerIndex>(Reserved::FaceFirst)[face.value]; }
    u32 faceSize(FaceIndex face) const { return column<u32>(Reserved::FaceSize)[face.value]; }
    /// \brief the face's corners in ccw order from `faceFirst`
    FaceCorners faceCorners(FaceIndex face) const { return {faceFirst(face), FaceStep{this}}; }
    FacePoints facePoints(FaceIndex face) const { return {faceCorners(face), this}; }
    /// \brief `triangulatePolygon` of the face's corners: every consumer of triangles (tangents, charts, render
    /// streams) uses this one so that what is derived from triangles matches what is drawn
    std::vector<std::array<CornerIndex, 3>> faceTriangles(FaceIndex face) const;
    /// \brief appends `faceTriangles(face)` to `triangles`, allocating only for faces other than triangles and convex
    /// quads
    void appendFaceTriangles(FaceIndex face, std::vector<std::array<CornerIndex, 3>> &triangles) const;
    /// \brief Newell normal: the best-fit plane normal of a non-planar polygon, twice the area long for a planar one,
    /// zero for a degenerate one
    Eigen::Vector3f faceNormal(FaceIndex face) const;

    bool hasRadialEdgeAdjacency() const { return attributes_.hasReserved(Reserved::PointEdge); }
    /// \brief none unless built: a const mesh never builds it
    Option<RadialEdgeAdjacency> radialEdgeAdjacency() const;
    /// \brief builds the adjacency when absent; it stays until released
    RadialEdgeAdjacency buildRadialEdgeAdjacency();
    void releaseRadialEdgeAdjacency();

    /// \brief data columns can be added, removed and written; element counts follow the topology
    MeshAttributes &attributes() { return attributes_; }
    const MeshAttributes &attributes() const { return attributes_; }
    const std::vector<Eigen::Vector3f> &positions() const { return attributes_.positions(); }

    // Local edits. Each builds the adjacency when absent and keeps it; added elements take each column's fill.

    PointIndex addPoint(const Eigen::Vector3f &position = Eigen::Vector3f::Zero());
    /// \brief returns the existing edge when the points are already joined
    Result<EdgeIndex, std::string> addEdge(PointIndex a, PointIndex b);
    /// \brief adds a simple polygon (at least 3 distinct points) in ccw order, creating missing edges; the corners
    /// of `faceCorners(face)` lie on `ccw` in order
    Result<FaceIndex, std::string> addFace(const std::vector<PointIndex> &ccw);
    Result<ElementMoves, std::string> removeFace(FaceIndex face, Dangling dangling = Dangling::Remove);
    /// \brief removes the edge and every face around it; its points stay
    Result<ElementMoves, std::string> removeEdge(EdgeIndex edge);
    /// \brief removes the point with every edge and face around it
    Result<ElementMoves, std::string> removePoint(PointIndex point);
    /// \brief replaces a connected set of faces by one face bounded by their outer boundary, with the corner
    /// attributes of the boundary corners and the face attributes of `faces.front()`; internal edges and the points
    /// they leave without edges are removed. Rejects sets whose boundary is not one simple cycle (disjoint faces,
    /// holes, faces meeting at a point) or that share a non-manifold edge.
    Result<FaceEdit, std::string> joinFaces(const std::vector<FaceIndex> &faces);
    /// \brief joins the two faces of a manifold edge
    Result<FaceEdit, std::string> dissolveEdge(EdgeIndex edge);
    /// \brief moves every corner and edge of `kill` onto `keep` and removes `kill`. Faces that become degenerate or
    /// non-simple are dropped; re-created edges take the attributes of the edges of `kill` they replace, and edges
    /// `keep` already had keep theirs. The point attributes of `keep` are unchanged.
    Result<ElementMoves, std::string> mergePoints(PointIndex keep, PointIndex kill);

    // Bulk edits. Each renumbers every domain in order and keeps the adjacency present exactly when it was.

    /// \brief Point p becomes point `target[p]`, which keeps its attributes and must target itself; points that
    /// target another are removed. Consecutive corners of a face that land on one point collapse into the corner
    /// whose point was not moved (the first when both were). Faces left with fewer than 3 points or a repeated point
    /// are removed. An edge whose ends meet is removed, and edges that now join the same points merge into the
    /// lowest-numbered one, which keeps its attributes.
    Result<ElementRemap, std::string> remapPoints(const std::vector<PointIndex> &target,
                                                  Dangling dangling = Dangling::Remove);
    /// \brief removes the faces whose `remove` entry is nonzero
    Result<ElementRemap, std::string> removeFaces(const std::vector<u8> &remove, Dangling dangling = Dangling::Remove);

    /// \brief runs `edit` while journaling every column change it makes. When `edit` fails, the changes are applied
    /// back and the mesh is unchanged. Recordings do not nest.
    Result<MeshChange, std::string> record(const std::function<Result<Unit, std::string>(SurfaceMesh &)> &edit);

    Result<Unit, std::string> validate() const;

private:
    friend class MeshChange;
    friend class RadialEdgeAdjacency;
    friend struct DiskStep;
    friend struct RadialStep;
    using Reserved = MeshAttributes::Reserved;

    template <typename T> const std::vector<T> &column(Reserved reserved) const {
        return attributes_.reserved<T>(reserved);
    }
    template <typename T> void put(Reserved reserved, u32 index, const T &value) {
        attributes_.setReserved<T>(reserved, index, value);
    }

    /// \brief the endpoint slot (0 or 1) of `point` in the edge's `edge_points` and disk links
    usize endSlot(EdgeIndex edge, PointIndex point) const { return edgePoints(edge)[0] == point ? 0 : 1; }
    EdgeIndex diskNext(EdgeIndex edge, PointIndex point) const;
    EdgeIndex diskPrev(EdgeIndex edge, PointIndex point) const;
    void setDisk(Reserved links, EdgeIndex edge, PointIndex point, EdgeIndex value);
    void diskInsert(EdgeIndex edge, PointIndex point);
    void diskRemove(EdgeIndex edge, PointIndex point);
    void radialInsert(CornerIndex corner);
    void radialRemove(CornerIndex corner);

    EdgeIndex appendEdge(PointIndex a, PointIndex b);
    /// \brief `ccw` is a simple polygon over existing points; the adjacency exists
    FaceIndex appendFace(const std::vector<PointIndex> &ccw);
    /// \brief copies the data columns of `sources` (corner i of the result's cycle from `corners[i]`) and of
    /// `source_face` onto the face
    void copyFaceData(FaceIndex face, const std::vector<CornerIndex> &corners, FaceIndex source_face);

    // Slot removal: the element must already be unreferenced (a corner unlinked from its edge, a face without
    // corners, an edge without corners and out of both disks, a point without edges). The last element moves into
    // the slot and every reference to it is patched.
    void removeCornerSlot(CornerIndex corner, ElementMoves &moves);
    void removeFaceSlot(FaceIndex face, ElementMoves &moves);
    void removeEdgeSlot(EdgeIndex edge, ElementMoves &moves);
    void removePointSlot(PointIndex point, ElementMoves &moves);
    void killFace(FaceIndex face, ElementMoves &moves);
    void killEdge(EdgeIndex edge, ElementMoves &moves);
    void killPoint(PointIndex point, ElementMoves &moves);

    /// \brief A bulk edit in old indices: each old point and edge names the old element it becomes (itself when it
    /// stays, invalid when removed), and `faces` lists the kept faces in order with their corners.
    struct BulkPlan {
        struct Face {
            FaceIndex source;
            std::vector<CornerIndex> corners;
            // the old edge each new corner's outgoing edge becomes
            std::vector<EdgeIndex> edges;
        };
        std::vector<PointIndex> point_target;
        std::vector<EdgeIndex> edge_target;
        std::vector<Face> faces;
        // faces removed by the edit, whose edges and points `Dangling::Remove` removes when unused
        std::vector<FaceIndex> dropped;
    };
    ElementRemap rebuild(BulkPlan plan, Dangling dangling);

    Result<Unit, std::string> validateAdjacency() const;

    MeshAttributes attributes_;
};

inline CornerIndex FaceStep::operator()(CornerIndex corner) const { return mesh->cornerNext(corner); }

inline EdgeIndex DiskStep::operator()(EdgeIndex edge) const { return mesh->diskNext(edge, point); }

inline CornerIndex RadialStep::operator()(CornerIndex corner) const {
    return mesh->column<CornerIndex>(SurfaceMesh::Reserved::CornerRadialNext)[corner.value];
}

inline PointIndex FacePoints::Iterator::operator*() const { return mesh_->cornerPoint(*corner_); }

} // namespace vernon::geometry

#endif
