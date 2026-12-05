#include "surface_mesh.h"

#include "polygon_triangulation.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace vernon::geometry {

namespace {

std::string text(usize value) { return std::to_string(value); }

u64 pairKey(PointIndex a, PointIndex b) {
    const u64 low = std::min(a.value, b.value);
    const u64 high = std::max(a.value, b.value);
    return (high << 32U) | low;
}

bool repeatsAPoint(std::vector<PointIndex> points) {
    std::sort(points.begin(), points.end());
    return std::adjacent_find(points.begin(), points.end()) != points.end();
}

template <typename T> std::unique_ptr<ColumnValues> values(std::vector<T> elements) {
    return std::make_unique<TypedColumnValues<T>>(std::move(elements));
}

template <typename Key> using KeyedColumns = std::vector<std::pair<Key, std::unique_ptr<ColumnValues>>>;

template <typename Key> void appendColumns(KeyedColumns<Key> & /*columns*/) {}

template <typename Key, typename... Rest>
void appendColumns(KeyedColumns<Key> &columns, Key key, std::unique_ptr<ColumnValues> column, Rest &&...rest) {
    columns.emplace_back(key, std::move(column));
    appendColumns(columns, std::forward<Rest>(rest)...);
}

// Takes alternating keys and columns; a braced list cannot hold the move-only columns.
template <typename Key, typename... Rest>
KeyedColumns<Key> keyedColumns(Key key, std::unique_ptr<ColumnValues> column, Rest &&...rest) {
    KeyedColumns<Key> columns;
    appendColumns(columns, key, std::move(column), std::forward<Rest>(rest)...);
    return columns;
}

} // namespace

std::vector<PointIndex> FacePoints::collect() const {
    std::vector<PointIndex> result;
    for (const PointIndex point : *this) {
        result.push_back(point);
    }
    return result;
}

FaceIndex RadialEdgeAdjacency::cornerFace(CornerIndex corner) const {
    return mesh_->column<FaceIndex>(SurfaceMesh::Reserved::CornerFace)[corner.value];
}

CornerIndex RadialEdgeAdjacency::cornerPrev(CornerIndex corner) const {
    return mesh_->column<CornerIndex>(SurfaceMesh::Reserved::CornerPrev)[corner.value];
}

EdgeIndex RadialEdgeAdjacency::pointEdge(PointIndex point) const {
    return mesh_->column<EdgeIndex>(SurfaceMesh::Reserved::PointEdge)[point.value];
}

CornerIndex RadialEdgeAdjacency::edgeCorner(EdgeIndex edge) const {
    return mesh_->column<CornerIndex>(SurfaceMesh::Reserved::EdgeCorner)[edge.value];
}

PointEdges RadialEdgeAdjacency::pointEdges(PointIndex point) const {
    return {pointEdge(point), DiskStep{mesh_, point}};
}

EdgeCorners RadialEdgeAdjacency::edgeCorners(EdgeIndex edge) const { return {edgeCorner(edge), RadialStep{mesh_}}; }

std::vector<CornerIndex> RadialEdgeAdjacency::pointCorners(PointIndex point) const {
    // A simple face has exactly one corner at the point, and that corner's outgoing edge is an edge of the point.
    std::vector<CornerIndex> result;
    for (const EdgeIndex edge : pointEdges(point)) {
        for (const CornerIndex corner : edgeCorners(edge)) {
            if (mesh_->cornerPoint(corner) == point) {
                result.push_back(corner);
            }
        }
    }
    return result;
}

std::vector<FaceIndex> RadialEdgeAdjacency::pointFaces(PointIndex point) const {
    std::vector<FaceIndex> result;
    for (const CornerIndex corner : pointCorners(point)) {
        result.push_back(cornerFace(corner));
    }
    return result;
}

std::vector<PointIndex> RadialEdgeAdjacency::pointNeighbors(PointIndex point) const {
    std::vector<PointIndex> result;
    for (const EdgeIndex edge : pointEdges(point)) {
        result.push_back(mesh_->otherPoint(edge, point));
    }
    return result;
}

usize RadialEdgeAdjacency::edgeFaceCount(EdgeIndex edge) const {
    usize count = 0;
    for ([[maybe_unused]] const CornerIndex corner : edgeCorners(edge)) {
        ++count;
    }
    return count;
}

Option<EdgeIndex> RadialEdgeAdjacency::findEdge(PointIndex a, PointIndex b) const {
    if (!a.valid() || !b.valid() || a.value >= mesh_->pointCount() || b.value >= mesh_->pointCount()) {
        return none;
    }
    for (const EdgeIndex edge : pointEdges(a)) {
        if (mesh_->otherPoint(edge, a) == b) {
            return edge;
        }
    }
    return none;
}

bool RadialEdgeAdjacency::isManifold(PointIndex point) const {
    const std::vector<EdgeIndex> edges = pointEdges(point).collect();
    if (edges.empty()) {
        return false;
    }
    // Each corner at the point links its previous neighbour to its next one; the fan is one chain or cycle of these
    // links through every neighbour.
    std::unordered_map<u32, u32> successor;
    for (const CornerIndex corner : pointCorners(point)) {
        const u32 prev = mesh_->cornerPoint(cornerPrev(corner)).value;
        const u32 next = mesh_->cornerPoint(mesh_->cornerNext(corner)).value;
        if (!successor.emplace(prev, next).second) {
            return false;
        }
    }
    for (const EdgeIndex edge : edges) {
        const u32 start = mesh_->otherPoint(edge, point).value;
        std::unordered_set<u32> visited{start};
        u32 current = start;
        for (auto iter = successor.find(current); iter != successor.end(); iter = successor.find(current)) {
            if (!visited.insert(iter->second).second) {
                break;
            }
            current = iter->second;
        }
        if (visited.size() == edges.size()) {
            return true;
        }
    }
    return false;
}

bool RadialEdgeAdjacency::isManifold() const {
    for (const PointIndex point : mesh_->points()) {
        if (!isManifold(point)) {
            return false;
        }
    }
    return true;
}

SurfaceMesh::SurfaceMesh() {
    attributes_.addReserved<PointIndex>(Reserved::CornerPoint, {});
    attributes_.addReserved<EdgeIndex>(Reserved::CornerEdge, {});
    attributes_.addReserved<CornerIndex>(Reserved::CornerNext, {});
    attributes_.addReserved<CornerIndex>(Reserved::FaceFirst, {});
    attributes_.addReserved<u32>(Reserved::FaceSize, {});
    attributes_.addReserved<std::array<PointIndex, 2>>(Reserved::EdgePoints, {});
}

Result<SurfaceMesh, std::string> SurfaceMesh::fromPolygons(std::vector<Eigen::Vector3f> positions,
                                                           const std::vector<u32> &face_sizes,
                                                           const std::vector<PointIndex> &corner_points) {
    const usize corner_count = std::accumulate(face_sizes.begin(), face_sizes.end(), usize{0});
    if (corner_count != corner_points.size()) {
        return Err("face sizes add up to " + text(corner_count) + " corners, got " + text(corner_points.size()));
    }
    std::vector<CornerIndex> corner_next(corner_count);
    std::vector<CornerIndex> face_first;
    face_first.reserve(face_sizes.size());
    u32 first = 0;
    for (usize face = 0; face < face_sizes.size(); ++face) {
        const u32 size = face_sizes[face];
        if (size < 3) {
            return Err("face " + text(face) + " has fewer than 3 corners");
        }
        std::vector<PointIndex> points(corner_points.begin() + first, corner_points.begin() + first + size);
        for (const PointIndex point : points) {
            if (!point.valid() || point.value >= positions.size()) {
                return Err("face " + text(face) + " names a point outside the mesh");
            }
        }
        if (repeatsAPoint(points)) {
            return Err("face " + text(face) + " repeats a point");
        }
        for (u32 i = 0; i < size; ++i) {
            corner_next[first + i] = CornerIndex(first + (i + 1) % size);
        }
        face_first.emplace_back(first);
        first += size;
    }

    std::unordered_map<u64, u32> edge_of_pair;
    std::vector<std::array<PointIndex, 2>> edge_points;
    std::vector<EdgeIndex> corner_edges(corner_count);
    for (u32 corner = 0; corner < corner_count; ++corner) {
        const PointIndex from = corner_points[corner];
        const PointIndex to = corner_points[corner_next[corner].value];
        auto [iter, inserted] = edge_of_pair.emplace(pairKey(from, to), static_cast<u32>(edge_points.size()));
        if (inserted) {
            edge_points.push_back({from, to});
        }
        corner_edges[corner] = EdgeIndex(iter->second);
    }

    SurfaceMesh mesh;
    const usize point_count = positions.size();
    mesh.attributes_.resize(AttributeDomain::Point, point_count);
    mesh.attributes_.writable(attributes::position).unwrap().get() = std::move(positions);
    auto identity = [](usize count) {
        std::vector<u32> sources(count);
        std::iota(sources.begin(), sources.end(), 0U);
        return sources;
    };
    const usize edge_count = edge_points.size();
    mesh.attributes_.resize(AttributeDomain::Edge, edge_count);
    mesh.attributes_.replaceDomain(AttributeDomain::Edge, identity(edge_count),
                                   keyedColumns(Reserved::EdgePoints, values(std::move(edge_points))));
    mesh.attributes_.resize(AttributeDomain::Corner, corner_count);
    mesh.attributes_.replaceDomain(AttributeDomain::Corner, identity(corner_count),
                                   keyedColumns(Reserved::CornerPoint, values(corner_points), Reserved::CornerEdge,
                                                values(std::move(corner_edges)), Reserved::CornerNext,
                                                values(std::move(corner_next))));
    const usize face_count = face_sizes.size();
    mesh.attributes_.resize(AttributeDomain::Face, face_count);
    mesh.attributes_.replaceDomain(
        AttributeDomain::Face, identity(face_count),
        keyedColumns(Reserved::FaceFirst, values(std::move(face_first)), Reserved::FaceSize, values(face_sizes)));
    return Ok(std::move(mesh));
}

PointIndex SurfaceMesh::otherPoint(EdgeIndex edge, PointIndex point) const {
    const auto &ends = edgePoints(edge);
    return ends[0] == point ? ends[1] : ends[0];
}

std::vector<std::array<CornerIndex, 3>> SurfaceMesh::faceTriangles(FaceIndex face) const {
    std::vector<std::array<CornerIndex, 3>> result;
    appendFaceTriangles(face, result);
    return result;
}

void SurfaceMesh::appendFaceTriangles(FaceIndex face, std::vector<std::array<CornerIndex, 3>> &triangles) const {
    const u32 size = faceSize(face);
    const CornerIndex first = faceFirst(face);
    if (size == 3) {
        const CornerIndex second = cornerNext(first);
        triangles.push_back({first, second, cornerNext(second)});
        return;
    }
    if (size == 4) {
        std::array<CornerIndex, 4> corners{first, CornerIndex{}, CornerIndex{}, CornerIndex{}};
        std::array<Eigen::Vector3f, 4> quad;
        for (usize i = 0; i < 4; ++i) {
            if (i > 0) {
                corners[i] = cornerNext(corners[i - 1]);
            }
            quad[i] = positions()[cornerPoint(corners[i]).value];
        }
        if (const auto split = triangulateConvexQuad(quad)) {
            for (const std::array<u32, 3> &triangle : *split) {
                triangles.push_back({corners[triangle[0]], corners[triangle[1]], corners[triangle[2]]});
            }
            return;
        }
    }
    const std::vector<CornerIndex> corners = faceCorners(face).collect();
    std::vector<Eigen::Vector3f> polygon;
    polygon.reserve(corners.size());
    for (const CornerIndex corner : corners) {
        polygon.push_back(positions()[cornerPoint(corner).value]);
    }
    for (const std::array<u32, 3> &triangle : triangulatePolygon(polygon)) {
        triangles.push_back({corners[triangle[0]], corners[triangle[1]], corners[triangle[2]]});
    }
}

Eigen::Vector3f SurfaceMesh::faceNormal(FaceIndex face) const {
    const auto &points = positions();
    Eigen::Vector3f normal = Eigen::Vector3f::Zero();
    for (const CornerIndex corner : faceCorners(face)) {
        normal += points[cornerPoint(corner).value].cross(points[cornerPoint(cornerNext(corner)).value]);
    }
    return normal;
}

Option<RadialEdgeAdjacency> SurfaceMesh::radialEdgeAdjacency() const {
    if (!hasRadialEdgeAdjacency()) {
        return none;
    }
    return RadialEdgeAdjacency(*this);
}

RadialEdgeAdjacency SurfaceMesh::buildRadialEdgeAdjacency() {
    if (hasRadialEdgeAdjacency()) {
        return RadialEdgeAdjacency(*this);
    }
    const auto &ends = edgePoints();
    std::vector<EdgeIndex> point_edge(pointCount());
    std::vector<std::array<EdgeIndex, 2>> disk_next(edgeCount());
    std::vector<std::array<EdgeIndex, 2>> disk_prev(edgeCount());
    auto slot = [&ends](EdgeIndex edge, PointIndex point) -> usize { return ends[edge.value][0] == point ? 0 : 1; };
    for (const EdgeIndex edge : edges()) {
        for (usize end = 0; end < 2; ++end) {
            const PointIndex point = ends[edge.value][end];
            const EdgeIndex head = point_edge[point.value];
            if (!head.valid()) {
                point_edge[point.value] = edge;
                disk_next[edge.value][end] = edge;
                disk_prev[edge.value][end] = edge;
                continue;
            }
            const EdgeIndex tail = disk_prev[head.value][slot(head, point)];
            disk_next[edge.value][end] = head;
            disk_prev[edge.value][end] = tail;
            disk_next[tail.value][slot(tail, point)] = edge;
            disk_prev[head.value][slot(head, point)] = edge;
        }
    }
    std::vector<CornerIndex> edge_corner(edgeCount());
    std::vector<CornerIndex> radial_next(cornerCount());
    std::vector<CornerIndex> radial_prev(cornerCount());
    for (const CornerIndex corner : corners()) {
        const EdgeIndex edge = cornerEdge(corner);
        const CornerIndex head = edge_corner[edge.value];
        if (!head.valid()) {
            edge_corner[edge.value] = corner;
            radial_next[corner.value] = corner;
            radial_prev[corner.value] = corner;
            continue;
        }
        const CornerIndex tail = radial_prev[head.value];
        radial_next[corner.value] = head;
        radial_prev[corner.value] = tail;
        radial_next[tail.value] = corner;
        radial_prev[head.value] = corner;
    }
    std::vector<FaceIndex> corner_face(cornerCount());
    std::vector<CornerIndex> corner_prev(cornerCount());
    for (const FaceIndex face : faces()) {
        for (const CornerIndex corner : faceCorners(face)) {
            corner_face[corner.value] = face;
            corner_prev[cornerNext(corner).value] = corner;
        }
    }
    attributes_.addReserved(Reserved::PointEdge, std::move(point_edge));
    attributes_.addReserved(Reserved::EdgeDiskNext, std::move(disk_next));
    attributes_.addReserved(Reserved::EdgeDiskPrev, std::move(disk_prev));
    attributes_.addReserved(Reserved::EdgeCorner, std::move(edge_corner));
    attributes_.addReserved(Reserved::CornerRadialNext, std::move(radial_next));
    attributes_.addReserved(Reserved::CornerRadialPrev, std::move(radial_prev));
    attributes_.addReserved(Reserved::CornerFace, std::move(corner_face));
    attributes_.addReserved(Reserved::CornerPrev, std::move(corner_prev));
    return RadialEdgeAdjacency(*this);
}

void SurfaceMesh::releaseRadialEdgeAdjacency() {
    if (!hasRadialEdgeAdjacency()) {
        return;
    }
    for (const Reserved reserved :
         {Reserved::PointEdge, Reserved::EdgeDiskNext, Reserved::EdgeDiskPrev, Reserved::EdgeCorner,
          Reserved::CornerRadialNext, Reserved::CornerRadialPrev, Reserved::CornerFace, Reserved::CornerPrev}) {
        attributes_.removeReserved(reserved);
    }
}

EdgeIndex SurfaceMesh::diskNext(EdgeIndex edge, PointIndex point) const {
    return column<std::array<EdgeIndex, 2>>(Reserved::EdgeDiskNext)[edge.value][endSlot(edge, point)];
}

EdgeIndex SurfaceMesh::diskPrev(EdgeIndex edge, PointIndex point) const {
    return column<std::array<EdgeIndex, 2>>(Reserved::EdgeDiskPrev)[edge.value][endSlot(edge, point)];
}

void SurfaceMesh::setDisk(Reserved links, EdgeIndex edge, PointIndex point, EdgeIndex value) {
    std::array<EdgeIndex, 2> link = column<std::array<EdgeIndex, 2>>(links)[edge.value];
    link[endSlot(edge, point)] = value;
    put(links, edge.value, link);
}

void SurfaceMesh::diskInsert(EdgeIndex edge, PointIndex point) {
    const EdgeIndex head = column<EdgeIndex>(Reserved::PointEdge)[point.value];
    if (!head.valid()) {
        setDisk(Reserved::EdgeDiskNext, edge, point, edge);
        setDisk(Reserved::EdgeDiskPrev, edge, point, edge);
        put(Reserved::PointEdge, point.value, edge);
        return;
    }
    const EdgeIndex tail = diskPrev(head, point);
    setDisk(Reserved::EdgeDiskNext, edge, point, head);
    setDisk(Reserved::EdgeDiskPrev, edge, point, tail);
    setDisk(Reserved::EdgeDiskNext, tail, point, edge);
    setDisk(Reserved::EdgeDiskPrev, head, point, edge);
}

void SurfaceMesh::diskRemove(EdgeIndex edge, PointIndex point) {
    const EdgeIndex next = diskNext(edge, point);
    const EdgeIndex prev = diskPrev(edge, point);
    if (next == edge) {
        put(Reserved::PointEdge, point.value, EdgeIndex{});
    } else {
        setDisk(Reserved::EdgeDiskNext, prev, point, next);
        setDisk(Reserved::EdgeDiskPrev, next, point, prev);
        if (column<EdgeIndex>(Reserved::PointEdge)[point.value] == edge) {
            put(Reserved::PointEdge, point.value, next);
        }
    }
    setDisk(Reserved::EdgeDiskNext, edge, point, EdgeIndex{});
    setDisk(Reserved::EdgeDiskPrev, edge, point, EdgeIndex{});
}

void SurfaceMesh::radialInsert(CornerIndex corner) {
    const EdgeIndex edge = cornerEdge(corner);
    const CornerIndex head = column<CornerIndex>(Reserved::EdgeCorner)[edge.value];
    if (!head.valid()) {
        put(Reserved::CornerRadialNext, corner.value, corner);
        put(Reserved::CornerRadialPrev, corner.value, corner);
        put(Reserved::EdgeCorner, edge.value, corner);
        return;
    }
    const CornerIndex tail = column<CornerIndex>(Reserved::CornerRadialPrev)[head.value];
    put(Reserved::CornerRadialNext, corner.value, head);
    put(Reserved::CornerRadialPrev, corner.value, tail);
    put(Reserved::CornerRadialNext, tail.value, corner);
    put(Reserved::CornerRadialPrev, head.value, corner);
}

void SurfaceMesh::radialRemove(CornerIndex corner) {
    const EdgeIndex edge = cornerEdge(corner);
    const CornerIndex next = column<CornerIndex>(Reserved::CornerRadialNext)[corner.value];
    const CornerIndex prev = column<CornerIndex>(Reserved::CornerRadialPrev)[corner.value];
    if (next == corner) {
        put(Reserved::EdgeCorner, edge.value, CornerIndex{});
    } else {
        put(Reserved::CornerRadialNext, prev.value, next);
        put(Reserved::CornerRadialPrev, next.value, prev);
        if (column<CornerIndex>(Reserved::EdgeCorner)[edge.value] == corner) {
            put(Reserved::EdgeCorner, edge.value, next);
        }
    }
    put(Reserved::CornerRadialNext, corner.value, CornerIndex{});
    put(Reserved::CornerRadialPrev, corner.value, CornerIndex{});
}

EdgeIndex SurfaceMesh::appendEdge(PointIndex a, PointIndex b) {
    const EdgeIndex edge(static_cast<u32>(edgeCount()));
    attributes_.resize(AttributeDomain::Edge, edgeCount() + 1);
    put(Reserved::EdgePoints, edge.value, std::array<PointIndex, 2>{a, b});
    diskInsert(edge, a);
    diskInsert(edge, b);
    return edge;
}

FaceIndex SurfaceMesh::appendFace(const std::vector<PointIndex> &ccw) {
    const RadialEdgeAdjacency adjacency(*this);
    const u32 size = static_cast<u32>(ccw.size());
    std::vector<EdgeIndex> face_edges;
    face_edges.reserve(size);
    for (u32 i = 0; i < size; ++i) {
        const PointIndex next = ccw[(i + 1) % size];
        auto existing = adjacency.findEdge(ccw[i], next);
        face_edges.push_back(existing ? existing.unwrap() : appendEdge(ccw[i], next));
    }
    const FaceIndex face(static_cast<u32>(faceCount()));
    const u32 first = static_cast<u32>(cornerCount());
    attributes_.resize(AttributeDomain::Corner, cornerCount() + size);
    for (u32 i = 0; i < size; ++i) {
        const CornerIndex corner(first + i);
        put(Reserved::CornerPoint, corner.value, ccw[i]);
        put(Reserved::CornerEdge, corner.value, face_edges[i]);
        put(Reserved::CornerNext, corner.value, CornerIndex(first + (i + 1) % size));
        put(Reserved::CornerPrev, corner.value, CornerIndex(first + (i + size - 1) % size));
        put(Reserved::CornerFace, corner.value, face);
        radialInsert(corner);
    }
    attributes_.resize(AttributeDomain::Face, faceCount() + 1);
    put(Reserved::FaceFirst, face.value, CornerIndex(first));
    put(Reserved::FaceSize, face.value, size);
    return face;
}

void SurfaceMesh::copyFaceData(FaceIndex face, const std::vector<CornerIndex> &corners, FaceIndex source_face) {
    usize i = 0;
    for (const CornerIndex corner : faceCorners(face)) {
        attributes_.copyElement(AttributeDomain::Corner, corners[i++].value, corner.value, true);
    }
    attributes_.copyElement(AttributeDomain::Face, source_face.value, face.value, true);
}

void SurfaceMesh::removeCornerSlot(CornerIndex corner, ElementMoves &moves) {
    const CornerIndex last(static_cast<u32>(cornerCount() - 1));
    moves.corners.push_back({corner, last});
    if (last != corner) {
        attributes_.copyElement(AttributeDomain::Corner, last.value, corner.value, false);
        put(Reserved::CornerNext, column<CornerIndex>(Reserved::CornerPrev)[corner.value].value, corner);
        put(Reserved::CornerPrev, cornerNext(corner).value, corner);
        const CornerIndex radial_next = column<CornerIndex>(Reserved::CornerRadialNext)[corner.value];
        if (radial_next == last) {
            put(Reserved::CornerRadialNext, corner.value, corner);
            put(Reserved::CornerRadialPrev, corner.value, corner);
        } else {
            put(Reserved::CornerRadialPrev, radial_next.value, corner);
            put(Reserved::CornerRadialNext, column<CornerIndex>(Reserved::CornerRadialPrev)[corner.value].value,
                corner);
        }
        const EdgeIndex edge = cornerEdge(corner);
        if (column<CornerIndex>(Reserved::EdgeCorner)[edge.value] == last) {
            put(Reserved::EdgeCorner, edge.value, corner);
        }
        const FaceIndex face = column<FaceIndex>(Reserved::CornerFace)[corner.value];
        if (faceFirst(face) == last) {
            put(Reserved::FaceFirst, face.value, corner);
        }
    }
    attributes_.resize(AttributeDomain::Corner, last.value);
}

void SurfaceMesh::removeFaceSlot(FaceIndex face, ElementMoves &moves) {
    const FaceIndex last(static_cast<u32>(faceCount() - 1));
    moves.faces.push_back({face, last});
    if (last != face) {
        attributes_.copyElement(AttributeDomain::Face, last.value, face.value, false);
        for (const CornerIndex corner : faceCorners(face).collect()) {
            put(Reserved::CornerFace, corner.value, face);
        }
    }
    attributes_.resize(AttributeDomain::Face, last.value);
}

void SurfaceMesh::removeEdgeSlot(EdgeIndex edge, ElementMoves &moves) {
    const EdgeIndex last(static_cast<u32>(edgeCount() - 1));
    moves.edges.push_back({edge, last});
    if (last != edge) {
        attributes_.copyElement(AttributeDomain::Edge, last.value, edge.value, false);
        for (const PointIndex point : edgePoints(edge)) {
            const EdgeIndex next = diskNext(edge, point);
            if (next == last) {
                setDisk(Reserved::EdgeDiskNext, edge, point, edge);
                setDisk(Reserved::EdgeDiskPrev, edge, point, edge);
            } else {
                setDisk(Reserved::EdgeDiskPrev, next, point, edge);
                setDisk(Reserved::EdgeDiskNext, diskPrev(edge, point), point, edge);
            }
            if (column<EdgeIndex>(Reserved::PointEdge)[point.value] == last) {
                put(Reserved::PointEdge, point.value, edge);
            }
        }
        for (const CornerIndex corner :
             EdgeCorners(column<CornerIndex>(Reserved::EdgeCorner)[edge.value], RadialStep{this}).collect()) {
            put(Reserved::CornerEdge, corner.value, edge);
        }
    }
    attributes_.resize(AttributeDomain::Edge, last.value);
}

void SurfaceMesh::removePointSlot(PointIndex point, ElementMoves &moves) {
    const PointIndex last(static_cast<u32>(pointCount() - 1));
    moves.points.push_back({point, last});
    if (last != point) {
        attributes_.copyElement(AttributeDomain::Point, last.value, point.value, false);
        // The edges still name `last` until patched, so the disk is walked as `last`'s.
        const std::vector<EdgeIndex> disk =
            PointEdges(column<EdgeIndex>(Reserved::PointEdge)[point.value], DiskStep{this, last}).collect();
        for (const EdgeIndex edge : disk) {
            for (const CornerIndex corner :
                 EdgeCorners(column<CornerIndex>(Reserved::EdgeCorner)[edge.value], RadialStep{this})) {
                if (cornerPoint(corner) == last) {
                    put(Reserved::CornerPoint, corner.value, point);
                }
            }
            std::array<PointIndex, 2> ends = edgePoints(edge);
            ends[ends[0] == last ? 0 : 1] = point;
            put(Reserved::EdgePoints, edge.value, ends);
        }
    }
    attributes_.resize(AttributeDomain::Point, last.value);
}

void SurfaceMesh::killFace(FaceIndex face, ElementMoves &moves) {
    std::vector<CornerIndex> corners = faceCorners(face).collect();
    for (const CornerIndex corner : corners) {
        radialRemove(corner);
    }
    // Descending, so the last corner is never one still to be removed.
    std::sort(corners.begin(), corners.end(), [](CornerIndex a, CornerIndex b) { return b < a; });
    for (const CornerIndex corner : corners) {
        removeCornerSlot(corner, moves);
    }
    removeFaceSlot(face, moves);
}

void SurfaceMesh::killEdge(EdgeIndex edge, ElementMoves &moves) {
    for (CornerIndex corner = column<CornerIndex>(Reserved::EdgeCorner)[edge.value]; corner.valid();
         corner = column<CornerIndex>(Reserved::EdgeCorner)[edge.value]) {
        killFace(column<FaceIndex>(Reserved::CornerFace)[corner.value], moves);
    }
    const std::array<PointIndex, 2> ends = edgePoints(edge);
    diskRemove(edge, ends[0]);
    diskRemove(edge, ends[1]);
    removeEdgeSlot(edge, moves);
}

void SurfaceMesh::killPoint(PointIndex point, ElementMoves &moves) {
    for (EdgeIndex edge = column<EdgeIndex>(Reserved::PointEdge)[point.value]; edge.valid();
         edge = column<EdgeIndex>(Reserved::PointEdge)[point.value]) {
        killEdge(edge, moves);
    }
    removePointSlot(point, moves);
}

PointIndex SurfaceMesh::addPoint(const Eigen::Vector3f &position) {
    buildRadialEdgeAdjacency();
    const PointIndex point(static_cast<u32>(pointCount()));
    attributes_.resize(AttributeDomain::Point, pointCount() + 1);
    attributes_.set(attributes::position, point.value, position).unwrap();
    return point;
}

Result<EdgeIndex, std::string> SurfaceMesh::addEdge(PointIndex a, PointIndex b) {
    const RadialEdgeAdjacency adjacency = buildRadialEdgeAdjacency();
    if (!a.valid() || !b.valid() || a.value >= pointCount() || b.value >= pointCount()) {
        return Err(std::string("edge endpoints must be points of the mesh"));
    }
    if (a == b) {
        return Err("edge endpoints must differ, got point " + text(a.value) + " twice");
    }
    if (auto existing = adjacency.findEdge(a, b)) {
        return Ok(existing.unwrap());
    }
    return Ok(appendEdge(a, b));
}

Result<FaceIndex, std::string> SurfaceMesh::addFace(const std::vector<PointIndex> &ccw) {
    buildRadialEdgeAdjacency();
    if (ccw.size() < 3) {
        return Err("a face needs at least 3 points, got " + text(ccw.size()));
    }
    for (const PointIndex point : ccw) {
        if (!point.valid() || point.value >= pointCount()) {
            return Err("face point " + text(point.value) + " is not a point of the mesh");
        }
    }
    if (repeatsAPoint(ccw)) {
        return Err(std::string("a face must not repeat a point"));
    }
    return Ok(appendFace(ccw));
}

Result<ElementMoves, std::string> SurfaceMesh::removeFace(FaceIndex face, Dangling dangling) {
    buildRadialEdgeAdjacency();
    if (!face.valid() || face.value >= faceCount()) {
        return Err("face " + text(face.value) + " is not a face of the mesh");
    }
    std::vector<EdgeIndex> face_edges;
    std::vector<PointIndex> face_points;
    for (const CornerIndex corner : faceCorners(face)) {
        face_edges.push_back(cornerEdge(corner));
        face_points.push_back(cornerPoint(corner));
    }
    ElementMoves moves;
    killFace(face, moves);
    if (dangling == Dangling::Remove) {
        const RadialEdgeAdjacency adjacency(*this);
        for (const EdgeIndex original : face_edges) {
            const EdgeIndex edge = moves.follow(original);
            if (!adjacency.edgeCorner(edge).valid()) {
                killEdge(edge, moves);
            }
        }
        for (const PointIndex original : face_points) {
            const PointIndex point = moves.follow(original);
            if (!adjacency.pointEdge(point).valid()) {
                killPoint(point, moves);
            }
        }
    }
    return Ok(std::move(moves));
}

Result<ElementMoves, std::string> SurfaceMesh::removeEdge(EdgeIndex edge) {
    buildRadialEdgeAdjacency();
    if (!edge.valid() || edge.value >= edgeCount()) {
        return Err("edge " + text(edge.value) + " is not an edge of the mesh");
    }
    ElementMoves moves;
    killEdge(edge, moves);
    return Ok(std::move(moves));
}

Result<ElementMoves, std::string> SurfaceMesh::removePoint(PointIndex point) {
    buildRadialEdgeAdjacency();
    if (!point.valid() || point.value >= pointCount()) {
        return Err("point " + text(point.value) + " is not a point of the mesh");
    }
    ElementMoves moves;
    killPoint(point, moves);
    return Ok(std::move(moves));
}

Result<SurfaceMesh::FaceEdit, std::string> SurfaceMesh::joinFaces(const std::vector<FaceIndex> &faces) {
    const RadialEdgeAdjacency adjacency = buildRadialEdgeAdjacency();
    if (faces.empty()) {
        return Err(std::string("no faces to join"));
    }
    std::vector<u8> in_set(faceCount(), 0);
    for (const FaceIndex face : faces) {
        if (!face.valid() || face.value >= faceCount()) {
            return Err("face " + text(face.value) + " is not a face of the mesh");
        }
        if (in_set[face.value] != 0) {
            return Err("face " + text(face.value) + " is listed twice");
        }
        in_set[face.value] = 1;
    }
    if (faces.size() == 1) {
        return Ok(FaceEdit{faces.front(), {}});
    }

    // Boundary corners are keyed by their point: a simple boundary leaves each of its points exactly once.
    std::unordered_map<u32, CornerIndex> boundary_from;
    std::vector<EdgeIndex> internal_edges;
    for (const FaceIndex face : faces) {
        for (const CornerIndex corner : faceCorners(face)) {
            const EdgeIndex edge = cornerEdge(corner);
            const std::vector<CornerIndex> radial = adjacency.edgeCorners(edge).collect();
            usize inside = 0;
            for (const CornerIndex other : radial) {
                inside += in_set[adjacency.cornerFace(other).value];
            }
            if (inside == 1) {
                if (!boundary_from.emplace(cornerPoint(corner).value, corner).second) {
                    return Err("joined boundary is not a simple cycle at point " + text(cornerPoint(corner).value));
                }
                continue;
            }
            if (inside != 2 || radial.size() != 2) {
                return Err("joined faces share non-manifold edge " + text(edge.value));
            }
            if (cornerPoint(radial[0]) == cornerPoint(radial[1])) {
                return Err("faces sharing edge " + text(edge.value) + " have inconsistent winding");
            }
            if (std::find(internal_edges.begin(), internal_edges.end(), edge) == internal_edges.end()) {
                internal_edges.push_back(edge);
            }
        }
    }
    if (internal_edges.empty() || boundary_from.empty()) {
        return Err(std::string("joined faces are not adjacent"));
    }

    std::vector<PointIndex> ccw;
    std::vector<CornerIndex> sources;
    const CornerIndex first = boundary_from.begin()->second;
    CornerIndex corner = first;
    do {
        ccw.push_back(cornerPoint(corner));
        sources.push_back(corner);
        auto next = boundary_from.find(cornerPoint(cornerNext(corner)).value);
        if (next == boundary_from.end() || ccw.size() > boundary_from.size()) {
            return Err(std::string("joined boundary is not a closed cycle"));
        }
        corner = next->second;
    } while (corner != first);
    if (ccw.size() != boundary_from.size()) {
        return Err(std::string("joined faces enclose a hole or are not connected"));
    }
    if (ccw.size() < 3) {
        return Err(std::string("joined boundary is degenerate"));
    }

    // The new face is added before anything is removed, so its data is copied from live sources and the moves
    // returned by the removals apply to every index taken so far.
    const FaceIndex joined = appendFace(ccw);
    copyFaceData(joined, sources, faces.front());
    std::vector<PointIndex> internal_points;
    for (const EdgeIndex edge : internal_edges) {
        internal_points.push_back(edgePoints(edge)[0]);
        internal_points.push_back(edgePoints(edge)[1]);
    }
    ElementMoves moves;
    for (const FaceIndex face : faces) {
        killFace(moves.follow(face), moves);
    }
    for (const EdgeIndex edge : internal_edges) {
        killEdge(moves.follow(edge), moves);
    }
    for (const PointIndex original : internal_points) {
        const PointIndex point = moves.follow(original);
        if (point.valid() && !adjacency.pointEdge(point).valid()) {
            killPoint(point, moves);
        }
    }
    return Ok(FaceEdit{moves.follow(joined), std::move(moves)});
}

Result<SurfaceMesh::FaceEdit, std::string> SurfaceMesh::dissolveEdge(EdgeIndex edge) {
    const RadialEdgeAdjacency adjacency = buildRadialEdgeAdjacency();
    if (!edge.valid() || edge.value >= edgeCount()) {
        return Err("edge " + text(edge.value) + " is not an edge of the mesh");
    }
    const std::vector<CornerIndex> radial = adjacency.edgeCorners(edge).collect();
    if (radial.size() != 2) {
        return Err("edge " + text(edge.value) + " is a boundary, wire or non-manifold edge");
    }
    return joinFaces({adjacency.cornerFace(radial[0]), adjacency.cornerFace(radial[1])});
}

Result<ElementMoves, std::string> SurfaceMesh::mergePoints(PointIndex keep, PointIndex kill) {
    const RadialEdgeAdjacency adjacency = buildRadialEdgeAdjacency();
    if (!keep.valid() || !kill.valid() || keep.value >= pointCount() || kill.value >= pointCount()) {
        return Err(std::string("merged points must be points of the mesh"));
    }
    if (keep == kill) {
        return Err("cannot merge point " + text(keep.value) + " into itself");
    }

    struct FacePlan {
        std::vector<PointIndex> ccw;
        std::vector<CornerIndex> sources;
        FaceIndex face;
    };
    std::vector<FacePlan> plans;
    for (const FaceIndex face : adjacency.pointFaces(kill)) {
        FacePlan plan{{}, {}, face};
        for (const CornerIndex corner : faceCorners(face)) {
            const PointIndex point = cornerPoint(corner) == kill ? keep : cornerPoint(corner);
            if (!plan.ccw.empty() && plan.ccw.back() == point) {
                // The collapsed edge: the corner that already belonged to `keep` survives.
                if (cornerPoint(plan.sources.back()) == kill) {
                    plan.sources.back() = corner;
                }
                continue;
            }
            plan.ccw.push_back(point);
            plan.sources.push_back(corner);
        }
        if (plan.ccw.size() > 1 && plan.ccw.back() == plan.ccw.front()) {
            if (cornerPoint(plan.sources.front()) == kill) {
                plan.sources.front() = plan.sources.back();
            }
            plan.ccw.pop_back();
            plan.sources.pop_back();
        }
        if (plan.ccw.size() >= 3 && !repeatsAPoint(plan.ccw)) {
            plans.push_back(std::move(plan));
        }
    }

    // Everything is added before `kill` is removed, so attributes are copied from live sources.
    const u32 first_new_edge = static_cast<u32>(edgeCount());
    for (const FacePlan &plan : plans) {
        copyFaceData(appendFace(plan.ccw), plan.sources, plan.face);
    }
    for (const EdgeIndex edge : adjacency.pointEdges(kill).collect()) {
        const PointIndex other = otherPoint(edge, kill);
        if (other == keep) {
            continue;
        }
        auto existing = adjacency.findEdge(keep, other);
        const EdgeIndex moved = existing ? existing.unwrap() : appendEdge(keep, other);
        if (moved.value >= first_new_edge) {
            attributes_.copyElement(AttributeDomain::Edge, edge.value, moved.value, true);
        }
    }
    ElementMoves moves;
    killPoint(kill, moves);
    return Ok(std::move(moves));
}

Result<ElementRemap, std::string> SurfaceMesh::remapPoints(const std::vector<PointIndex> &target, Dangling dangling) {
    if (target.size() != pointCount()) {
        return Err("a point remap needs " + text(pointCount()) + " targets, got " + text(target.size()));
    }
    for (u32 point = 0; point < target.size(); ++point) {
        if (!target[point].valid() || target[point].value >= target.size()) {
            return Err("point " + text(point) + " targets a point outside the mesh");
        }
        if (target[target[point].value] != target[point]) {
            return Err("point " + text(point) + " targets point " + text(target[point].value) + ", which itself moves");
        }
    }
    BulkPlan plan;
    plan.point_target = target;
    plan.edge_target.resize(edgeCount());
    std::unordered_map<u64, EdgeIndex> edge_of_pair;
    for (const EdgeIndex edge : edges()) {
        const PointIndex a = target[edgePoints(edge)[0].value];
        const PointIndex b = target[edgePoints(edge)[1].value];
        if (a != b) {
            plan.edge_target[edge.value] = edge_of_pair.emplace(pairKey(a, b), edge).first->second;
        }
    }
    auto moved = [&](CornerIndex corner) {
        const PointIndex point = cornerPoint(corner);
        return target[point.value] != point;
    };

    // A run of corners landing on one point becomes one corner; the edge leaving the run is the edge leaving its
    // last corner, which joins the same two new points.
    for (const FaceIndex face : faces()) {
        BulkPlan::Face planned{face, {}, {}};
        std::vector<PointIndex> points;
        for (const CornerIndex corner : faceCorners(face)) {
            const PointIndex point = target[cornerPoint(corner).value];
            const EdgeIndex edge = plan.edge_target[cornerEdge(corner).value];
            if (!points.empty() && points.back() == point) {
                if (moved(planned.corners.back()) && !moved(corner)) {
                    planned.corners.back() = corner;
                }
                planned.edges.back() = edge;
                continue;
            }
            planned.corners.push_back(corner);
            planned.edges.push_back(edge);
            points.push_back(point);
        }
        // The last run wraps into the first; the merged run ends with the first run's last corner.
        if (points.size() > 1 && points.back() == points.front()) {
            if (moved(planned.corners.front()) && !moved(planned.corners.back())) {
                planned.corners.front() = planned.corners.back();
            }
            planned.corners.pop_back();
            planned.edges.pop_back();
            points.pop_back();
        }
        if (points.size() >= 3 && !repeatsAPoint(points)) {
            plan.faces.push_back(std::move(planned));
        } else {
            plan.dropped.push_back(face);
        }
    }
    return Ok(rebuild(std::move(plan), dangling));
}

Result<ElementRemap, std::string> SurfaceMesh::removeFaces(const std::vector<u8> &remove, Dangling dangling) {
    if (remove.size() != faceCount()) {
        return Err("a face removal needs " + text(faceCount()) + " entries, got " + text(remove.size()));
    }
    BulkPlan plan;
    for (const PointIndex point : points()) {
        plan.point_target.push_back(point);
    }
    for (const EdgeIndex edge : edges()) {
        plan.edge_target.push_back(edge);
    }
    for (const FaceIndex face : faces()) {
        if (remove[face.value] != 0) {
            plan.dropped.push_back(face);
            continue;
        }
        BulkPlan::Face planned{face, faceCorners(face).collect(), {}};
        for (const CornerIndex corner : planned.corners) {
            planned.edges.push_back(cornerEdge(corner));
        }
        plan.faces.push_back(std::move(planned));
    }
    return Ok(rebuild(std::move(plan), dangling));
}

ElementRemap SurfaceMesh::rebuild(BulkPlan plan, Dangling dangling) {
    if (dangling == Dangling::Remove && !plan.dropped.empty()) {
        std::vector<u8> edge_used(edgeCount(), 0);
        std::vector<u8> edge_released(edgeCount(), 0);
        for (const BulkPlan::Face &face : plan.faces) {
            for (const EdgeIndex edge : face.edges) {
                edge_used[edge.value] = 1;
            }
        }
        std::vector<u8> point_released(pointCount(), 0);
        for (const FaceIndex face : plan.dropped) {
            for (const CornerIndex corner : faceCorners(face)) {
                const EdgeIndex edge = plan.edge_target[cornerEdge(corner).value];
                if (edge.valid()) {
                    edge_released[edge.value] = 1;
                }
                point_released[plan.point_target[cornerPoint(corner).value].value] = 1;
            }
        }
        for (EdgeIndex &edge : plan.edge_target) {
            if (edge.valid() && edge_released[edge.value] != 0 && edge_used[edge.value] == 0) {
                edge = EdgeIndex{};
            }
        }
        std::vector<u8> point_used(pointCount(), 0);
        for (const EdgeIndex edge : edges()) {
            if (plan.edge_target[edge.value] == edge) {
                for (const PointIndex point : edgePoints(edge)) {
                    point_used[plan.point_target[point.value].value] = 1;
                }
            }
        }
        for (PointIndex &point : plan.point_target) {
            if (point_released[point.value] != 0 && point_used[point.value] == 0) {
                point = PointIndex{};
            }
        }
    }

    ElementRemap remap;
    std::vector<u32> point_sources;
    std::vector<PointIndex> new_point(pointCount());
    for (const PointIndex point : points()) {
        if (plan.point_target[point.value] == point) {
            new_point[point.value] = PointIndex(static_cast<u32>(point_sources.size()));
            point_sources.push_back(point.value);
        }
    }
    remap.points.resize(pointCount());
    for (const PointIndex point : points()) {
        const PointIndex target = plan.point_target[point.value];
        remap.points[point.value] = target.valid() ? new_point[target.value] : PointIndex{};
    }

    std::vector<u32> edge_sources;
    std::vector<EdgeIndex> new_edge(edgeCount());
    std::vector<std::array<PointIndex, 2>> edge_points;
    for (const EdgeIndex edge : edges()) {
        if (plan.edge_target[edge.value] == edge) {
            new_edge[edge.value] = EdgeIndex(static_cast<u32>(edge_sources.size()));
            edge_sources.push_back(edge.value);
            edge_points.push_back({remap.points[edgePoints(edge)[0].value], remap.points[edgePoints(edge)[1].value]});
        }
    }
    remap.edges.resize(edgeCount());
    for (const EdgeIndex edge : edges()) {
        const EdgeIndex target = plan.edge_target[edge.value];
        remap.edges[edge.value] = target.valid() ? new_edge[target.value] : EdgeIndex{};
    }

    std::vector<u32> corner_sources;
    std::vector<PointIndex> corner_points;
    std::vector<EdgeIndex> corner_edges;
    std::vector<CornerIndex> corner_next;
    std::vector<u32> face_sources;
    std::vector<CornerIndex> face_first;
    std::vector<u32> face_size;
    remap.corners.resize(cornerCount());
    remap.faces.resize(faceCount());
    for (const BulkPlan::Face &face : plan.faces) {
        const u32 first = static_cast<u32>(corner_sources.size());
        const u32 size = static_cast<u32>(face.corners.size());
        remap.faces[face.source.value] = FaceIndex(static_cast<u32>(face_sources.size()));
        face_sources.push_back(face.source.value);
        face_first.emplace_back(first);
        face_size.push_back(size);
        for (u32 i = 0; i < size; ++i) {
            const CornerIndex corner = face.corners[i];
            remap.corners[corner.value] = CornerIndex(first + i);
            corner_sources.push_back(corner.value);
            corner_points.push_back(remap.points[cornerPoint(corner).value]);
            corner_edges.push_back(new_edge[face.edges[i].value]);
            corner_next.emplace_back(first + (i + 1) % size);
        }
    }

    const bool had_adjacency = hasRadialEdgeAdjacency();
    releaseRadialEdgeAdjacency();
    attributes_.replaceDomain(AttributeDomain::Point, point_sources, {});
    attributes_.replaceDomain(AttributeDomain::Edge, edge_sources,
                              keyedColumns(Reserved::EdgePoints, values(std::move(edge_points))));
    attributes_.replaceDomain(AttributeDomain::Corner, corner_sources,
                              keyedColumns(Reserved::CornerPoint, values(std::move(corner_points)),
                                           Reserved::CornerEdge, values(std::move(corner_edges)), Reserved::CornerNext,
                                           values(std::move(corner_next))));
    attributes_.replaceDomain(AttributeDomain::Face, face_sources,
                              keyedColumns(Reserved::FaceFirst, values(std::move(face_first)), Reserved::FaceSize,
                                           values(std::move(face_size))));
    if (had_adjacency) {
        buildRadialEdgeAdjacency();
    }
    return remap;
}

Result<MeshChange, std::string>
SurfaceMesh::record(const std::function<Result<Unit, std::string>(SurfaceMesh &)> &edit) {
    if (attributes_.recording_ != nullptr) {
        return Err(std::string("mesh recordings do not nest"));
    }
    MeshChange change;
    change.before_ = attributes_.state_;
    attributes_.recording_ = &change;
    auto result = edit(*this);
    attributes_.recording_ = nullptr;
    change.after_ = attributes_.state_;
    if (!result) {
        change.applyAll(attributes_, true);
        attributes_.state_ = change.before_;
        return Err(std::move(result).unwrap_err());
    }
    return Ok(std::move(change));
}

Result<Unit, std::string> SurfaceMesh::validate() const {
    if (auto attributes = attributes_.validate(); attributes.is_err()) {
        return attributes;
    }
    for (usize reserved = 0; reserved < MeshAttributes::topology_reserved_count; ++reserved) {
        if (!attributes_.hasReserved(static_cast<Reserved>(reserved))) {
            return Err(std::string("a topology column is missing"));
        }
    }
    std::unordered_set<u64> pairs;
    for (const EdgeIndex edge : edges()) {
        const auto &ends = edgePoints(edge);
        if (!ends[0].valid() || !ends[1].valid() || ends[0].value >= pointCount() || ends[1].value >= pointCount() ||
            ends[0] == ends[1]) {
            return Err("edge " + text(edge.value) + " must join two distinct points of the mesh");
        }
        if (!pairs.insert(pairKey(ends[0], ends[1])).second) {
            return Err("edge " + text(edge.value) + " repeats an earlier edge");
        }
    }
    std::vector<u8> visited(cornerCount(), 0);
    for (const FaceIndex face : faces()) {
        const std::string name = "face " + text(face.value);
        const u32 size = faceSize(face);
        if (size < 3) {
            return Err(name + " has fewer than 3 corners");
        }
        std::vector<CornerIndex> corners;
        CornerIndex corner = faceFirst(face);
        for (u32 i = 0; i < size; ++i) {
            if (!corner.valid() || corner.value >= cornerCount() || visited[corner.value] != 0) {
                return Err(name + " cycle names corner " + text(corner.value) +
                           ", which is outside the mesh or in another face");
            }
            visited[corner.value] = 1;
            corners.push_back(corner);
            corner = cornerNext(corner);
        }
        if (corner != faceFirst(face)) {
            return Err(name + " cycle does not close at its size");
        }
        std::vector<PointIndex> points;
        for (const CornerIndex member : corners) {
            const PointIndex point = cornerPoint(member);
            if (!point.valid() || point.value >= pointCount()) {
                return Err(name + " names a point outside the mesh");
            }
            points.push_back(point);
        }
        if (repeatsAPoint(points)) {
            return Err(name + " repeats a point");
        }
        for (usize i = 0; i < corners.size(); ++i) {
            const EdgeIndex edge = cornerEdge(corners[i]);
            if (!edge.valid() || edge.value >= edgeCount() ||
                pairKey(edgePoints(edge)[0], edgePoints(edge)[1]) != pairKey(points[i], points[(i + 1) % size])) {
                return Err("corner " + text(corners[i].value) + " edge does not join its point to the next corner's");
            }
        }
    }
    if (std::find(visited.begin(), visited.end(), 0) != visited.end()) {
        return Err(std::string("a corner belongs to no face"));
    }
    return validateAdjacency();
}

Result<Unit, std::string> SurfaceMesh::validateAdjacency() const {
    usize present = 0;
    for (usize reserved = MeshAttributes::topology_reserved_count; reserved < MeshAttributes::reserved_count;
         ++reserved) {
        present += attributes_.hasReserved(static_cast<Reserved>(reserved)) ? 1 : 0;
    }
    if (present == 0) {
        return Ok(unit);
    }
    if (present != MeshAttributes::reserved_count - MeshAttributes::topology_reserved_count) {
        return Err(std::string("the adjacency is partially present"));
    }
    const RadialEdgeAdjacency adjacency(*this);
    for (const FaceIndex face : faces()) {
        for (const CornerIndex corner : faceCorners(face)) {
            if (adjacency.cornerFace(corner) != face || adjacency.cornerPrev(cornerNext(corner)) != corner) {
                return Err("corner " + text(corner.value) + " face or prev link disagrees with its face cycle");
            }
        }
    }

    std::vector<usize> point_edges(pointCount(), 0);
    for (const EdgeIndex edge : edges()) {
        ++point_edges[edgePoints(edge)[0].value];
        ++point_edges[edgePoints(edge)[1].value];
    }
    for (const PointIndex point : points()) {
        const std::string name = "point " + text(point.value);
        const EdgeIndex start = adjacency.pointEdge(point);
        if (!start.valid()) {
            if (point_edges[point.value] != 0) {
                return Err(name + " has edges but no disk cycle");
            }
            continue;
        }
        usize steps = 0;
        EdgeIndex edge = start;
        do {
            if (!edge.valid() || edge.value >= edgeCount() ||
                (edgePoints(edge)[0] != point && edgePoints(edge)[1] != point)) {
                return Err(name + " disk cycle names an edge outside the mesh or not at the point");
            }
            const EdgeIndex next = diskNext(edge, point);
            if (!next.valid() || next.value >= edgeCount() ||
                (edgePoints(next)[0] != point && edgePoints(next)[1] != point) || diskPrev(next, point) != edge) {
                return Err(name + " disk links after edge " + text(edge.value) + " are inconsistent");
            }
            if (++steps > point_edges[point.value]) {
                return Err(name + " disk cycle is longer than its edge count");
            }
            edge = next;
        } while (edge != start);
        if (steps != point_edges[point.value]) {
            return Err(name + " disk cycle misses some of its edges");
        }
    }

    std::vector<usize> edge_corners(edgeCount(), 0);
    for (const CornerIndex corner : corners()) {
        ++edge_corners[cornerEdge(corner).value];
    }
    const auto &radial_next = column<CornerIndex>(Reserved::CornerRadialNext);
    const auto &radial_prev = column<CornerIndex>(Reserved::CornerRadialPrev);
    for (const EdgeIndex edge : edges()) {
        const std::string name = "edge " + text(edge.value);
        const CornerIndex start = adjacency.edgeCorner(edge);
        if (!start.valid()) {
            if (edge_corners[edge.value] != 0) {
                return Err(name + " has corners but no radial cycle");
            }
            continue;
        }
        usize steps = 0;
        CornerIndex corner = start;
        do {
            if (!corner.valid() || corner.value >= cornerCount() || cornerEdge(corner) != edge) {
                return Err(name + " radial cycle names a corner outside the mesh or on another edge");
            }
            const CornerIndex next = radial_next[corner.value];
            if (!next.valid() || next.value >= cornerCount() || radial_prev[next.value] != corner) {
                return Err(name + " radial links after corner " + text(corner.value) + " are inconsistent");
            }
            if (++steps > edge_corners[edge.value]) {
                return Err(name + " radial cycle is longer than its corner count");
            }
            corner = next;
        } while (corner != start);
        if (steps != edge_corners[edge.value]) {
            return Err(name + " radial cycle misses some of its corners");
        }
    }
    return Ok(unit);
}

} // namespace vernon::geometry
