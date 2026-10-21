#ifndef VERNON_GEOMETRY_COMMON_H
#define VERNON_GEOMETRY_COMMON_H

#include <Eigen/Eigen>

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace geometry {

using VertexId = int;
using FaceId = int;

struct EdgePair {
    EdgePair() = default;
    EdgePair(VertexId v1, VertexId v2) : u(v1), v(v2) {}
    VertexId u{-1};
    VertexId v{-1};
    float length{0};
};

struct UndirectedEdge : public EdgePair {
    UndirectedEdge() = default;
    UndirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const UndirectedEdge &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    bool operator!=(const UndirectedEdge &ep) const { return !(*this == ep); }
};

struct MeshGroup {
    std::unordered_set<FaceId> face_index;
    std::unordered_set<VertexId> vertex_index;

    int subdivision_level = 0;
    int smooth_level = 0;
};

} // namespace geometry
} // namespace vernon

namespace std {
template <> struct hash<vernon::geometry::UndirectedEdge> {
    std::size_t operator()(const vernon::geometry::UndirectedEdge &ue) const noexcept {
        vernon::geometry::VertexId v = ue.u > ue.v ? ue.v : ue.u;
        vernon::geometry::VertexId u = ue.u > ue.v ? ue.u : ue.v;
        return static_cast<size_t>(u) << 32 | static_cast<size_t>(v);
    }
};

} // namespace std

#endif
