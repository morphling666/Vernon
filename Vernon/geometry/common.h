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

namespace render {
class Material;
class RenderGroup;

} // namespace render

namespace geometry {

struct UVInfo {
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::VectorXf> texture;
};

using VertexId = int;
using FaceId = int;
using TriangleId = int;

struct EdgePair {
    EdgePair() {}
    EdgePair(VertexId v1, VertexId v2) : u(v1), v(v2) {}
    VertexId u;
    VertexId v;
    float length;
};

struct UndirectedEdge : public EdgePair {
    UndirectedEdge() {}
    UndirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const UndirectedEdge &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    bool operator!=(const UndirectedEdge &ep) const { return !(*this == ep); }
};

struct DirectedEdge : public EdgePair {
    DirectedEdge() {}
    DirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const DirectedEdge &ep) const { return (u == ep.u && v == ep.v); }
    bool operator!=(const DirectedEdge &ep) const { return !(*this == ep); }
};

struct Grid {
    Eigen::Vector3f v[8];
};

struct VectorCmp {
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const {
        return (v1.y() > v2.y()) || (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

struct Vector3iHash {
    size_t operator()(const Eigen::Vector3i &index) const {
        return std::hash<int>()(index(0)) ^ std::hash<int>()(index(1)) ^ std::hash<int>()(index(2));
    }
};

// normal coordinates
struct NormalCoord {
    NormalCoord() {
        e1 = Eigen::Vector3f(1.0, 0.0, 0.0);
        e2 = Eigen::Vector3f(0.0, 1.0, 0.0);
        n = Eigen::Vector3f(0.0, 0.0, 1.0);
    }
    /// \brief rotate normal coord to target normal
    /// \param coord: source coord
    /// \param target_normal: rotate target
    /// \return normal coord after rotation
    static NormalCoord rotationToNormal(NormalCoord &coord, Eigen::Vector3f &target_normal);
    /// \brief calculate factor of e1 and e2
    /// \param tangent: tangent plane vector
    /// \return uv factor of tangent
    Eigen::Vector2f uv(Eigen::Vector3f &tangent) {
        float u = tangent.dot(e1);
        float v = tangent.dot(e2);
        return Eigen::Vector2f(u, v);
    }
    Eigen::Vector3f e1;
    Eigen::Vector3f e2;
    Eigen::Vector3f n;
};

struct PolarCoord {
    PolarCoord() {
        rou = 1.0;
        theta = 0.0;
    }
    float rou;
    float theta;
};

struct GeodesicCoord {
    // normal coordinates
    NormalCoord normal_coord;
    // geodesic polar coordinates
    PolarCoord geodesic_coord;
};

struct ExponentialMap {
    ExponentialMap() { uv = Eigen::Vector2f::Zero(); }
    NormalCoord local_coord;
    Eigen::Vector2f uv;
};

class PolygonMesh;

struct MeshGroup {
    std::unordered_set<FaceId> face_index;
    std::unordered_set<VertexId> vertex_index;

    int subdivision_level = 0;
    int smooth_level = 0;
};

struct MaterialGroup : public MeshGroup {
    MaterialGroup();
    MaterialGroup(const MaterialGroup &mg);
    MaterialGroup(MaterialGroup &&mg);
    MaterialGroup &operator=(const MaterialGroup &mg);
    MaterialGroup &operator=(MaterialGroup &&mg);
    std::shared_ptr<render::Material> material;
    render::RenderGroup *render_group;
};

struct Boundry {
    std::vector<VertexId> boundry;
    float length = 0.0f;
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

template <> struct hash<vernon::geometry::DirectedEdge> {
    std::size_t operator()(const vernon::geometry::DirectedEdge &de) const noexcept {
        return static_cast<size_t>(de.u) << 32 | static_cast<size_t>(de.v);
    }
};

} // namespace std

#endif