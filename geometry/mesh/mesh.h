#ifndef MESH_H
#define MESH_H

#include "geometry/primitive.h"
#include "render/material/material.h"

#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Vernon {

struct UVInfo {
    UVInfo() {}
    UVInfo(const UVInfo &uv) {
        position = uv.position;
        texture = uv.texture;
    }
    UVInfo &operator=(const UVInfo &uv) {
        position = uv.position;
        texture = uv.texture;
        return *this;
    }
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::VectorXf> texture;
};

struct EdgePair {
    EdgePair() {}
    EdgePair(int v1, int v2) : u(v1), v(v2) {}
    int u;
    int v;
    float length;
};

struct UndirectedEdge : public EdgePair {
    UndirectedEdge() {}
    UndirectedEdge(int v1, int v2) : EdgePair(v1, v2) {}
    bool operator==(const UndirectedEdge &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    struct Hash {
        size_t operator()(const UndirectedEdge &ue) const {
            int v = ue.u > ue.v ? ue.v : ue.u;
            int u = ue.u > ue.v ? ue.u : ue.v;
            return static_cast<size_t>(u) << 32 | static_cast<size_t>(v);
        }
    };
};

struct DirectedEdge : public EdgePair {
    DirectedEdge() {}
    DirectedEdge(int v1, int v2) : EdgePair(v1, v2) {}
    bool operator==(const DirectedEdge &ep) const { return (u == ep.u && v == ep.v); }
    struct Hash {
        size_t operator()(const DirectedEdge &de) const {
            return static_cast<size_t>(de.u) << 32 | static_cast<size_t>(de.v);
        }
    };
};

struct QEMEdgePair : UndirectedEdge {
    QEMEdgePair() {}
    QEMEdgePair(int v1, int v2) : UndirectedEdge(v1, v2) {}
    bool operator==(const QEMEdgePair &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    bool operator<(const QEMEdgePair &ep) const { return error < ep.error; }
    struct Hash {
        size_t operator()(const QEMEdgePair &qep) const {
            int v = qep.u > qep.v ? qep.v : qep.u;
            int u = qep.u > qep.v ? qep.u : qep.v;
            return static_cast<size_t>(u) << 32 | static_cast<size_t>(v);
        }
    };
    Eigen::Vector3f newPos;
    float error;
    bool valid;
};

struct Grid {
    Eigen::Vector3f v[8];
};

struct VectorCmp {
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const {
        return (v1.y() > v2.y()) || (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

// struct EdgePairHash {
//     size_t operator()(const EdgePair &ep) const { return std::hash<int>()(ep.u) ^ std::hash<int>()(ep.v); }
// };

struct Vector3iHash {
    size_t operator()(const Eigen::Vector3i &index) const {
        return std::hash<int>()(index(0)) ^ std::hash<int>()(index(1)) ^ std::hash<int>()(index(2));
    }
};

struct LocalCoord {
    LocalCoord() {
        u = 0.0f;
        v = 0.0f;
    }
    LocalCoord(float u1, float u2) : u(u1), v(u2) {}
    LocalCoord(const LocalCoord &lc) {
        u = lc.u;
        v = lc.v;
    }
    LocalCoord &operator=(const LocalCoord &lc) {
        u = lc.u;
        v = lc.v;
        return *this;
    }
    LocalCoord &operator+(const LocalCoord &lc) {
        u += lc.u;
        v += lc.v;
        return *this;
    }
    LocalCoord &operator-(const LocalCoord &lc) {
        u -= lc.u;
        v -= lc.v;
        return *this;
    }
    float u, v;
};

// normal coordinates
struct NormalCoord {
    NormalCoord() {
        e1 = Eigen::Vector3f(1.0, 0.0, 0.0);
        e2 = Eigen::Vector3f(0.0, 1.0, 0.0);
        n = Eigen::Vector3f(0.0, 0.0, 1.0);
    }
    NormalCoord(const NormalCoord &nc) {
        e1 = nc.e1;
        e2 = nc.e2;
        n = nc.n;
    }
    NormalCoord &operator=(const NormalCoord &nc) {
        e1 = nc.e1;
        e2 = nc.e2;
        n = nc.n;
        return *this;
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
    GeodesicCoord() {}
    GeodesicCoord(const GeodesicCoord &gc) {
        normal_coord = gc.normal_coord;
        geodesic_coord = gc.geodesic_coord;
    }
    GeodesicCoord &operator=(const GeodesicCoord &gc) {
        normal_coord = gc.normal_coord;
        geodesic_coord = gc.geodesic_coord;
        return *this;
    }
    // normal coordinates
    NormalCoord normal_coord;
    // geodesic polar coordinates
    PolarCoord geodesic_coord;
};

struct ExponentialMap {
    ExponentialMap() { uv = Eigen::Vector2f::Zero(); }
    ExponentialMap(const ExponentialMap &em) {
        local_coord = em.local_coord;
        uv = em.uv;
    }
    ExponentialMap &operator=(const ExponentialMap &em) {
        local_coord = em.local_coord;
        uv = em.uv;
        return *this;
    }
    NormalCoord local_coord;
    Eigen::Vector2f uv;
};

class PolygonMesh;

struct MeshGroup {
    MeshGroup();
    MeshGroup(const MeshGroup &mg);
    MeshGroup &operator=(const MeshGroup &mg);

    std::unordered_set<int> face_index;
    std::unordered_set<int> vertex_index;

    int subdivision_level = 0;
    int smooth_level = 0;
    // PolygonMesh *parent;
};

struct MaterialGroup : public MeshGroup {
    MaterialGroup();
    MaterialGroup(const MaterialGroup &mg);
    MaterialGroup &operator=(const MaterialGroup &mg);

    std::shared_ptr<Render::Material> material;
};

struct HeatFlowBasedMethod {
    float time_step;
    float heat_miu;
    float distance;
};

struct Boundry {
    Boundry();
    Boundry(const Boundry &b);
    Boundry &operator=(const Boundry &b);
    std::vector<int> boundry;
    float length;
};

} // namespace Vernon

#endif
