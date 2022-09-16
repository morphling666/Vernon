#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include "render/material/material.h"
#include "physical_engine/physical_element.h"
#include "utils/BVH.h"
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
    EdgePair(int vert_u, int vert_v) : u(vert_u), v(vert_v) {}
    EdgePair(const EdgePair &ep) {
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
        length = ep.length;
    }
    EdgePair &operator=(const EdgePair &ep) {
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
        length = ep.length;
        return *this;
    }
    bool operator==(const EdgePair &ep) const {
        return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u);
    }
    bool operator<(const EdgePair &ep) const {
        //        if(abs(error - ep.error) < 1e-6){
        //            if(u == ep.u)
        //                return v < ep.v;
        //            else
        //                return u < ep.u;
        //        }
        //        else
        return error < ep.error;
    }
    int u;
    int v;
    float length;
    Eigen::Vector3f newPos;
    float error;
    bool valid;
};

struct edgePairHash {
    size_t operator()(const EdgePair &ep) const { return ep.u ^ ep.v; }
};

struct Grid {
    Eigen::Vector3f v[8];
};

struct VectorCmp {
    bool operator()(const Eigen::Vector3f &v1,
                    const Eigen::Vector3f &v2) const {
        return (v1.y() > v2.y()) ||
               (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

struct EdgePairHash {
    size_t operator()(const EdgePair &ep) const {
        return std::hash<int>()(ep.u) ^ std::hash<int>()(ep.v);
    }
};

struct Vector3iHash {
    size_t operator()(const Eigen::Vector3i &index) const {
        return std::hash<int>()(index(0)) ^ std::hash<int>()(index(1)) ^
               std::hash<int>()(index(2));
    }
};

struct LocalCoord {
    LocalCoord() {
        u = 0.0f;
        v = 0.0f;
    }
    LocalCoord(float u1, float u2): u(u1), v(u2) {}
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
        e1 = Eigen::Vector3f::Zero();
        e2 = Eigen::Vector3f::Zero();
        n = Eigen::Vector3f::Zero();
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
    static NormalCoord rotationToNormal(NormalCoord &coord, Eigen::Vector3f &target_normal) {
        NormalCoord res;
        Eigen::Vector3f axis = coord.n.cross(target_normal);
        float cos_theta = coord.n.dot(target_normal) / (coord.n.norm()*target_normal.norm());
        float sin_theta = sqrt(1.0 - cos_theta * cos_theta);
        res.e1 = rotateWithAxis(coord.e1, axis, sin_theta, cos_theta).normalized();
        res.n = target_normal.normalized();
        res.e2 = res.n.cross(res.e1);
        return res;
    }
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

class PolygonMesh;

struct MeshIntersection: public Intersection {
    int face_index;
    Eigen::Vector3f hit_pos;
};

struct MeshGroup {
    MeshGroup();
    MeshGroup(PolygonMesh *p);
    MeshGroup(const MeshGroup &mg);
    MeshGroup &operator=(const MeshGroup &mg);
    BoundBox &getBoundBox() {
        return box;
    }
    MeshIntersection rayIntersectWithMesh(Ray &ray);
    Intersection rayIntersect(Ray &ray);
    std::unordered_set<int> face_index;
    std::unordered_set<int> vertex_index;
    BoundBox box;
    std::shared_ptr<Material> material;
    std::shared_ptr<PhysicalElement> sim_elem;
    int subdivision_level = 0;
    int smooth_level = 0;
    PolygonMesh *parent;
};

struct HeatFlowBasedMethod {
    float time_step;
    float heat_miu;
    float distance;
};

}

#endif
