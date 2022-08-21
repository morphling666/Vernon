#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include "material/material.h"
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
