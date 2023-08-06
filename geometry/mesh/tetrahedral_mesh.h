#ifndef TETRAHEDRAL_MESH_H
#define TETRAHEDRAL_MESH_H

#include "geometry/object.h"
#include "mesh.h"

namespace Vernon {
namespace Geometry {
struct Vertex {
    Eigen::Vector3f pos;
    int idx;
};

struct OrientFacet;
struct Facet;
struct Segment;

struct OrientEdge {
    OrientEdge(Vertex *u, Vertex *v) {
        vertex[0] = u;
        vertex[1] = v;
        signature += std::to_string(u->idx) + "_" + std::to_string(v->idx);
        facet = nullptr;
        unique_edge = nullptr;
        pair = nullptr;
    }
    static std::string orientEdgeSignature(int u, int v) { return std::to_string(u) + "_" + std::to_string(v); }
    Vertex *vertex[2];
    std::string signature;
    OrientEdge *pair;
    OrientFacet *facet;
    Segment *unique_edge;
};

struct Segment {
    Segment(Vertex *u, Vertex *v) {
        vertex[0] = u;
        vertex[1] = v;
        length = (vertex[0]->pos - vertex[1]->pos).norm();
        if (u->idx < v->idx)
            signature += std::to_string(u->idx) + "_" + std::to_string(v->idx);
        else
            signature += std::to_string(v->idx) + "_" + std::to_string(u->idx);
    }
    static std::string segmentSignature(int u, int v) {
        if (u < v)
            return std::to_string(u) + "_" + std::to_string(v);
        else
            return std::to_string(v) + "_" + std::to_string(u);
    }
    Vertex *vertex[2];
    float length;
    std::string signature;
};

struct Tetrahedral;

struct OrientFacet {
    OrientFacet(Vertex *u, Vertex *v, Vertex *w) {
        vertex[0] = u;
        vertex[1] = v;
        vertex[2] = w;
        tedtra = nullptr;
        pair = nullptr;
        unique_facet = nullptr;
        normal = (v->pos - u->pos).cross(w->pos - u->pos).normalized();
        std::vector<int> canon_perm = Utils::canonPermutation(std::vector<int>{u->idx, v->idx, w->idx});
        for (auto val : canon_perm) {
            signature += std::to_string(val) + "_";
        }
    }
    float distance(const Eigen::Vector3f &v) { return (v - vertex[0]->pos).dot(normal); }
    std::string signature;
    // u,v,w
    Vertex *vertex[3];
    Eigen::Vector3f normal;
    Tetrahedral *tedtra;
    OrientFacet *pair;
    Facet *unique_facet;
};

struct Facet {
    Facet(OrientFacet *pos, OrientFacet *neg) {
        pos_facet = pos;
        neg_facet = neg;
        pos_facet->unique_facet = this;
        neg_facet->unique_facet = this;
        std::vector<int> vid{pos_facet->vertex[0]->idx, pos_facet->vertex[1]->idx, pos_facet->vertex[2]->idx};
        std::sort(vid.begin(), vid.end());
        for (auto val : vid) {
            signature += std::to_string(val) + "_";
        }
    }
    std::string signature;
    Segment *edge[3];
    OrientFacet *pos_facet;
    OrientFacet *neg_facet;
};

struct Tetrahedral {
    Tetrahedral(int idx, Vertex *v[4], OrientFacet *f[4]) {
        tetra_id = idx;
        for (int i = 0; i < 4; ++i) {
            facet[i] = f[i];
            vertex[i] = v[i];
            facet[i]->tedtra = this;
        }
    }
    int tetra_id;
    Vertex *vertex[4];
    OrientFacet *facet[4];
};

class PolyhedralMesh : public Object {
public:
    PolyhedralMesh(Utils::TransformTreeSystem<Primitive> *sys = nullptr) : Object(sys) {}
};

class TetrahedralMesh : public PolyhedralMesh {
public:
    TetrahedralMesh(Utils::TransformTreeSystem<Primitive> *sys = nullptr) : PolyhedralMesh(sys) {}
};
} // namespace Geometry
} // namespace Vernon

#endif
