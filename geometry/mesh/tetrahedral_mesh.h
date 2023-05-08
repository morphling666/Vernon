#ifndef TETRAHEDRAL_MESH_H
#define TETRAHEDRAL_MESH_H

#include "geometry/object.h"
#include "mesh.h"

namespace Vernon {

struct Vertex {
    Eigen::Vector3f pos;
    int idx;
};

struct Facet;

struct Segment {
    Vertex *vertex[2];
    std::vector<Facet *> facet;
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
        normal = (w->pos - u->pos).cross(v->pos - u->pos).normalized();
        std::vector<int> canon_perm = canonPermutation(std::vector<int>{u->idx, v->idx, w->idx});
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
    Tetrahedral(int idx, OrientFacet *f[4]) {
        tetra_id = idx;
        std::unordered_set<int> v_ids;
        int index = 0;
        for (int i = 0; i < 4; ++i) {
            facet[i] = f[i];
            if (v_ids.size() < 4) {
                for (int j = 0; j < 3; ++j) {
                    int v_id = facet[i]->vertex[j]->idx;
                    if (v_ids.find(v_id) == v_ids.end()) {
                        vertex[index++] = facet[i]->vertex[j];
                        v_ids.insert(v_id);
                    }
                }
            }
        }
    }
    int tetra_id;
    Vertex *vertex[4];
    OrientFacet *facet[4];
};

class PolyhedralMesh : public Object {
public:
    PolyhedralMesh(Primitive *parent_ = nullptr) : Object(parent_) {}
};

class TetrahedralMesh : public PolyhedralMesh {
public:
    TetrahedralMesh(Primitive *parent_ = nullptr) : PolyhedralMesh(parent_) {}
};

} // namespace Vernon

#endif
