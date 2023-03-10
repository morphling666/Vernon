#ifndef HALF_EDGE_H
#define HALF_EDGE_H

#include "geometry/primitive.h"
#include "skin.h"
#include <eigen3/Eigen/Eigen>

namespace Vernon {

struct HalfEdgeVertex;
struct HalfEdgeFace;

struct HalfEdgeEdge : public Primitive {
    HalfEdgeEdge(HalfEdgeVertex *vert) {
        vertex = vert;
        pair = NULL;
        next = NULL;
        prev = NULL;
        face = NULL;
        isBoundary = false;
    }
    HalfEdgeVertex *vertex;
    HalfEdgeEdge *pair;
    HalfEdgeEdge *next;
    HalfEdgeEdge *prev;
    HalfEdgeFace *face;
    bool isBoundary;
};

struct HalfEdgeFace : public Primitive {
    HalfEdgeFace(int index, HalfEdgeEdge *e) {
        face_id = index;
        edge = e;
    }
    HalfEdgeEdge *edge;
    Eigen::Vector3f normal;
    int face_id;
};

struct HalfEdgeVertex : public Primitive {
    HalfEdgeVertex(int index, const Eigen::Vector3f &pos) {
        position = pos;
        vertex_id = index;
        edge = NULL;
        isBoundary = false;
        tex.setZero();
        normal.setZero();
        color.setZero();
    }
    Eigen::Vector3f position;
    Eigen::Vector3f normal;
    Eigen::Vector3f dir;
    Eigen::Vector2f tex;
    Eigen::Vector3f color;
    Skin skin;
    HalfEdgeEdge *edge;
    int vertex_id;
    float curvate;
    bool isBoundary;
};

} // namespace Vernon

#endif
