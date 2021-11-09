#include <eigen3/Eigen/Eigen>

using namespace Eigen;

struct HalfEdgeVertex;
struct HalfEdgeFace;

struct HalfEdgeEdge{
    HalfEdgeEdge(HalfEdgeVertex *vert){
        vertex = vert;
        pair = NULL;
        next = NULL;
        face = NULL;
    }
    HalfEdgeVertex *vertex;
    HalfEdgeEdge *pair;
    HalfEdgeEdge *next;
    HalfEdgeFace *face;
};

struct HalfEdgeFace{
    HalfEdgeFace(int index, HalfEdgeEdge *e){
        face_id = index;
        edge = e;
    }
    HalfEdgeEdge *edge;
    int face_id;
};

struct HalfEdgeVertex{
    HalfEdgeVertex(int index, Eigen::Vector3f &pos){
        position = pos;
        vertex_id = index;
        edge = NULL;
    }
    Vector3f position;
    Vector3f normal;
    VectorXf tex;
    HalfEdgeEdge *edge;
    int vertex_id;
};