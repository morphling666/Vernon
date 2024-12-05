#ifndef VERNON_QUADRIC_ERROR_METRIC_H
#define VERNON_QUADRIC_ERROR_METRIC_H

#include "geometry/common.h"

namespace Vernon {
namespace Geometry {

struct HalfEdgeEdge;
class PolygonMesh;
// class SurfaceMesh;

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

/// \brief algorithm to simplify surface mesh
/// refer to siggraph paper: Surface Simplification Using Quadric Error Metrics
class QuadricErrorMetric {
public:
    QuadricErrorMetric(PolygonMesh *mesh);
    void simplify(int level);

private:
    void updateQuadricError(int idx);
    void deleteQuadricError(int idx, const std::vector<HalfEdgeEdge *> &edge_set);

    void updateQEMEdgePair(QEMEdgePair &ep);
    void updateErrorMap(int idx, const std::vector<HalfEdgeEdge *> &edge_set);
    // qem mesh simplification method
    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<QEMEdgePair, QEMEdgePair::Hash> qem_edge_pairs;
    // sort by quadric error
    std::map<QEMEdgePair, std::vector<int>> quadric_error;

    PolygonMesh *_mesh;
};

} // namespace Geometry
} // namespace Vernon

#endif