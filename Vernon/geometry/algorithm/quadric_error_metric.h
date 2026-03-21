#ifndef VERNON_QUADRIC_ERROR_METRIC_H
#define VERNON_QUADRIC_ERROR_METRIC_H

#include "geometry/common.h"

#include <set>

namespace vernon::geometry {

class SurfaceMeshDescriptor;

struct QEMEdgePair : UndirectedEdge {
    QEMEdgePair() = default;
    QEMEdgePair(VertexId v1, VertexId v2) : UndirectedEdge(v1, v2) {}
    Eigen::Vector3f new_pos{Eigen::Vector3f::Zero()};
    float error{0.0f};
};

struct QEMEdgePairCmp {
    bool operator()(const QEMEdgePair &a, const QEMEdgePair &b) const {
        if (a.error != b.error)
            return a.error < b.error;
        VertexId a_min = std::min(a.u, a.v);
        VertexId a_max = std::max(a.u, a.v);
        VertexId b_min = std::min(b.u, b.v);
        VertexId b_max = std::max(b.u, b.v);
        if (a_min != b_min)
            return a_min < b_min;
        return a_max < b_max;
    }
};

/// \brief algorithm to simplify surface mesh
/// refer to siggraph paper: Surface Simplification Using Quadric Error Metrics
class QuadricErrorMetric {
public:
    QuadricErrorMetric(SurfaceMeshDescriptor *desc);
    QuadricErrorMetric(SurfaceMeshDescriptor *desc, float aggregation_threshold);

    void simplify(int num_contractions);
    void simplifyToFaceCount(size_t target_face_count);
    void simplifyToError(float max_error);

private:
    // SurfaceMesh path
    void initQuadrics();
    void buildValidPairs();
    void computePairCost(QEMEdgePair &pair);
    bool contractMinCostPair();

    // SurfaceMesh state
    SurfaceMeshDescriptor *desc_{nullptr};
    std::unordered_map<VertexId, Eigen::Matrix4f> quadrics_;
    std::set<QEMEdgePair, QEMEdgePairCmp> pair_heap_;
    std::unordered_map<UndirectedEdge, QEMEdgePair> pair_lookup_;
    float aggregation_threshold_{0.0f};
};

} // namespace vernon::geometry

#endif