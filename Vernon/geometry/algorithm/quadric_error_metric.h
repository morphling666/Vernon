#ifndef VERNON_QUADRIC_ERROR_METRIC_H
#define VERNON_QUADRIC_ERROR_METRIC_H

#include "geometry/surface_mesh/surface_mesh.h"

#include <Eigen/Core>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::geometry {

/// \brief Surface simplification by vertex-pair contraction ordered by quadric error.
/// refer to siggraph paper: Surface Simplification Using Quadric Error Metrics
/// The quadrics and pairs are kept per point outside the mesh and follow the moves of each merge, so the mesh must
/// not be edited by anyone else while it simplifies.
class QuadricErrorMetric {
public:
    /// \param aggregation_threshold: vertices closer than this are paired even without an edge between them
    explicit QuadricErrorMetric(SurfaceMesh &mesh, f32 aggregation_threshold = 0.0f);

    void simplify(int num_contractions);
    void simplifyToFaceCount(usize target_face_count);
    void simplifyToError(f32 max_error);

private:
    struct Pair {
        PointIndex keep;
        PointIndex kill;
        Eigen::Vector3f position;
        f32 error;
    };

    static u64 pairKey(PointIndex a, PointIndex b);
    void initQuadrics();
    void buildValidPairs();
    Pair evaluatePair(PointIndex keep, PointIndex kill) const;
    void insertPair(PointIndex keep, PointIndex kill);
    void erasePair(u64 key);
    /// \brief the pairs of point `from` become pairs of point `to`, which has none; `partners_[from]` itself moves
    /// with `applyMoves`
    void renamePoint(PointIndex from, PointIndex to);
    bool contractMinCostPair();

    SurfaceMesh &mesh_;
    f32 aggregation_threshold_;
    std::vector<Eigen::Matrix4f> quadrics_;
    std::unordered_map<u64, Pair> pairs_;
    std::set<std::pair<f32, u64>> heap_;
    // per point, the points it is paired with
    std::vector<std::unordered_set<u32>> partners_;
};

} // namespace vernon::geometry

#endif
