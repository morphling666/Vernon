#ifndef QUICK_HULL_H
#define QUICK_HULL_H

#include "geometry/surface_mesh/surface_mesh.h"

#include <Eigen/Core>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace geometry {

// reference https://www.cise.ufl.edu/~ungor/courses/fall06/papers/QuickHull.pdf

class QuickHull {
public:
    explicit QuickHull(const std::vector<Eigen::Vector3d> &points);

    /// \brief triangulated hull over the input points that lie on it
    SurfaceMesh generate();

private:
    /// Ids of four points spanning a tetrahedron of the cloud's scale, or empty when the cloud is flat.
    std::vector<int> initialTetrahedron() const;
    bool aboveFace(int v_id, const std::vector<int> &face);
    int furthestPoint(std::unordered_map<int, std::vector<int>> &convex_faces, int face_id);
    std::unordered_set<int> unassigned_points;
    std::unordered_map<int, std::unordered_set<int>> outside_set;
    std::unordered_map<int, Eigen::Vector3d> vertices;
};

} // namespace geometry
} // namespace vernon

#endif
