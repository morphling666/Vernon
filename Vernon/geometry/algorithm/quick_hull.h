#ifndef QUICK_HULL_H
#define QUICK_HULL_H

#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon {
namespace geometry {

// reference https://www.cise.ufl.edu/~ungor/courses/fall06/papers/QuickHull.pdf

class QuickHull {
public:
    QuickHull(const SurfaceMesh &mesh);
    template <typename IteratorType>
    QuickHull(IteratorType begin, IteratorType end, const std::function<Eigen::Vector3d(IteratorType)> &func) {
        int i = 0;
        for (auto it = begin; it != end; ++it, ++i) {
            vertices[i] = func(it);
            unassigned_points.insert(i);
        }
    }

    template <typename MeshTy> void operator>>(MeshTy &convex) {
        generate(convex.getDescriptor());
        convex.commitDescriptor();
        convex.build();
    }

private:
    void generate(SurfaceMeshDescriptor *desc);
    bool aboveFace(int v_id, const std::vector<int> &face);
    int furthestPoint(std::unordered_map<int, std::vector<int>> &convex_faces, int face_id);
    std::unordered_set<int> unassigned_points;
    std::unordered_map<int, std::unordered_set<int>> outside_set;
    std::unordered_map<int, Eigen::Vector3d> vertices;
};

} // namespace geometry
} // namespace vernon

#endif