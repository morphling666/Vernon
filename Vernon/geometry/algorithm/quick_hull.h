#ifndef QUICK_HULL_H
#define QUICK_HULL_H

#include "geometry/algorithm/base.h"
#include "geometry/volume_mesh/polygon_mesh.h"

namespace vernon {
namespace geometry {

// reference https://www.cise.ufl.edu/~ungor/courses/fall06/papers/QuickHull.pdf

class QuickHull {
public:
    QuickHull(PolygonMesh *mesh) {
        std::unordered_map<int, HalfEdgeVertex *> &vert = mesh->getVertices();
        for (auto it = vert.begin(); it != vert.end(); ++it) {
            Eigen::Vector3f &pos = it->second->position;
            vertices[it->first] = Eigen::Vector3d(pos.x(), pos.y(), pos.z());
            unassigned_points.insert(it->first);
        }
    }
    template <typename IteratorType>
    QuickHull(IteratorType begin, IteratorType end, const std::function<Eigen::Vector3d(IteratorType)> &func) {
        int i = 0;
        for (auto it = begin; it != end; ++it, ++i) {
            vertices[i] = func(it);
            unassigned_points.insert(i);
        }
    }
    PolygonMesh *generate();

private:
    bool aboveFace(int v_id, const std::vector<int> &face);
    int furthestPoint(std::unordered_map<int, std::vector<int>> &convex_faces, int face_id);
    std::unordered_set<int> unassigned_points;
    std::unordered_map<int, std::unordered_set<int>> outside_set;
    std::unordered_map<int, Eigen::Vector3d> vertices;
};

} // namespace geometry
} // namespace vernon

#endif