#ifndef QUICK_HULL_H
#define QUICK_HULL_H

#include "geometry/algorithm/base.h"
#include "geometry/mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {

// reference https://www.cise.ufl.edu/~ungor/courses/fall06/papers/QuickHull.pdf

class QuickHull {
public:
    QuickHull(PolygonMesh *mesh) : _mesh(mesh) {
        std::unordered_map<int, HalfEdgeVertex *> &vert = _mesh->getVertices();
        for (auto it = vert.begin(); it != vert.end(); ++it) {
            Eigen::Vector3f &pos = it->second->position;
            vertices[it->first] = Eigen::Vector3d(pos.x(), pos.y(), pos.z());
            unassigned_points.insert(it->first);
        }
    }
    template <typename IteratorType, typename GetFunc> QuickHull(IteratorType begin, IteratorType end, GetFunc &&func) {
        int i = 0;
        for (auto it = begin; it != end; ++it, ++i) {
            vertices[i] = std::forward<GetFunc>(func)(it);
            unassigned_points.insert(i);
        }
    }
    PolygonMesh *generate();

private:
    bool aboveFace(int v_id, const std::vector<int> &face);
    int furthestPoint(std::unordered_map<int, std::vector<int>> &convex_faces, int face_id);
    PolygonMesh *_mesh;
    std::unordered_set<int> unassigned_points;
    std::unordered_map<int, std::unordered_set<int>> outside_set;
    std::unordered_map<int, Eigen::Vector3d> vertices;
};

} // namespace Geometry
} // namespace Vernon

#endif