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
            vertices[it->first] = it->second->position;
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
    inline bool aboveFace(const Eigen::Vector3f &point, HalfEdgeFace *face) {
        float dist = face->normal.dot(point - face->edge->vertex->position);
        return dist > 0;
    }
    int furthestPoint(PolygonMesh *convex, int face_id) {
        float furthest = 0;
        int id = -1;
        HalfEdgeFace *face = convex->getFaces()[face_id];
        Eigen::Vector3f &n = face->normal;
        Eigen::Vector3f &pos = face->edge->vertex->position;
        for (auto &p : outside_set[face_id]) {
            float dist = n.dot(vertices[p] - pos);
            if (dist > furthest) {
                furthest = dist;
                id = p;
            }
        }
        return id;
    }
    std::vector<HalfEdgeEdge *> findBoundry(PolygonMesh *convex, const std::unordered_set<int> &face_index) {
        std::vector<HalfEdgeEdge *> boundry;
        for (auto &f : face_index) {
            for (auto &edge : convex->getFaces()[f]->getEdges()) {
                // if (edge->pair->face == nullptr) {
                //     boundry.emplace_back(edge->pair);
                //     std::cout<<"oppo no face"<<std::endl;
                // } else if (!face_index.count(edge->pair->face->face_id)) {
                //     boundry.emplace_back(edge->pair);
                // }
                if (edge->pair->face && !face_index.count(edge->pair->face->face_id)) {
                    boundry.emplace_back(edge->pair);
                }
            }
        }
        return boundry;
    }
    PolygonMesh *_mesh;
    std::unordered_set<int> unassigned_points;
    std::unordered_map<int, std::unordered_set<int>> outside_set;
    std::unordered_map<int, Eigen::Vector3f> vertices;
};

} // namespace Geometry
} // namespace Vernon

#endif