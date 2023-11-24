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
    PolygonMesh *generate() {
        PolygonMesh *convex = new PolygonMesh();
        std::vector<Eigen::Vector3f> tetra;
        std::vector<int> index;
        // create tedrahedron
        for (auto it = vertices.begin(); it != vertices.end(); ++it) {
            tetra.emplace_back(it->second);
            index.emplace_back(it->first);
            if (tetra.size() == 3) {
                Eigen::Vector3f e1 = tetra[1] - tetra[0];
                Eigen::Vector3f e2 = tetra[2] - tetra[0];
                if (e1.cross(e2).norm() < 1e-6) {
                    // degenrate case
                    tetra.pop_back();
                    index.pop_back();
                }
            }
            if (tetra.size() == 4) {
                float orient = orientND(std::array<Eigen::Vector3f, 4>{tetra[0], tetra[1], tetra[2], tetra[3]});
                if (std::abs(orient) < 1e-6) {
                    // degenrate case
                    tetra.pop_back();
                    index.pop_back();
                    continue;
                }
                if (orient < 0) {
                    convex->addVertex(index[0], tetra[0]);
                    convex->addVertex(index[1], tetra[1]);
                    convex->addVertex(index[2], tetra[2]);
                    convex->addVertex(index[3], tetra[3]);
                    convex->addFace(0, std::vector<int>{index[0], index[1], index[2]});
                    convex->addFace(1, std::vector<int>{index[1], index[0], index[3]});
                    convex->addFace(2, std::vector<int>{index[2], index[1], index[3]});
                    convex->addFace(3, std::vector<int>{index[0], index[2], index[3]});
                } else {
                    convex->addVertex(index[0], tetra[0]);
                    convex->addVertex(index[1], tetra[1]);
                    convex->addVertex(index[2], tetra[2]);
                    convex->addVertex(index[3], tetra[3]);
                    convex->addFace(0, std::vector<int>{index[0], index[2], index[1]});
                    convex->addFace(1, std::vector<int>{index[0], index[1], index[3]});
                    convex->addFace(2, std::vector<int>{index[1], index[2], index[3]});
                    convex->addFace(3, std::vector<int>{index[2], index[0], index[3]});
                }
                break;
            }
        }
        int convex_face_id = 4;
        for (auto it = convex->getFaces().begin(); it != convex->getFaces().end(); ++it) {
            for (auto v_it = unassigned_points.begin(); v_it != unassigned_points.end();) {
                if (aboveFace(vertices[*v_it], it->second)) {
                    outside_set[it->first].insert(*v_it);
                    v_it = unassigned_points.erase(v_it);
                } else {
                    ++v_it;
                }
            }
        }
        while (!outside_set.empty()) {
            auto it = outside_set.begin();
            if (it->second.size()) {
                int face_id = it->first;
                int v_id = furthestPoint(convex, face_id);
                visible_set.insert(face_id);
                std::unordered_set<int> neighbour_face;
                for (auto vis_face_it = visible_set.begin(); vis_face_it != visible_set.end(); ++vis_face_it) {
                    HalfEdgeFace *tmp_face = convex->getFaces()[*vis_face_it];
                    for (auto &face_vert : tmp_face->getVertices()) {
                        std::unique_ptr<std::vector<HalfEdgeFace *>> fs = convex->getAdjacentFace(face_vert->vertex_id);
                        for (auto f : *fs) {
                            if (!neighbour_face.count(f->face_id)) {
                                neighbour_face.insert(f->face_id);
                            }
                        }
                    }
                }
                for (auto &nei_fid : neighbour_face) {
                    HalfEdgeFace *face = convex->getFaces()[nei_fid];
                    if (aboveFace(vertices[v_id], face)) {
                        visible_set.insert(face->face_id);
                    }
                }
                std::vector<HalfEdgeEdge *> horizon_ridge = findBoundry(convex, visible_set);
                unassigned_points.clear();
                for (auto f_it = visible_set.begin(); f_it != visible_set.end(); ++f_it) {
                    convex->deleteFace(*f_it);
                    for (auto &out_v : outside_set[*f_it]) {
                        unassigned_points.insert(out_v);
                    }
                    outside_set.erase(*f_it);
                }
                std::vector<int> new_face;
                for (auto edge : horizon_ridge) {
                    std::vector<int> vert_ids;
                    vert_ids.emplace_back(edge->vertex->vertex_id);
                    vert_ids.emplace_back(edge->pair->vertex->vertex_id);
                    vert_ids.emplace_back(v_id);
                    convex->addFace(convex_face_id, vert_ids);
                    new_face.emplace_back(convex_face_id);
                    ++convex_face_id;
                }
                for (auto f_id : new_face) {
                    for (auto v_it = unassigned_points.begin(); v_it != unassigned_points.end();) {
                        if (aboveFace(vertices[*v_it], convex->getFaces()[f_id])) {
                            outside_set[f_id].insert(*v_it);
                            v_it = unassigned_points.erase(v_it);
                        } else {
                            ++v_it;
                        }
                    }
                }
            }
        }
        convex->meshFinalized();
        return convex;
    }

private:
    inline bool aboveFace(const Eigen::Vector3f &point, HalfEdgeFace *face) {
        float dist = face->normal.dot(point - face->edge->vertex->position);
        return dist > 0;
    }
    int furthestPoint(PolygonMesh *convex, int face_id) {
        float furthest = -std::numeric_limits<float>::max();
        int id = -1;
        for (auto &p : outside_set[face_id]) {
            HalfEdgeFace *face = convex->getFaces()[face_id];
            Eigen::Vector3f &n = face->normal;
            Eigen::Vector3f &pos = face->edge->vertex->position;
            float dist = n.dot(convex->getVertices()[p]->position - pos);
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
                if (edge->pair->face == nullptr)
                    boundry.emplace_back(edge->pair);
                else if (!face_index.count(edge->pair->face->face_id)) {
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
    std::unordered_set<int> visible_set;
};

} // namespace Geometry
} // namespace Vernon

#endif