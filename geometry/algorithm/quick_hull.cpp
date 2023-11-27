#include "quick_hull.h"

namespace Vernon {
namespace Geometry {

PolygonMesh *QuickHull::generate() {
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
            if (orient > 0) {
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
    for (auto &idx : index) {
        unassigned_points.erase(idx);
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
            convex->addVertex(v_id, vertices[v_id]);
            std::unordered_set<int> visible_set;
            visible_set.insert(face_id);
            std::unordered_set<int> neighbour_face = visible_set;
            while (!neighbour_face.empty()) {
                std::unordered_set<int> tmp_set;
                for (auto vis_face_it = neighbour_face.begin(); vis_face_it != neighbour_face.end(); ++vis_face_it) {
                    HalfEdgeFace *tmp_face = convex->getFaces()[*vis_face_it];
                    for (auto &face_vert : tmp_face->getVertices()) {
                        std::unique_ptr<std::vector<HalfEdgeFace *>> fs = convex->getAdjacentFace(face_vert->vertex_id);
                        for (auto &f : *fs) {
                            if (!visible_set.count(f->face_id) && aboveFace(vertices[v_id], f)) {
                                visible_set.insert(f->face_id);
                                tmp_set.insert(f->face_id);
                            }
                        }
                    }
                }
                neighbour_face = tmp_set;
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
            unassigned_points.erase(v_id);
            std::vector<int> new_face;
            for (auto &edge : horizon_ridge) {
                std::vector<int> vert_ids;
                vert_ids.emplace_back(edge->vertex->vertex_id);
                vert_ids.emplace_back(edge->pair->vertex->vertex_id);
                vert_ids.emplace_back(v_id);
                if (convex->addFace(convex_face_id, vert_ids) == 0) {
                    new_face.emplace_back(convex_face_id);
                    ++convex_face_id;
                } else {
                    throw std::runtime_error("quick hull failed. Lead to non-manifold");
                }
            }
            for (auto &f_id : new_face) {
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

} // namespace Geometry
} // namespace Vernon