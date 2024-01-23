#include "quick_hull.h"

namespace Vernon {
namespace Geometry {

std::unordered_set<UndirectedEdge, UndirectedEdge::Hash>
findBoundry(std::unordered_map<int, std::vector<int>> &convex_faces, const std::unordered_set<int> &face_index) {
    std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> edges;
    for (auto &f : face_index) {
        std::vector<int> &face_idx = convex_faces[f];
        UndirectedEdge e1(face_idx[0], face_idx[1]);
        UndirectedEdge e2(face_idx[1], face_idx[2]);
        UndirectedEdge e3(face_idx[2], face_idx[0]);
        if (edges.count(e1)) {
            edges.erase(e1);
        } else {
            edges.insert(e1);
        }
        if (edges.count(e2)) {
            edges.erase(e2);
        } else {
            edges.insert(e2);
        }
        if (edges.count(e3)) {
            edges.erase(e3);
        } else {
            edges.insert(e3);
        }
    }
    return std::move(edges);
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
    return std::move(boundry);
}

bool QuickHull::aboveFace(int v_id, const std::vector<int> &face) {
    Eigen::Vector3d e1 = vertices[face[1]] - vertices[face[0]];
    Eigen::Vector3d e2 = vertices[face[2]] - vertices[face[1]];
    Eigen::Vector3d normal = e1.cross(e2).normalized();
    double dist = normal.dot(vertices[v_id] - vertices[face[0]]);
    return dist > 1e-10;
}

int QuickHull::furthestPoint(std::unordered_map<int, std::vector<int>> &convex_faces, int face_id) {
    double furthest = 0;
    int id = -1;
    std::vector<int> &face_idx = convex_faces[face_id];
    Eigen::Vector3d e1 = vertices[face_idx[1]] - vertices[face_idx[0]];
    Eigen::Vector3d e2 = vertices[face_idx[2]] - vertices[face_idx[1]];
    Eigen::Vector3d normal = e1.cross(e2).normalized();
    Eigen::Vector3d &pos = vertices[face_idx[0]];
    for (auto &p : outside_set[face_id]) {
        double dist = normal.dot(vertices[p] - pos);
        if (dist > furthest) {
            furthest = dist;
            id = p;
        }
    }
    return id;
}

PolygonMesh *QuickHull::generate() {
    PolygonMesh *convex = new PolygonMesh();
    std::vector<Eigen::Vector3d> tetra;
    std::vector<int> index;
    std::unordered_map<int, std::vector<int>> convex_faces;
    std::unordered_map<int, Eigen::Vector3d> convex_vertex;
    // create tedrahedron
    for (auto it = vertices.begin(); it != vertices.end(); ++it) {
        tetra.emplace_back(it->second);
        index.emplace_back(it->first);
        if (tetra.size() == 3) {
            Eigen::Vector3d e1 = (tetra[1] - tetra[0]).normalized();
            Eigen::Vector3d e2 = (tetra[2] - tetra[0]).normalized();
            if (e1.cross(e2).norm() < 1e-10) {
                // degenrate case
                tetra.pop_back();
                index.pop_back();
            }
        }
        if (tetra.size() == 4) {
            double orient = orientND(std::array<Eigen::Vector3d, 4>{tetra[0], tetra[1], tetra[2], tetra[3]});
            if (std::abs(orient) < 1e-10) {
                // degenrate case
                tetra.pop_back();
                index.pop_back();
                continue;
            }
            if (orient > 0) {
                convex_vertex[index[0]] = tetra[0];
                convex_vertex[index[1]] = tetra[1];
                convex_vertex[index[2]] = tetra[2];
                convex_vertex[index[3]] = tetra[3];

                convex_faces[0] = std::vector<int>{index[0], index[1], index[2]};
                convex_faces[1] = std::vector<int>{index[1], index[0], index[3]};
                convex_faces[2] = std::vector<int>{index[2], index[1], index[3]};
                convex_faces[3] = std::vector<int>{index[0], index[2], index[3]};
            } else {
                convex_vertex[index[0]] = tetra[0];
                convex_vertex[index[1]] = tetra[1];
                convex_vertex[index[2]] = tetra[2];
                convex_vertex[index[3]] = tetra[3];

                convex_faces[0] = std::vector<int>{index[0], index[2], index[1]};
                convex_faces[1] = std::vector<int>{index[0], index[1], index[3]};
                convex_faces[2] = std::vector<int>{index[1], index[2], index[3]};
                convex_faces[3] = std::vector<int>{index[2], index[0], index[3]};
            }
            break;
        }
    }
    for (auto &idx : index) {
        unassigned_points.erase(idx);
    }
    int convex_face_id = 4;
    for (auto it = convex_faces.begin(); it != convex_faces.end(); ++it) {
        for (auto v_it = unassigned_points.begin(); v_it != unassigned_points.end();) {
            if (aboveFace(*v_it, it->second)) {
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
            int v_id = furthestPoint(convex_faces, face_id);
            convex_vertex[v_id] = vertices[v_id];
            std::unordered_set<int> visible_set;
            for (auto &face : convex_faces) {
                if (aboveFace(v_id, face.second))
                    visible_set.insert(face.first);
            }
            std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> horizon_ridge =
                findBoundry(convex_faces, visible_set);
            unassigned_points.clear();
            for (auto f_it = visible_set.begin(); f_it != visible_set.end(); ++f_it) {
                convex_faces.erase(*f_it);
                for (auto &out_v : outside_set[*f_it]) {
                    unassigned_points.insert(out_v);
                }
                outside_set.erase(*f_it);
            }
            unassigned_points.erase(v_id);
            std::vector<int> new_face;
            for (auto &edge : horizon_ridge) {
                convex_faces[convex_face_id] = std::vector<int>{edge.u, edge.v, v_id};
                new_face.emplace_back(convex_face_id);
                ++convex_face_id;
            }
            for (auto &f_id : new_face) {
                for (auto v_it = unassigned_points.begin(); v_it != unassigned_points.end();) {
                    if (aboveFace(*v_it, convex_faces[f_id])) {
                        outside_set[f_id].insert(*v_it);
                        v_it = unassigned_points.erase(v_it);
                    } else {
                        ++v_it;
                    }
                }
            }
        }
    }
    for (auto it = convex_faces.begin(); it != convex_faces.end(); ++it) {
        std::vector<int> &face_idx = it->second;
        Eigen::Vector3f v1 = Eigen::Vector3f(convex_vertex[face_idx[0]].x(), convex_vertex[face_idx[0]].y(),
                                             convex_vertex[face_idx[0]].z());
        Eigen::Vector3f v2 = Eigen::Vector3f(convex_vertex[face_idx[1]].x(), convex_vertex[face_idx[1]].y(),
                                             convex_vertex[face_idx[1]].z());
        Eigen::Vector3f v3 = Eigen::Vector3f(convex_vertex[face_idx[2]].x(), convex_vertex[face_idx[2]].y(),
                                             convex_vertex[face_idx[2]].z());
        convex->addVertex(face_idx[0], v1);
        convex->addVertex(face_idx[1], v2);
        convex->addVertex(face_idx[2], v3);

        convex->addFace(it->first, it->second);
    }
    convex->meshFinalized();
    return convex;
}

} // namespace Geometry
} // namespace Vernon