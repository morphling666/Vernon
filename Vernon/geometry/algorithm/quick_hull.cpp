#include "quick_hull.h"
#include "geometry/algorithm/base.h"
#include "geometry/common/mesh_topology.h"

#include <Eigen/Dense>
#include <array>
#include <cmath>

namespace vernon {
namespace geometry {

std::unordered_set<UndirectedEdge> findBoundry(std::unordered_map<int, std::vector<int>> &convex_faces,
                                               const std::unordered_set<int> &face_index) {
    std::unordered_set<UndirectedEdge> edges;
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
    return edges;
}

QuickHull::QuickHull(const std::vector<Eigen::Vector3d> &points) {
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        vertices[i] = points[i];
        unassigned_points.insert(i);
    }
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

std::vector<int> QuickHull::initialTetrahedron() const {
    const int count = static_cast<int>(vertices.size());
    if (count < 4) {
        return {};
    }
    // Seeding with the first points, in hash order, that pass absolute degeneracy tests leaves a thin mesh (e.g. the
    // glider's fuselage plate) with no seed at all. The extreme points span the cloud whatever its scale and order.
    std::array<int, 6> extremes{};
    extremes.fill(0);
    for (int i = 1; i < count; ++i) {
        for (int axis = 0; axis < 3; ++axis) {
            if (vertices.at(i)(axis) < vertices.at(extremes[2 * axis])(axis)) {
                extremes[2 * axis] = i;
            }
            if (vertices.at(i)(axis) > vertices.at(extremes[2 * axis + 1])(axis)) {
                extremes[2 * axis + 1] = i;
            }
        }
    }
    int a = extremes[0];
    int b = extremes[1];
    for (int i : extremes) {
        for (int j : extremes) {
            if ((vertices.at(i) - vertices.at(j)).squaredNorm() > (vertices.at(a) - vertices.at(b)).squaredNorm()) {
                a = i;
                b = j;
            }
        }
    }
    const Eigen::Vector3d &pa = vertices.at(a);
    const Eigen::Vector3d axis = vertices.at(b) - pa;
    const double scale = axis.norm();
    if (scale == 0.0) {
        return {};
    }
    const double tolerance = 1e-10 * scale;
    int c = -1;
    double farthest = tolerance * scale;
    for (int i = 0; i < count; ++i) {
        const double twice_area = axis.cross(vertices.at(i) - pa).norm();
        if (twice_area > farthest) {
            farthest = twice_area;
            c = i;
        }
    }
    if (c < 0) {
        return {};
    }
    const Eigen::Vector3d normal = axis.cross(vertices.at(c) - pa).normalized();
    int d = -1;
    farthest = tolerance;
    for (int i = 0; i < count; ++i) {
        const double height = std::abs(normal.dot(vertices.at(i) - pa));
        if (height > farthest) {
            farthest = height;
            d = i;
        }
    }
    if (d < 0) {
        return {};
    }
    return {a, b, c, d};
}

SurfaceMesh QuickHull::generate() {
    std::unordered_map<int, std::vector<int>> convex_faces;
    std::unordered_map<int, Eigen::Vector3d> convex_vertex;
    const std::vector<int> index = initialTetrahedron();
    if (index.size() == 4) {
        const std::array<Eigen::Vector3d, 4> tetra{vertices.at(index[0]), vertices.at(index[1]), vertices.at(index[2]),
                                                   vertices.at(index[3])};
        for (int i = 0; i < 4; ++i) {
            convex_vertex[index[i]] = tetra[i];
        }
        if (orientND(tetra) > 0) {
            convex_faces[0] = std::vector<int>{index[0], index[1], index[2]};
            convex_faces[1] = std::vector<int>{index[1], index[0], index[3]};
            convex_faces[2] = std::vector<int>{index[2], index[1], index[3]};
            convex_faces[3] = std::vector<int>{index[0], index[2], index[3]};
        } else {
            convex_faces[0] = std::vector<int>{index[0], index[2], index[1]};
            convex_faces[1] = std::vector<int>{index[0], index[1], index[3]};
            convex_faces[2] = std::vector<int>{index[1], index[2], index[3]};
            convex_faces[3] = std::vector<int>{index[2], index[0], index[3]};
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
            std::unordered_set<UndirectedEdge> horizon_ridge = findBoundry(convex_faces, visible_set);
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
    std::vector<Eigen::Vector3f> positions;
    std::vector<u32> face_sizes;
    std::vector<PointIndex> corner_points;
    std::unordered_map<int, PointIndex> hull_points;
    for (const auto &[face_id, face] : convex_faces) {
        for (int point : face) {
            auto [iter, inserted] = hull_points.try_emplace(point, PointIndex(static_cast<u32>(positions.size())));
            if (inserted) {
                positions.push_back(convex_vertex[point].cast<float>());
            }
            corner_points.push_back(iter->second);
        }
        face_sizes.push_back(static_cast<u32>(face.size()));
    }
    return SurfaceMesh::fromPolygons(std::move(positions), face_sizes, corner_points)
        .expect("hull faces are triangles over distinct points");
}

} // namespace geometry
} // namespace vernon