#ifndef STATIC_MESH_H
#define STATIC_MESH_H

#include <eigen3/Eigen/Eigen>
#include <unordered_set>
#include <vector>

// #include "geometry/algorithm/base.h"

namespace Vernon {
namespace Geometry {

// struct Vertex {
//     Eigen::Vector3f position;
//     std::unordered_map<int, Eigen::Vector3f> each_triangle_normal;
//     // if obj file has normal info, directly use that. Otherwise, normal will be average of each_triangle_normal
//     std::optional<Eigen::Vector3f> normal;
//     // one vertex may have multiple uvs(2d/3d uv)
//     std::vector<Eigen::VectorXf> uv;
// };

// struct EdgePair {
//     EdgePair(): u(-1), v(-1) {}
//     EdgePair(int v1, int v2): u(v1), v(v2) {}
//     bool operator==(const EdgePair &edge) const {
//         return (u == edge.u && v == edge.v) || (u == edge.v && v == edge.u);
//     }
//     std::unordered_map<int, Eigen::Vector3f> each_triangle_normal;
//     Eigen::Vector3f normal;
//     int u, v;
// };

// struct EdgePairHash {
//     size_t operator()(const EdgePair &ep) const { return ep.u ^ ep.v; }
// };
// struct Triangle {
//     Triangle(): u(-1), v(-1), w(-1) {}
//     Triangle(int v1, int v2, int v3): u(v1), v(v2), w(v3) {}
//     // PlaneSurface plane;
//     Eigen::Vector3f normal;
//     int u, v, w;
// };

// // face could be planar or non-planar

// struct Face {
//     template<typename IteratorType>
//     static bool isPlanar(IteratorType begin, IteratorType end, std::function<Eigen::Vector3f&(IteratorType)> func) {
//         std::vector<Eigen::Vector3f> triangle;
//         for (auto it = begin; it != end; ++it) {
//             Eigen::Vector3f& v = func(it);
//             triangle.emplace_back(v);
//             if (triangle.size() == 3) {
//                 // promise not degenerate case
//                 Eigen::Vector3f e1 = (triangle[1] - triangle[0]).normalized();
//                 Eigen::Vector3f e2 = (triangle[2] - triangle[0]).normalized();
//                 if (e1.cross(e2).norm() < 1e-6) {
//                     triangle.pop_back();
//                 }
//             } else if (triangle.size() > 3) {
//                 float orient = orientND(std::array<Eigen::Vector3f, 4>{triangle[0], triangle[1], triangle[2],
//                 triangle.back()}); if (std::abs(orient) > 1e-6) {
//                     // have tetrhedron, not planar
//                     return false;
//                 }
//             }
//         }
//         if (triangle.size() < 3) {
//             // all points on a line
//             return false;
//         }
//         return true;
//     }
//     static std::vector<Triangle> triangulation(const std::vector<int> &vertex_ids,
//     std::function<Eigen::Vector3f&(int)> func) {
//         std::vector<Triangle> res;
//         // TODO: FIXME, it only consider a default sequence, not true triangle face
//         for (size_t i = 1; i < vertex_ids.size() - 1; ++i) {
//             int u = vertex_ids[0];
//             int v = vertex_ids[i];
//             int w = vertex_ids[i + 1];
//             res.emplace_back(Triangle{u, v, w});
//         }
//         return std::move(res);
//     }
//     std::vector<Triangle> triangles;
//     std::vector<int> vertex_ids;
// };

class StaticMesh {
public:
    StaticMesh() {}
    StaticMesh(const std::string &obj_path);
    void loadFromObjFile(const std::string &obj_path);
    //     Vertex vertex(int vertex_id) const {
    //         if (!vertices.count(vertex_id)) {
    //             // VLogging.getLogger("geometry").VWarning("vertex {} do not exist!", vertex_id);
    //             return Vertex{};
    //         }
    //         return vertices.at(vertex_id);
    //     }
    //     Vertex &vertex(int vertex_id) {
    //         return vertices[vertex_id];
    //     }
    //     void addVertexPosition(int vertex_id, const Eigen::Vector3f &pos) {
    //         vertices[vertex_id].position = pos;
    //     }
    //     void addVertexNormal(int vertex_id, const Eigen::Vector3f &normal) {
    //         vertices[vertex_id].normal = normal;
    //     }
    //     void addVertexUV(int vertex_id, const Eigen::VectorXf &uv) {
    //         vertices[vertex_id].uv.emplace_back(uv);
    //     }
    //     // add planar face with counterclockwise vertex id
    //     void addFace(int face_id, const std::vector<int> &vertex_ids) {
    //         if (!face_indices.count(face_id)) {
    //             face_indices[face_id].vertex_ids = vertex_ids;
    //             for (size_t i = 0; i < vertex_ids.size(); ++i) {
    //                 EdgePair ep(vertex_ids[i], vertex_ids[(i + 1) % vertex_ids.size()]);
    //                 if (!used_edge_id.count(ep)) {
    //                     used_edge_id[ep] = max_edge_idx;
    //                     edge_indices[max_edge_idx] = ep;
    //                     ++max_edge_idx;
    //                 }
    //             }
    //         }
    //     }
    // protected:
    //     std::unordered_map<int, Vertex> vertices;
    //     std::unordered_map<int, EdgePair> edge_indices;
    //     std::unordered_map<int, Face> face_indices;
    //     std::unordered_map<EdgePair, int, EdgePairHash> used_edge_id;
    //     int max_edge_idx = 0;
};

} // namespace Geometry
} // namespace Vernon
#endif
