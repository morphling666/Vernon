#ifndef STATIC_MESH_H
#define STATIC_MESH_H

#include <eigen3/Eigen/Eigen>
#include <unordered_set>
#include <vector>

namespace Vernon {
namespace Geometry {

// struct Vertex {
//     Eigen::Vector3f position;
//     std::optional<Eigen::Vector3f> normal;
//     // for 2d/3d uv
//     std::vector<Eigen::VectorXf> uv;
// };
// struct EdgePair {
//     bool operator==(const EdgePair &edge) const {
//         return (u == edge.u && v == edge.v) || (u == edge.v && v == edge.u);
//     }
//     int u, v;
// };

// struct Triangle {
//     PlaneSurface plane;
//     int u, v, w;
// };

// // face could be planar or non-planar
// struct Face {
//     std::vector<Triangle> triangles;
//     std::vector<int> vertex_ids;
// };

// struct Face {
//     template<typename IteratorType, typename Func>
//     bool isPlanar(IteratorType begin, IteratorType end, Func&& func) {
//         return true;
//     }
//     template<typename IteratorType, typename Func>
//     std::vector<std::vector<int>> triangulation(IteratorType begin, IteratorType end, Func&& func) {
//         return std::vector<std::vector<int>>{};
//     }
// };
// class StaticMesh {
// public:
//     StaticMesh() {}
//     StaticMesh(const std::string &obj_path);
//     void loadFromObjFile(const std::string &obj_path);
//     Vertex vertex(int vertex_id) const {
//         if (!used_vertex_id.count(vertex_id)) {
//             VernonLogging.getLogger("geometry").VWarning("vertex {} do not exist!", vertex_id);
//             return Vertex{};
//         }
//         return vertices[vertex_id];
//     }
//     Vertex &vertex(int vertex_id) {
//         return vertices[vertex_id];
//     }
//     void addVertexPosition(int vertex_id, const Eigen::Vector3f &pos) {
//         if (vertex_id >= vertices.size()) {
//             vertices.resize((vertex_id + 1) * 2);
//         }
//         used_vertex_id.insert(vertex_id);
//         vertices[vertex_id].position = pos;
//     }
//     void addVertexNormal(int vertex_id, const Eigen::Vector3f &normal) {
//         if (vertex_id >= vertices.size()) {
//             vertices.resize((vertex_id + 1) * 2);
//         }
//         used_vertex_id.insert(vertex_id);
//         vertices[vertex_id].normal = normal;
//     }
//     void addVertexUV(int vertex_id, const Eigen::VectorXf &uv) {
//         if (vertex_id >= vertices.size()) {
//             vertices.resize((vertex_id + 1) * 2);
//         }
//         used_vertex_id.insert(vertex_id);
//         vertices[vertex_id].uv.emplace_back(uv);
//     }
//     // add planar face with counterclockwise vertex id
//     void addFace(int face_id, const std::vector<int> &vertex_ids) {
//         if (face_id >= face_indices.size()) {
//             face_indices.resize((face_id + 1) * 2);
//         }
//         used_face_id.insert(face_id);
//         face_indices[face_id].vertex_ids = vertex_ids;
//     }
//     // add face with counterclockwise vertex id
//     int addFace(const std::vector<int> &vertex_ids) {
//         int face_id = Utils::firstMissingNonNegative(used_face_id);
//         addFace(face_id, vertex_ids);
//         return face_id;
//     }
// protected:
//     std::vector<Vertex> vertices;
//     std::vector<EdgePair> edge_indices;
//     std::vector<Face> face_indices;
//     std::unordered_set<int> used_vertex_id;
//     std::unordered_set<int> used_edge_id;
//     std::unordered_set<int> used_face_id;
// };

// class MeshCreator {
// public:
//     ECS::Entity loadFromObjFile(const std::string &obj_path);
// };

} // namespace Geometry
} // namespace Vernon
#endif
