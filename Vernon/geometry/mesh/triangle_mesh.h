#ifndef TRIANGLE_MESH_H
#define TRIANGLE_MESH_H

#include "polygon_mesh.h"

namespace vernon {
namespace geometry {
class TriangleMesh : public PolygonMesh {
public:
    TriangleMesh();
    void loopSubdivision();
    void subdivision(SubdivisionType type, int level) override;
    ~TriangleMesh();
    // void localSubdivision(std::unordered_set<int> &face_index, std::unordered_map<int, bool> &boundry_vertex);
};
} // namespace geometry
} // namespace vernon
#endif // TRIANGLE_MESH_H
