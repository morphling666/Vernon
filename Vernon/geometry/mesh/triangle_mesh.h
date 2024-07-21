#ifndef TRIANGLE_MESH_H
#define TRIANGLE_MESH_H

#include "polygon_mesh.h"

namespace Vernon {
namespace Geometry {
class TriangleMesh : public PolygonMesh {
public:
    TriangleMesh();
    void loopSubdivision();
    void subdivision(SubdivisionType type, int level) override;
    ~TriangleMesh();
    // void localSubdivision(std::unordered_set<int> &face_index, std::unordered_map<int, bool> &boundry_vertex);
};
} // namespace Geometry
} // namespace Vernon
#endif // TRIANGLE_MESH_H
