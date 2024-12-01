#include "sphere_mesh.h"
#include "macro.h"

namespace Vernon {
namespace Geometry {

SphereSurfaceMesh::SphereSurfaceMesh(float radius, Eigen::Vector3f center)
    : SurfaceMesh(), _sphere(radius, std::move(center)), latitude_level(24), longitude_level(12) {
    buildMesh();
}

void SphereSurfaceMesh::buildMesh() {
    float latitude_stride = 2 * M_PI / latitude_level;
    float longitude_stride = M_PI / longitude_level;
    int index = 0;
    auto radius = _sphere.radius();
    auto &center = _sphere.center();
    addVertex(index++, Eigen::Vector3f(0, radius, 0) + center);
    for (int i = 1; i < longitude_level; ++i) {
        for (int j = 0; j < latitude_level; ++j) {
            float phi = j * latitude_stride;
            float theta = i * longitude_stride;
            float x = radius * std::sin(theta) * std::sin(phi);
            float y = radius * std::cos(theta);
            float z = radius * std::sin(theta) * std::cos(phi);
            addVertex(index++, Eigen::Vector3f(x, y, z) + center);
        }
    }
    addVertex(index++, Eigen::Vector3f(0, -radius, 0) + center);

    int face_id = 0;
    // top triangles
    int prev_start = -1;
    int start = 1;
    for (int i = 0; i < latitude_level; ++i) {
        std::vector<FaceVertexAttr> vert(3);
        vert[0].id = 0;
        vert[1].id = start + i;
        vert[2].id = start + ((i + 1) % latitude_level);
        addFace(vert);
    }
    // middle quads
    for (int i = 1; i < longitude_level - 1; ++i) {
        prev_start = (i - 1) * latitude_level + 1;
        start = i * latitude_level + 1;
        for (int j = 0; j < latitude_level; ++j) {
            std::vector<FaceVertexAttr> vert(4);
            vert[0].id = prev_start + j;
            vert[1].id = start + j;
            vert[2].id = start + ((j + 1) % latitude_level);
            vert[3].id = prev_start + ((j + 1) % latitude_level);
            addFace(vert);
        }
    }
    // bottom triangles
    prev_start = (longitude_level - 2) * latitude_level + 1;
    start = (longitude_level - 1) * latitude_level + 1;
    for (int i = 0; i < latitude_level; ++i) {
        std::vector<FaceVertexAttr> vert(3);
        vert[0].id = prev_start + i;
        vert[1].id = start;
        vert[2].id = prev_start + ((i + 1) % latitude_level);
        addFace(vert);
    }

    inferNormalFromPosition();
}

} // namespace Geometry
} // namespace Vernon