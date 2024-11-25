#include "sphere.h"
#include <fstream>
#include <iostream>

namespace Vernon {
namespace Geometry {

SphereMesh::SphereMesh() : PolygonMesh(), _sphere(1.0f), latitude_level(24), longitude_level(12), radius(0.6) {
    generateShpere();
}

SphereMesh::SphereMesh(float r, Eigen::Vector3f origin)
    : PolygonMesh(), _sphere(r, std::move(origin)), latitude_level(24), longitude_level(12), radius(r) {
    _frame.localOrigin() = _sphere.center();
    _frame.origin() = _sphere.center();
    generateShpere();
    translate(_sphere.center());
}

void SphereMesh::generateShpere() {
    /* unique_ptr<ImplicitSurface> sphere_surface = make_unique<SphereSurface>(radius);
    float epislon = 0.1;
    float min_x = centroid.x() - radius - epislon;
    float min_y = centroid.y() - radius - epislon;
    float min_z = centroid.z() - radius - epislon;

    float max_x = centroid.x() + radius + epislon;
    float max_y = centroid.y() + radius + epislon;
    float max_z = centroid.z() + radius + epislon;
    BoundBox3f region(Eigen::Vector3f(min_x, min_y, min_z), Eigen::Vector3f(max_x, max_y, max_z));

    generateImplicitSurface(region, 5, sphere_surface);*/
    float latitude_stride = 2 * PI / latitude_level;
    float longitude_stride = PI / longitude_level;
    int index = 0;
    addVertex(index++, Eigen::Vector3f(0, radius, 0));
    for (int i = 1; i < longitude_level; ++i) {
        for (int j = 0; j < latitude_level; ++j) {
            float phi = j * latitude_stride;
            float theta = i * longitude_stride;
            float x = radius * std::sin(theta) * std::sin(phi);
            float y = radius * std::cos(theta);
            float z = radius * std::sin(theta) * std::cos(phi);
            addVertex(index++, Eigen::Vector3f(x, y, z));
        }
    }
    addVertex(index++, Eigen::Vector3f(0, -radius, 0));

    int face_id = 0;
    // top triangles
    int prev_start = -1;
    int start = 1;
    for (int i = 0; i < latitude_level; ++i) {
        std::vector<int> vert(3, 0);
        vert[0] = 0;
        vert[1] = start + i;
        vert[2] = start + ((i + 1) % latitude_level);
        addFace(face_id++, vert);
    }
    // middle quads
    for (int i = 1; i < longitude_level - 1; ++i) {
        prev_start = (i - 1) * latitude_level + 1;
        start = i * latitude_level + 1;
        for (int j = 0; j < latitude_level; ++j) {
            std::vector<int> vert(4, 0);
            vert[0] = prev_start + j;
            vert[1] = start + j;
            vert[2] = start + ((j + 1) % latitude_level);
            vert[3] = prev_start + ((j + 1) % latitude_level);
            addFace(face_id++, vert);
        }
    }
    // bottom triangles
    prev_start = (longitude_level - 2) * latitude_level + 1;
    start = (longitude_level - 1) * latitude_level + 1;
    for (int i = 0; i < latitude_level; ++i) {
        std::vector<int> vert(3, 0);
        vert[0] = prev_start + i;
        vert[1] = start;
        vert[2] = prev_start + ((i + 1) % latitude_level);
        addFace(face_id++, vert);
    }
    meshFinalized();
}

} // namespace Geometry
} // namespace Vernon
