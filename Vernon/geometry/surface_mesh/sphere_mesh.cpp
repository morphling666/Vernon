#include "sphere_mesh.h"
#include "macro.h"

namespace vernon {
namespace geometry {

SphereMeshCreator::SphereMeshCreator(float radius, Eigen::Vector3f center)
    : sphere_(radius, std::move(center)), latitude_level_(24), longitude_level_(12) {}

void SphereMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    float latitude_stride = 2 * M_PI / latitude_level_;
    float longitude_stride = M_PI / longitude_level_;
    int index = 0;
    auto radius = sphere_.radius();
    auto &center = sphere_.center();
    desc->addVertex(index++, Eigen::Vector3f(0, radius, 0) + center);
    for (int i = 1; i < longitude_level_; ++i) {
        for (int j = 0; j < latitude_level_; ++j) {
            float phi = j * latitude_stride;
            float theta = i * longitude_stride;
            float x = radius * std::sin(theta) * std::sin(phi);
            float y = radius * std::cos(theta);
            float z = radius * std::sin(theta) * std::cos(phi);
            desc->addVertex(index++, Eigen::Vector3f(x, y, z) + center);
        }
    }
    desc->addVertex(index++, Eigen::Vector3f(0, -radius, 0) + center);

    int face_id = 0;
    // top triangles
    int prev_start = -1;
    int start = 1;
    for (int i = 0; i < latitude_level_; ++i) {
        desc->addFace({0, start + i, start + ((i + 1) % latitude_level_)});
    }
    // middle quads
    for (int i = 1; i < longitude_level_ - 1; ++i) {
        prev_start = (i - 1) * latitude_level_ + 1;
        start = i * latitude_level_ + 1;
        for (int j = 0; j < latitude_level_; ++j) {
            desc->addFace({prev_start + j, start + j, start + ((j + 1) % latitude_level_),
                           prev_start + ((j + 1) % latitude_level_)});
        }
    }
    // bottom triangles
    prev_start = (longitude_level_ - 2) * latitude_level_ + 1;
    start = (longitude_level_ - 1) * latitude_level_ + 1;
    for (int i = 0; i < latitude_level_; ++i) {
        desc->addFace({prev_start + i, start, prev_start + ((i + 1) % latitude_level_)});
    }
}

} // namespace geometry
} // namespace vernon