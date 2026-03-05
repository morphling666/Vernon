#include "torus_mesh.h"

namespace vernon::geometry {

TorusMeshCreator::TorusMeshCreator(float inner_radius, float outer_radius, Eigen::Vector3f center)
    : inner_radius_(inner_radius), outer_radius_(outer_radius), center_(std::move(center)), latitude_level_{8},
      longitude_level_{64} {}

void TorusMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    float R = (outer_radius_ + inner_radius_) * 0.5f;
    float r = (outer_radius_ - inner_radius_) * 0.5f;

    float u_stride = 2.0f * M_PI / longitude_level_;
    float v_stride = 2.0f * M_PI / latitude_level_;

    int index = 0;

    // vertices
    for (int i = 0; i < longitude_level_; ++i) {
        float u = i * u_stride;

        for (int j = 0; j < latitude_level_; ++j) {
            float v = j * v_stride;

            float x = (R + r * std::cos(v)) * std::cos(u);
            float y = r * std::sin(v);
            float z = (R + r * std::cos(v)) * std::sin(u);

            desc->addVertex(index++, Eigen::Vector3f(x, y, z) + center_);
        }
    }

    // faces (quads)
    for (int i = 0; i < longitude_level_; ++i) {
        int next_i = (i + 1) % longitude_level_;

        for (int j = 0; j < latitude_level_; ++j) {
            int next_j = (j + 1) % latitude_level_;

            int v00 = i * latitude_level_ + j;
            int v10 = next_i * latitude_level_ + j;
            int v11 = next_i * latitude_level_ + next_j;
            int v01 = i * latitude_level_ + next_j;

            desc->addFace({v00, v10, v11, v01});
        }
    }
}

} // namespace vernon::geometry