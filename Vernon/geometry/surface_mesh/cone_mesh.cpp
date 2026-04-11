#include "cone_mesh.h"

namespace vernon::geometry {

ConeMeshCreator::ConeMeshCreator(float radius, float height, const Eigen::Vector3f &origin)
    : radius_(radius), height_(height), origin_(origin) {}

// mesh appearance
//
//         /_|_\        lati 2
//       /__|___\       lati 1
//     /____|____\      lati 0
// long0  long1  long2
//        origin
//
void ConeMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    int v_index = 0;
    int f_index = 0;
    for (int i = 0; i < latitude_level_; ++i) {
        float y = origin_.y() + i * height_ / latitude_level_;
        float r = radius_ * static_cast<float>(latitude_level_ - i) / latitude_level_;
        // level circle
        for (int j = 0; j < longitude_level_; ++j) {
            float x = r * std::cos(j * 2 * M_PI / longitude_level_);
            float z = -r * std::sin(j * 2 * M_PI / longitude_level_);
            desc->addVertex(v_index++, Eigen::Vector3f(origin_.x() + x, y, origin_.z() + z));
        }
    }
    float y_top = origin_.y() + height_;
    // top vertex
    desc->addVertex(v_index++, Eigen::Vector3f(origin_.x(), y_top, origin_.z()));
    // bottom vertex
    desc->addVertex(v_index++, origin_);
    // bottom circle
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{latitude_level_ * longitude_level_ + 1, (i + 1) % longitude_level_, i};
        desc->addFace(f_index++, ids);
    }
    for (int i = 0; i < latitude_level_; ++i) {
        if (i == latitude_level_ - 1) {
            // top triangle
            for (int j = 0; j < longitude_level_; ++j) {
                std::vector<int> ids{latitude_level_ * longitude_level_, j + longitude_level_ * i,
                                     (j + 1) % longitude_level_ + longitude_level_ * i};
                desc->addFace(f_index++, ids);
            }
        } else {
            // middle quad
            for (int j = 0; j < longitude_level_; ++j) {
                int up_left_index = j + longitude_level_ * (i + 1);
                int up_right_index = (j + 1) % longitude_level_ + longitude_level_ * (i + 1);
                int down_left_index = j + longitude_level_ * i;
                int down_right_index = (j + 1) % longitude_level_ + longitude_level_ * i;
                std::vector<int> ids{up_left_index, down_left_index, down_right_index, up_right_index};
                desc->addFace(f_index++, ids);
            }
        }
    }
}

} // namespace vernon::geometry