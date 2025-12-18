#include "arrow_mesh.h"

namespace vernon::geometry {

ArrowMeshCreator::ArrowMeshCreator(float cylinder_length, float cylinder_radius, float cone_length, float cone_radius)
    : cylinder_length_(cylinder_length), cylinder_radius_(cylinder_radius), cone_length_(cone_length),
      cone_radius_(cone_radius) {}

// mesh appearance
//
//         /_|_\        lati 2
//       /__|___\       lati 1
//     /____|____\      lati 0
// long0  long1  long2
//        |_|_| lati 2
//        |_|_| lati 1
//        |_|_| lati 0
//        origin
void ArrowMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    // top circle
    Eigen::Vector3f origin(0, 0, 0);
    int v_index = 0;
    int f_index = 0;
    // bottom circle, vertex: 0 ~ longitude_level - 1
    float y_bottom = origin.y();
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cylinder_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cylinder_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    float y_top = origin.y() + cylinder_length_;
    // cylinder top circle, vertex: longitude_level ~ 2 * longitude_level - 1
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cylinder_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cylinder_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // cone circle, vertex: 2 * longitude_level ~ 3 * longitude_level - 1
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cone_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cone_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // cone top, vertex: 3 * longitude_level
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top + cone_length_, origin.z()));
    // bottom circle center, vertex: 3 * longitude_level + 1
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom, origin.z()));
    // bottom circle face
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{3 * longitude_level_ + 1, (i + 1) % longitude_level_, i};
        desc->addFace(f_index++, ids);
    }
    // cyliner middle quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{i, (i + 1) % longitude_level_, longitude_level_ + (i + 1) % longitude_level_,
                             longitude_level_ + i};
        desc->addFace(f_index++, ids);
    }
    // cyliner and cone connect quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{longitude_level_ + i, longitude_level_ + (i + 1) % longitude_level_,
                             2 * longitude_level_ + (i + 1) % longitude_level_, 2 * longitude_level_ + i};
        desc->addFace(f_index++, ids);
    }
    // top triangle
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{2 * longitude_level_ + i, 2 * longitude_level_ + (i + 1) % longitude_level_,
                             3 * longitude_level_};
        desc->addFace(f_index++, ids);
    }
}

DoubleArrowMeshCreator::DoubleArrowMeshCreator(float cylinder_length, float cylinder_radius, float cone_length,
                                               float cone_radius)
    : cylinder_length_(cylinder_length), cylinder_radius_(cylinder_radius), cone_length_(cone_length),
      cone_radius_(cone_radius) {}

void DoubleArrowMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    // top circle
    Eigen::Vector3f origin(0, 0, 0);
    int v_index = 0;
    int f_index = 0;
    // bottom circle, vertex: 0 ~ longitude_level - 1
    float y_bottom = origin.y() - cylinder_length_ / 2;
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cylinder_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cylinder_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    float y_top = origin.y() + cylinder_length_ / 2;
    // cylinder top circle, vertex: longitude_level ~ 2 * longitude_level - 1
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cylinder_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cylinder_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // bottom cone circle, vertex: 2 * longitude_level ~ 3 * longitude_level - 1
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cone_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cone_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    // top cone circle, vertex: 3 * longitude_level ~ 4 * longitude_level - 1
    for (int i = 0; i < longitude_level_; ++i) {
        float x = cone_radius_ * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -cone_radius_ * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // bottom cone, vertex: 4 * longitude_level
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom - cone_length_, origin.z()));
    // top cone, vertex: 4 * longitude_level + 1
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top + cone_length_, origin.z()));
    // bottom cyliner and cone connect quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{(i + 1) % longitude_level_, i, 2 * longitude_level_ + i,
                             2 * longitude_level_ + (i + 1) % longitude_level_};
        desc->addFace(f_index++, ids);
    }
    // cyliner middle quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{i, (i + 1) % longitude_level_, longitude_level_ + (i + 1) % longitude_level_,
                             longitude_level_ + i};
        desc->addFace(f_index++, ids);
    }
    // top cyliner and cone connect quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{longitude_level_ + i, longitude_level_ + (i + 1) % longitude_level_,
                             3 * longitude_level_ + (i + 1) % longitude_level_, 3 * longitude_level_ + i};
        desc->addFace(f_index++, ids);
    }
    // bottom triangle
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{2 * longitude_level_ + (i + 1) % longitude_level_, 2 * longitude_level_ + i,
                             4 * longitude_level_};
        desc->addFace(f_index++, ids);
    }
    // top triangle
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<int> ids{3 * longitude_level_ + i, 3 * longitude_level_ + (i + 1) % longitude_level_,
                             4 * longitude_level_ + 1};
        desc->addFace(f_index++, ids);
    }
}

} // namespace vernon::geometry