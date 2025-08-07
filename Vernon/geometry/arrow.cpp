#include "arrow.h"
#include "macro.h"

namespace vernon {
namespace geometry {

Arrow::Arrow()
    : _cylinder_length(0.6), _cylinder_radius(0.01), _cone_length(0.2), _cone_radius(0.04), latitude_level(1),
      longitude_level(8) {
    constructMesh();
}

Arrow::Arrow(float cylinder_length, float cylinder_radius, float cone_length, float cone_radius)
    : _cylinder_length(cylinder_length), _cylinder_radius(cylinder_radius), _cone_length(cone_length),
      _cone_radius(cone_radius), latitude_level(1), longitude_level(8) {
    constructMesh();
}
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
void Arrow::constructMesh() {
    // top circle
    Eigen::Vector3f origin(0, 0, 0);
    int v_index = 0;
    int f_index = 0;
    // bottom circle, vertex: 0 ~ longitude_level - 1
    float y_bottom = origin.y();
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cylinder_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cylinder_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    float y_top = origin.y() + _cylinder_length;
    // cylinder top circle, vertex: longitude_level ~ 2 * longitude_level - 1
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cylinder_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cylinder_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // cone circle, vertex: 2 * longitude_level ~ 3 * longitude_level - 1
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cone_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cone_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // cone top, vertex: 3 * longitude_level
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top + _cone_length, origin.z()));
    // bottom circle center, vertex: 3 * longitude_level + 1
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom, origin.z()));
    // bottom circle face
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{3 * longitude_level + 1, (i + 1) % longitude_level, i};
        addFace(f_index++, ids);
    }
    // cyliner middle quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{i, (i + 1) % longitude_level, longitude_level + (i + 1) % longitude_level,
                             longitude_level + i};
        addFace(f_index++, ids);
    }
    // cyliner and cone connect quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{longitude_level + i, longitude_level + (i + 1) % longitude_level,
                             2 * longitude_level + (i + 1) % longitude_level, 2 * longitude_level + i};
        addFace(f_index++, ids);
    }
    // top triangle
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{2 * longitude_level + i, 2 * longitude_level + (i + 1) % longitude_level,
                             3 * longitude_level};
        addFace(f_index++, ids);
    }
    meshFinalized();
}

DoubleArrow::DoubleArrow()
    : _cylinder_length(0.8), _cylinder_radius(0.1), _cone_length(0.2), _cone_radius(0.2), latitude_level(1),
      longitude_level(8) {
    constructMesh();
}

DoubleArrow::DoubleArrow(float cylinder_length, float cylinder_radius, float cone_length, float cone_radius)
    : _cylinder_length(cylinder_length), _cylinder_radius(cylinder_radius), _cone_length(cone_length),
      _cone_radius(cone_radius), latitude_level(1), longitude_level(8) {
    constructMesh();
}

void DoubleArrow::constructMesh() {
    // top circle
    Eigen::Vector3f origin(0, 0, 0);
    int v_index = 0;
    int f_index = 0;
    // bottom circle, vertex: 0 ~ longitude_level - 1
    float y_bottom = origin.y() - _cylinder_length / 2;
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cylinder_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cylinder_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    float y_top = origin.y() + _cylinder_length / 2;
    // cylinder top circle, vertex: longitude_level ~ 2 * longitude_level - 1
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cylinder_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cylinder_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // bottom cone circle, vertex: 2 * longitude_level ~ 3 * longitude_level - 1
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cone_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cone_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    // top cone circle, vertex: 3 * longitude_level ~ 4 * longitude_level - 1
    for (int i = 0; i < longitude_level; ++i) {
        float x = _cone_radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -_cone_radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }
    // bottom cone, vertex: 4 * longitude_level
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom - _cone_length, origin.z()));
    // top cone, vertex: 4 * longitude_level + 1
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top + _cone_length, origin.z()));
    // bottom cyliner and cone connect quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{(i + 1) % longitude_level, i, 2 * longitude_level + i,
                             2 * longitude_level + (i + 1) % longitude_level};
        addFace(f_index++, ids);
    }
    // cyliner middle quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{i, (i + 1) % longitude_level, longitude_level + (i + 1) % longitude_level,
                             longitude_level + i};
        addFace(f_index++, ids);
    }
    // top cyliner and cone connect quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{longitude_level + i, longitude_level + (i + 1) % longitude_level,
                             3 * longitude_level + (i + 1) % longitude_level, 3 * longitude_level + i};
        addFace(f_index++, ids);
    }
    // bottom triangle
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{2 * longitude_level + (i + 1) % longitude_level, 2 * longitude_level + i,
                             4 * longitude_level};
        addFace(f_index++, ids);
    }
    // top triangle
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{3 * longitude_level + i, 3 * longitude_level + (i + 1) % longitude_level,
                             4 * longitude_level + 1};
        addFace(f_index++, ids);
    }
    meshFinalized();
}

} // namespace geometry
} // namespace vernon