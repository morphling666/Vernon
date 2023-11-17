#include "cone.h"
#include "macro.h"
namespace Vernon {
namespace Geometry {

Cone::Cone(Utils::TransformTreeSystem<Primitive> *sys)
    : PolygonMesh(sys), length(2.0), radius(1.0), latitude_level(1), longitude_level(8) {
    constructMesh(Eigen::Vector3f::Zero());
}

Cone::Cone(float length, float radius, const Eigen::Vector3f &origin)
    : PolygonMesh(), length(length), radius(radius), latitude_level(1), longitude_level(8) {
    constructMesh(origin);
}
// mesh appearance
//
//         /_|_\        lati 2
//       /__|___\       lati 1
//     /____|____\      lati 0
// long0  long1  long2
//        origin
//
void Cone::constructMesh(const Eigen::Vector3f &origin) {
    int v_index = 0;
    int f_index = 0;
    for (int i = 0; i < latitude_level; ++i) {
        float y = origin.y() + i * length / latitude_level;
        float r = radius * static_cast<float>(latitude_level - i) / latitude_level;
        // level circle
        for (int j = 0; j < longitude_level; ++j) {
            float x = r * std::cos(j * 2 * M_PI / longitude_level);
            float z = -r * std::sin(j * 2 * M_PI / longitude_level);
            addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y, origin.z() + z));
        }
    }
    float y_top = origin.y() + length;
    // top vertex
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top, origin.z()));
    // bottom vertex
    addVertex(v_index++, origin);
    // bottom circle
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<int> ids{latitude_level * longitude_level + 1, (i + 1) % longitude_level, i};
        addFace(f_index++, ids);
    }
    for (int i = 0; i < latitude_level; ++i) {
        if (i == latitude_level - 1) {
            // top triangle
            for (int j = 0; j < longitude_level; ++j) {
                std::vector<int> ids{latitude_level * longitude_level, j + longitude_level * i,
                                     (j + 1) % longitude_level + longitude_level * i};
                addFace(f_index++, ids);
            }
        } else {
            // middle quad
            for (int j = 0; j < longitude_level; ++j) {
                int up_left_index = j + longitude_level * (i + 1);
                int up_right_index = (j + 1) % longitude_level + longitude_level * (i + 1);
                int down_left_index = j + longitude_level * i;
                int down_right_index = (j + 1) % longitude_level + longitude_level * i;
                std::vector<int> ids{up_left_index, down_left_index, down_right_index, up_right_index};
                addFace(f_index++, ids);
            }
        }
    }
    meshFinalized();
}

} // namespace Geometry

} // namespace Vernon
