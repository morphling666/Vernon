#include "capsule_mesh.h"

namespace Vernon {
namespace Geometry {

CapsuleMesh::CapsuleMesh(float radius, float length) : _capsule(radius, length), latitude_level(8), longitude_level(8) {
    buildMesh();
}

void CapsuleMesh::buildMesh() {
    auto length = _capsule.middleLine().length();
    auto radius = _capsule.radius();
    auto origin = _capsule.center();
    // top circle
    int v_index = 0;
    int f_index = 0;
    float y_top = origin.y() + length / 2.0;
    for (int i = 0; i < longitude_level; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }

    // bottom circle
    float y_bottom = origin.y() - length / 2.0;
    for (int i = 0; i < longitude_level; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / longitude_level);
        float z = -radius * std::sin(i * 2 * M_PI / longitude_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top, origin.z()));
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom, origin.z()));
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{2 * longitude_level}, FaceVertexAttr{i},
                                        FaceVertexAttr{(i + 1) % longitude_level}};
        addFace(ids);
    }
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{2 * longitude_level + 1},
                                        FaceVertexAttr{longitude_level + (i + 1) % longitude_level},
                                        FaceVertexAttr{longitude_level + i}};
        addFace(ids);
    }
    // middle quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{(i + 1) % longitude_level}, FaceVertexAttr{i},
                                        FaceVertexAttr{longitude_level + i},
                                        FaceVertexAttr{longitude_level + (i + 1) % longitude_level}};
        addFace(ids);
    }

    inferNormalFromPosition(true);
}

} // namespace Geometry
} // namespace Vernon