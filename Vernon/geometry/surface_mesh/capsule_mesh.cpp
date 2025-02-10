#include "capsule_mesh.h"

namespace Vernon {
namespace Geometry {

CapsuleMesh::CapsuleMesh(float length, float radius)
    : _capsule(length, radius), latitude_level(4), longitude_level(16) {
    buildMesh();
}

CapsuleMesh::CapsuleMesh(Eigen::Vector3f start, Eigen::Vector3f end, float radius)
    : _capsule(std::move(start), std::move(end), radius), latitude_level(4), longitude_level(16) {
    buildMesh();
}

void CapsuleMesh::buildMesh() {
    auto length = _capsule.middleLine().length();
    auto radius = _capsule.radius();
    auto origin = _capsule.center();
    Eigen::Matrix3f orient(Eigen::Matrix3f::Zero());
    Eigen::Vector3f dir = _capsule.direction().normalized();
    auto orth_axis = getOrthogonalVectors(dir);
    orient.col(0) = orth_axis[0];
    orient.col(1) = orth_axis[1];
    orient.col(2) = dir;
    Eigen::Matrix4f transform(Eigen::Matrix4f::Identity());
    transform.block<3, 3>(0, 0) = orient;
    transform.block<3, 1>(0, 3) = origin;

    float latitude_stride = M_PI / (2 * latitude_level);
    float longitude_stride = 2 * M_PI / longitude_level;
    int v_index = 0;
    int f_index = 0;

    // top half sphere
    float z_top = length / 2.0;
    for (int i = 0; i < latitude_level; ++i) {
        for (int j = 0; j < longitude_level; ++j) {
            float phi = j * longitude_stride;
            float theta = M_PI / 2 - i * latitude_stride;
            float x = radius * std::sin(theta) * std::cos(phi);
            float y = radius * std::sin(theta) * std::sin(phi);
            float z = radius * std::cos(theta);
            addVertex(v_index++, (transform * Eigen::Vector4f(x, y, z + z_top, 1)).head<3>());
        }
    }

    // bottom half sphere
    float z_bottom = -length / 2.0;
    for (int i = 0; i < latitude_level; ++i) {
        for (int j = 0; j < longitude_level; ++j) {
            float phi = j * longitude_stride;
            float theta = M_PI / 2 - i * latitude_stride;
            float x = radius * std::sin(theta) * std::cos(phi);
            float y = radius * std::sin(theta) * std::sin(phi);
            float z = radius * std::cos(theta);
            addVertex(v_index++, (transform * Eigen::Vector4f(x, y, -z + z_bottom, 1)).head<3>());
        }
    }
    // top polar vertex, 2 * longitude_level * latitude_level
    addVertex(v_index++, (transform * Eigen::Vector4f(0, 0, z_top + radius, 1)).head<3>());
    // bottom polar vertex, 2 * longitude_level * latitude_level + 1
    addVertex(v_index++, (transform * Eigen::Vector4f(0, 0, z_bottom - radius, 1)).head<3>());

    // top half sphere triangles
    for (int i = 0; i < longitude_level; ++i) {
        int start = longitude_level * (latitude_level - 1);
        int a = start + i;
        int b = start + (i + 1) % longitude_level;
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{2 * longitude_level * latitude_level}, FaceVertexAttr{a},
                                        FaceVertexAttr{b}};
        addFace(ids);
    }
    // top half sphere quads
    for (int i = 0; i < latitude_level - 1; ++i) {
        for (int j = 0; j < longitude_level; ++j) {
            std::vector<FaceVertexAttr> ids{FaceVertexAttr{i * longitude_level + j},
                                            FaceVertexAttr{i * longitude_level + ((j + 1) % longitude_level)},
                                            FaceVertexAttr{(i + 1) * longitude_level + ((j + 1) % longitude_level)},
                                            FaceVertexAttr{(i + 1) * longitude_level + j}};
            addFace(ids);
        }
    }
    // middle quad
    for (int i = 0; i < longitude_level; ++i) {
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{(i + 1) % longitude_level}, FaceVertexAttr{i},
                                        FaceVertexAttr{latitude_level * longitude_level + i},
                                        FaceVertexAttr{latitude_level * longitude_level + (i + 1) % longitude_level}};
        addFace(ids);
    }
    // bottom half sphere quads
    for (int i = 0; i < latitude_level - 1; ++i) {
        for (int j = 0; j < longitude_level; ++j) {
            std::vector<FaceVertexAttr> ids{
                FaceVertexAttr{(i + latitude_level) * longitude_level + j},
                FaceVertexAttr{(i + latitude_level + 1) * longitude_level + j},
                FaceVertexAttr{(i + latitude_level + 1) * longitude_level + ((j + 1) % longitude_level)},
                FaceVertexAttr{(i + latitude_level) * longitude_level + ((j + 1) % longitude_level)}};
            addFace(ids);
        }
    }
    // bottom half sphere triangles
    for (int i = 0; i < longitude_level; ++i) {
        int start = longitude_level * (2 * latitude_level - 1);
        int a = start + i;
        int b = start + (i + 1) % longitude_level;
        std::vector<FaceVertexAttr> ids{FaceVertexAttr{2 * longitude_level * latitude_level + 1}, FaceVertexAttr{b},
                                        FaceVertexAttr{a}};
        addFace(ids);
    }
    inferNormalFromPosition();
}

} // namespace Geometry
} // namespace Vernon