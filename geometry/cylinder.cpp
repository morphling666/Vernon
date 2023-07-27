#include "cylinder.h"

namespace Vernon {
namespace Geometry {

Cylinder::Cylinder(Primitive *parent_) : PolygonMesh(parent_), length(1.0), radius(1.0), smooth_level(8) {
    constructMesh(Eigen::Vector3f::Zero());
}

Cylinder::Cylinder(float length, float radius, const Eigen::Vector3f &origin, Primitive *parent_)
    : PolygonMesh(parent_), length(length), radius(radius), smooth_level(8) {
    constructMesh(origin);
}

void Cylinder::constructMesh(const Eigen::Vector3f &origin) {
    // top circle
    int v_index = 0;
    int f_index = 0;
    float y_top = origin.y() + length / 2.0;
    for (int i = 0; i < smooth_level; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / smooth_level);
        float z = -radius * std::sin(i * 2 * M_PI / smooth_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }

    // bottom circle
    float y_bottom = origin.y() - length / 2.0;
    for (int i = 0; i < smooth_level; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / smooth_level);
        float z = -radius * std::sin(i * 2 * M_PI / smooth_level);
        addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top, origin.z()));
    addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom, origin.z()));
    for (int i = 0; i < smooth_level; ++i) {
        std::vector<int> ids{2 * smooth_level, i, (i + 1) % smooth_level};
        addFace(f_index++, ids);
    }
    for (int i = 0; i < smooth_level; ++i) {
        std::vector<int> ids{2 * smooth_level + 1, smooth_level + (i + 1) % smooth_level, smooth_level + i};
        addFace(f_index++, ids);
    }
    // middle quad
    for (int i = 0; i < smooth_level; ++i) {
        std::vector<int> ids{(i + 1) % smooth_level, i, smooth_level + i, smooth_level + (i + 1) % smooth_level};
        addFace(f_index++, ids);
    }
    meshFinalized();
}

} // namespace Geometry
} // namespace Vernon
