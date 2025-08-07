#include "cylinder_mesh.h"
#include "macro.h"

namespace vernon {
namespace geometry {

CylinderMeshCreator::CylinderMeshCreator(float length, float radius) : cylinder_(length, radius), longitude_level_(8) {}

void CylinderMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    auto length = cylinder_.length();
    auto radius = cylinder_.radius();
    auto origin = cylinder_.center();
    // top circle
    int v_index = 0;
    int f_index = 0;
    float y_top = origin.y() + length / 2.0;
    for (int i = 0; i < longitude_level_; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -radius * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_top, origin.z() + z));
    }

    // bottom circle
    float y_bottom = origin.y() - length / 2.0;
    for (int i = 0; i < longitude_level_; ++i) {
        float x = radius * std::cos(i * 2 * M_PI / longitude_level_);
        float z = -radius * std::sin(i * 2 * M_PI / longitude_level_);
        desc->addVertex(v_index++, Eigen::Vector3f(origin.x() + x, y_bottom, origin.z() + z));
    }
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_top, origin.z()));
    desc->addVertex(v_index++, Eigen::Vector3f(origin.x(), y_bottom, origin.z()));
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<VertexId> ids{2 * longitude_level_, i, (i + 1) % longitude_level_};
        desc->addFace(ids);
    }
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<VertexId> ids{2 * longitude_level_ + 1, longitude_level_ + (i + 1) % longitude_level_,
                                  longitude_level_ + i};
        desc->addFace(ids);
    }
    // middle quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<VertexId> ids{(i + 1) % longitude_level_, i, longitude_level_ + i,
                                  longitude_level_ + (i + 1) % longitude_level_};
        desc->addFace(ids);
    }
}

} // namespace geometry
} // namespace vernon