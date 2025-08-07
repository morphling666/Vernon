#include "capsule_mesh.h"
#include "macro.h"

namespace vernon {
namespace geometry {

CapsuleMeshCreator::CapsuleMeshCreator(float length, float radius)
    : capsule_(length, radius), latitude_level_(4), longitude_level_(16) {}

CapsuleMeshCreator::CapsuleMeshCreator(Eigen::Vector3f start, Eigen::Vector3f end, float radius)
    : capsule_(std::move(start), std::move(end), radius), latitude_level_(4), longitude_level_(16) {}

void CapsuleMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    auto length = capsule_.middleLine().length();
    auto radius = capsule_.radius();
    auto origin = capsule_.center();
    Eigen::Matrix3f orient(Eigen::Matrix3f::Zero());
    Eigen::Vector3f dir = capsule_.direction().normalized();
    auto orth_axis = getOrthogonalVectors(dir);
    orient.col(0) = orth_axis[0];
    orient.col(1) = orth_axis[1];
    orient.col(2) = dir;
    Eigen::Matrix4f transform(Eigen::Matrix4f::Identity());
    transform.block<3, 3>(0, 0) = orient;
    transform.block<3, 1>(0, 3) = origin;

    float latitude_stride = M_PI / (2 * latitude_level_);
    float longitude_stride = 2 * M_PI / longitude_level_;
    int v_index = 0;
    int f_index = 0;

    // top half sphere
    float z_top = length / 2.0;
    for (int i = 0; i < latitude_level_; ++i) {
        for (int j = 0; j < longitude_level_; ++j) {
            float phi = j * longitude_stride;
            float theta = M_PI / 2 - i * latitude_stride;
            float x = radius * std::sin(theta) * std::cos(phi);
            float y = radius * std::sin(theta) * std::sin(phi);
            float z = radius * std::cos(theta);
            desc->addVertex(v_index++, (transform * Eigen::Vector4f(x, y, z + z_top, 1)).head<3>());
        }
    }

    // bottom half sphere
    float z_bottom = -length / 2.0;
    for (int i = 0; i < latitude_level_; ++i) {
        for (int j = 0; j < longitude_level_; ++j) {
            float phi = j * longitude_stride;
            float theta = M_PI / 2 - i * latitude_stride;
            float x = radius * std::sin(theta) * std::cos(phi);
            float y = radius * std::sin(theta) * std::sin(phi);
            float z = radius * std::cos(theta);
            desc->addVertex(v_index++, (transform * Eigen::Vector4f(x, y, -z + z_bottom, 1)).head<3>());
        }
    }
    // top polar vertex, 2 * longitude_level * latitude_level
    desc->addVertex(v_index++, (transform * Eigen::Vector4f(0, 0, z_top + radius, 1)).head<3>());
    // bottom polar vertex, 2 * longitude_level * latitude_level + 1
    desc->addVertex(v_index++, (transform * Eigen::Vector4f(0, 0, z_bottom - radius, 1)).head<3>());

    // top half sphere triangles
    for (int i = 0; i < longitude_level_; ++i) {
        int start = longitude_level_ * (latitude_level_ - 1);
        int a = start + i;
        int b = start + (i + 1) % longitude_level_;
        std::vector<VertexId> ids{2 * longitude_level_ * latitude_level_, a, b};
        desc->addFace(ids);
    }
    // top half sphere quads
    for (int i = 0; i < latitude_level_ - 1; ++i) {
        for (int j = 0; j < longitude_level_; ++j) {
            std::vector<VertexId> ids{i * longitude_level_ + j, i * longitude_level_ + ((j + 1) % longitude_level_),
                                      (i + 1) * longitude_level_ + ((j + 1) % longitude_level_),
                                      (i + 1) * longitude_level_ + j};
            desc->addFace(ids);
        }
    }
    // middle quad
    for (int i = 0; i < longitude_level_; ++i) {
        std::vector<VertexId> ids{(i + 1) % longitude_level_, i, latitude_level_ * longitude_level_ + i,
                                  latitude_level_ * longitude_level_ + (i + 1) % longitude_level_};
        desc->addFace(ids);
    }
    // bottom half sphere quads
    for (int i = 0; i < latitude_level_ - 1; ++i) {
        for (int j = 0; j < longitude_level_; ++j) {
            std::vector<VertexId> ids{(i + latitude_level_) * longitude_level_ + j,
                                      (i + latitude_level_ + 1) * longitude_level_ + j,
                                      (i + latitude_level_ + 1) * longitude_level_ + ((j + 1) % longitude_level_),
                                      (i + latitude_level_) * longitude_level_ + ((j + 1) % longitude_level_)};
            desc->addFace(ids);
        }
    }
    // bottom half sphere triangles
    for (int i = 0; i < longitude_level_; ++i) {
        int start = longitude_level_ * (2 * latitude_level_ - 1);
        int a = start + i;
        int b = start + ((i + 1) % longitude_level_);
        std::vector<VertexId> ids{(2 * longitude_level_ * latitude_level_) + 1, b, a};
        desc->addFace(ids);
    }
}

} // namespace geometry
} // namespace vernon