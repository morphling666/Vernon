#include "plane_mesh.h"

namespace vernon {
namespace geometry {

PlaneMeshCreator::PlaneMeshCreator(float m, float n, int m_level, int n_level)
    : plane_{Eigen::Vector3f{0, 1, 0}, 0}, m_(m), n_(n), m_level_(m_level), n_level_(n_level) {}

void PlaneMeshCreator::buildMeshDesc(SurfaceMeshDescriptor *desc) {
    // auto &origin = center();
    Eigen::Vector3f origin(0, 0, 0);
    // M - z, N - x
    int vertex_index = 0;
    // M - z, N - x
    float m_stride = m_ / m_level_;
    float n_stride = n_ / n_level_;
    float x_min = origin.x() - n_ / 2.0f;
    float z_min = origin.z() - m_ / 2.0f;
    for (int i = 0; i <= m_level_; ++i) {
        for (int j = 0; j <= n_level_; ++j) {
            Eigen::Vector3f point(x_min + j * n_stride, origin.y(), z_min + i * m_stride);
            desc->addVertex(vertex_index++, point);
        }
    }

    for (int i = 0; i < m_level_; ++i) {
        for (int j = 0; j < n_level_; ++j) {
            /// i-th row, j-th col, uv mapping
            /// (1, 0)+-----+ (1, 1)
            ///       |     |
            /// (0, 0)+-----+ (1, 0)
            std::vector<VertexId> ids{i * (n_level_ + 1) + j, (i + 1) * (n_level_ + 1) + j,
                                      (i + 1) * (n_level_ + 1) + j + 1, i * (n_level_ + 1) + j + 1};
            std::unordered_map<VertexId, VertexAttr> attrs;
            VertexAttrTag uv2{VertexAttrTag::UV2};
            attrs[ids[0]].setAttr<f32>(uv2, Eigen::Vector2f{j * n_stride / n_, 1.0 - (i * m_stride / m_)});
            attrs[ids[1]].setAttr<f32>(uv2, Eigen::Vector2f{j * n_stride / n_, 1.0 - ((i + 1) * m_stride / m_)});
            attrs[ids[2]].setAttr<f32>(uv2, Eigen::Vector2f{(j + 1) * n_stride / n_, 1.0 - ((i + 1) * m_stride / m_)});
            attrs[ids[3]].setAttr<f32>(uv2, Eigen::Vector2f{(j + 1) * n_stride / n_, 1.0 - (i * m_stride / m_)});

            desc->addFace(ids, attrs);
        }
    }
}

} // namespace geometry
} // namespace vernon