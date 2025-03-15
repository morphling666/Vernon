#include "plane_mesh.h"

namespace vernon {
namespace geometry {

PlaneMesh::PlaneMesh(float m, float n, int m_level, int n_level)
    : SurfaceMesh(), _plane{Eigen::Vector3f{0, 1, 0}, 0}, _m(m), _n(n), _m_level(m_level), _n_level(n_level) {

    buildMesh();
}

void PlaneMesh::buildMesh() {
    auto &origin = center();
    // M - z, N - x
    int vertex_index = 0;
    // M - z, N - x
    float m_stride = _m / _m_level;
    float n_stride = _n / _n_level;
    float x_min = origin.x() - _n / 2.0f;
    float z_min = origin.z() - _m / 2.0f;
    for (int i = 0; i <= _m_level; ++i) {
        for (int j = 0; j <= _n_level; ++j) {
            Eigen::Vector3f point(x_min + j * n_stride, origin.y(), z_min + i * m_stride);
            addVertex(vertex_index++, point);
        }
    }

    for (int i = 0; i < _m_level; ++i) {
        for (int j = 0; j < _n_level; ++j) {
            /// i-th row, j-th col, uv mapping
            /// (1, 0)+-----+ (1, 1)
            ///       |     |
            /// (0, 0)+-----+ (1, 0)
            std::vector<VertexId> ids{i * (_n_level + 1) + j, (i + 1) * (_n_level + 1) + j,
                                      (i + 1) * (_n_level + 1) + j + 1, i * (_n_level + 1) + j + 1};
            std::unordered_map<VertexId, VertexAttr> attrs;
            VertexAttrTag uv2{VertexAttrTag::UV2};
            attrs[ids[0]].setAttr(uv2, Eigen::Vector2f{j * n_stride / _n, 1.0 - (i * m_stride / _m)});
            attrs[ids[1]].setAttr(uv2, Eigen::Vector2f{j * n_stride / _n, 1.0 - ((i + 1) * m_stride / _m)});
            attrs[ids[2]].setAttr(uv2, Eigen::Vector2f{(j + 1) * n_stride / _n, 1.0 - ((i + 1) * m_stride / _m)});
            attrs[ids[3]].setAttr(uv2, Eigen::Vector2f{(j + 1) * n_stride / _n, 1.0 - (i * m_stride / _m)});

            addFace(ids, attrs);
        }
    }

    // use flatten normal
    inferNormalFromPosition();
}

} // namespace geometry
} // namespace vernon