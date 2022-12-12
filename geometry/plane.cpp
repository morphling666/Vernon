#include "plane.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Plane::Plane(): texture("./texture/ocean.jpg", COLOR_TEXTURE)  {
//    M = N = 10;
//    int m_res = 2;
//    int n_res = 2;
    M = N = 600;
    int m_res = 60;
    int n_res = 60;
    trait = TRIANGLE_MESH;
    height_map.resize(m_res + 1, vector<float>(n_res + 1, 0.0f));
    constructPlane(m_res, n_res);
    setExternalTexture(texture);

}

Plane::Plane(size_t m, size_t n, size_t m_res, size_t n_res,
             const vector<vector<float>> &heights) {
    M = m;
    N = n;
    trait = TRIANGLE_MESH;
    height_map = heights;
    constructPlane(m_res, n_res);
}

Plane::Plane(size_t m, size_t n, size_t m_res, size_t n_res) {
    M = m;
    N = n;
    trait = TRIANGLE_MESH;
    height_map.resize(m_res + 1, vector<float>(n_res + 1, 0.0f));
    constructPlane(m_res, n_res);
}

void Plane::constructPlane(size_t m_res, size_t n_res) {
    // M - z, N - x
    int vertex_index = 0;
    int face_index = 0;
    // M - z, N - x
    float m_stride = M / m_res;
    float n_stride = N / n_res;
    float x_min = -static_cast<float>(M) / 2.0f;
    float z_min = -static_cast<float>(N) / 2.0f;
    for (size_t i = 0; i <= m_res; ++i) {
        for (size_t j = 0; j <= n_res; ++j) {
            Vector3f point(x_min + j * n_stride, height_map[i][j],
                           z_min + i * m_stride);
            // cout<<"p="<<point<<endl;
            addVertex(vertex_index++, point);
            vertex_map[vertex_index - 1]->tex.x() = j * n_stride / M;
            vertex_map[vertex_index - 1]->tex.y() = 1.0 - (i * m_stride / N);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (size_t i = 0; i < m_res; ++i) {
        for (size_t j = 0; j < n_res; ++j) {
            vector<int> vert_idx(3, 0);
            vert_idx[0] = i * (n_res + 1) + j;
            vert_idx[1] = (i + 1) * (n_res + 1) + j;
            vert_idx[2] = i * (n_res + 1) + j + 1;
            addFace(face_index++, vert_idx);
            vert_idx[0] = i * (n_res + 1) + j + 1;
            vert_idx[1] = (i + 1) * (n_res + 1) + j;
            vert_idx[2] = (i + 1) * (n_res + 1) + j + 1;
            addFace(face_index++, vert_idx);
        }
    }
    meshFinalized();

}

void Plane::resize(size_t m, size_t n) {
    reset();
    height_map.resize(m + 1, vector<float>(n + 1, 0.0f));
    constructPlane(m, n);
}

}
