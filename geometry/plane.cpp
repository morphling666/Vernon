#include "plane.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Plane::Plane() : M_level(2), N_level(2), M(1.0), N(1.0) {
    trait = TRIANGLE_MESH;
    height_map.resize(M_level + 1, vector<float>(N_level + 1, 0.0f));
    constructPlane();
}

Plane::Plane(const std::string &filename, int m_level, int n_level) : M_level(m_level), N_level(n_level) {
    cv::Mat img = imread(filename, cv::IMREAD_COLOR);
    float aspect = (float)img.cols / img.rows;
    M = 1.0;
    N = aspect;
    trait = TRIANGLE_MESH;
    height_map.resize(M_level + 1, vector<float>(N_level + 1, 0.0f));
    constructPlane();
    std::shared_ptr<BlinnPhongMaterial> material = std::make_shared<BlinnPhongMaterial>();
    material->setDiffuseMap(filename);
    applyMaterial(material);
    /*for (auto it = material_group.begin(); it != material_group.end(); ++it) {
        it->second.material->diffuseTexture.createTexture(filename, GL_RGB, GL_UNSIGNED_BYTE);
    }*/
}

Plane::Plane(float m, float n, int m_level, int n_level, const vector<vector<float>> &heights)
    : M_level(m_level), N_level(n_level), M(m), N(n), height_map(heights) {
    constructPlane();
}

Plane::Plane(float m, float n, int m_level, int n_level) : M_level(m_level), N_level(n_level), M(m), N(n) {
    trait = TRIANGLE_MESH;
    height_map.resize(M_level + 1, vector<float>(N_level + 1, 0.0f));
    constructPlane();
}

void Plane::constructPlane() {
    // M - z, N - x
    int vertex_index = 0;
    int face_index = 0;
    // M - z, N - x
    float m_stride = M / M_level;
    float n_stride = N / N_level;
    float x_min = -N / 2.0f;
    float z_min = -M / 2.0f;
    for (int i = 0; i <= M_level; ++i) {
        for (int j = 0; j <= N_level; ++j) {
            Vector3f point(x_min + j * n_stride, height_map[i][j], z_min + i * m_stride);
            // cout<<"p="<<point<<endl;
            addVertex(vertex_index++, point);
            vertex_map[vertex_index - 1]->tex.x() = j * n_stride / N;
            vertex_map[vertex_index - 1]->tex.y() = 1.0 - (i * m_stride / M);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (int i = 0; i < M_level; ++i) {
        for (int j = 0; j < N_level; ++j) {
            vector<int> vert_idx(3, 0);
            vert_idx[0] = i * (N_level + 1) + j;
            vert_idx[1] = (i + 1) * (N_level + 1) + j;
            vert_idx[2] = i * (N_level + 1) + j + 1;
            addFace(face_index++, vert_idx);
            vert_idx[0] = i * (N_level + 1) + j + 1;
            vert_idx[1] = (i + 1) * (N_level + 1) + j;
            vert_idx[2] = (i + 1) * (N_level + 1) + j + 1;
            addFace(face_index++, vert_idx);
        }
    }
    meshFinalized();
}

void Plane::resize(float m, float n) {
    reset();
    M = m;
    N = n;
    constructPlane();
}

} // namespace Vernon
