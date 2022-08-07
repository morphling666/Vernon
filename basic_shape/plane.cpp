#include "plane.h"
using namespace std;
using namespace Eigen;

Plane::Plane() {
    M = N = 10;
    int m_res = 2;
    int n_res = 2;
    trait = PLANE;
    height_map.resize(m_res + 1, vector<float>(n_res + 1, 0.0f));
    constructPlane(m_res, n_res);
}

Plane::Plane(size_t m, size_t n, size_t m_res, size_t n_res,
             const vector<vector<float>> &heights) {
    M = m;
    N = n;
    trait = PLANE;
    height_map = heights;
    constructPlane(m_res, n_res);
}

Plane::Plane(size_t m, size_t n, size_t m_res, size_t n_res) {
    M = m;
    N = n;
    trait = PLANE;
    height_map.resize(m_res + 1, vector<float>(n_res + 1, 0.0f));
    constructPlane(m_res, n_res);
}

void Plane::constructPlane(size_t m_res, size_t n_res) {
    mesh = new Mesh();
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
            mesh->addVertex(vertex_index++, point);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (size_t i = 0; i < m_res; ++i) {
        for (size_t j = 0; j < n_res; ++j) {
            vector<int> vert_idx(3, 0);
            vert_idx[0] = i * (N + 1) + j;
            vert_idx[1] = (i + 1) * (N + 1) + j;
            vert_idx[2] = i * (N + 1) + j + 1;
            mesh->addFace(face_index++, vert_idx);
            vert_idx[0] = i * (N + 1) + j + 1;
            vert_idx[1] = (i + 1) * (N + 1) + j;
            vert_idx[2] = (i + 1) * (N + 1) + j + 1;
            mesh->addFace(face_index++, vert_idx);
        }
    }
    // cout<<"face idx="<<face_index<<endl;
    // mesh->ComputeVertexNormal();
    mesh->meshFinalized();
}

void Plane::resize(size_t m, size_t n) {
    delete mesh;
    height_map.resize(m + 1, vector<float>(n + 1, 0.0f));
    constructPlane(m, n);
}

void Plane::render_vertex() { mesh->render_vertex(); }

void Plane::render_edge() { mesh->render_edge(); }

void Plane::render_face() { mesh->render_face(); }

void Plane::render(int renderMode) { mesh->render(renderMode); }

void Plane::get_uv() { mesh->getUVMap(CotangentWeight); }

void Plane::smooth(int level, bool is_global) {
    mesh->smooth(level, is_global);
}

void Plane::genLOD(int level) { mesh->genLOD(level); }

void Plane::addScene(Scene *scene) { mesh->addScene(scene); }
