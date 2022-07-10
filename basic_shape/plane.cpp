#include "plane.h"
using namespace std;
using namespace Eigen;

Plane::Plane() {
    M = N = 10;
    trait = PLANE;
    constructPlane();
}

Plane::Plane(size_t m, size_t n, std::vector<std::vector<float>> &heights) {
    mesh = new Mesh();
    int vertex_index = 0;
    int face_index = 0;
    M = m;
    N = n;
    trait = PLANE;
    // M - z, N - x
    float m_stride = 100.0f / M;
    float n_stride = 100.0f / N;

    for (size_t i = 0; i <= M; ++i) {
        for (size_t j = 0; j <= N; ++j) {
            Vector3f point(-0.5 + j * n_stride, heights[i][j], -0.5 + i * m_stride);
            // cout<<"p="<<point<<endl;
            mesh->addVertex(vertex_index++, point);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < N; ++j) {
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
    mesh->meshFinalized();
}

void Plane::constructPlane() {
    mesh = new Mesh();
    int vertex_index = 0;
    int face_index = 0;
    // M - z, N - x
    float m_stride = 1.0f / M;
    float n_stride = 1.0f / N;
    for (size_t i = 0; i <= M; ++i) {
        for (size_t j = 0; j <= N; ++j) {
            Vector3f point(-0.5 + j * n_stride, 0.1f, -0.5 + i * m_stride);
            // cout<<"p="<<point<<endl;
            mesh->addVertex(vertex_index++, point);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < N; ++j) {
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
    M = m;
    N = n;
    constructPlane();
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
