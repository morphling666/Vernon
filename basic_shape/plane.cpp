#include "plane.h"
using namespace std;
using namespace Eigen;

Plane::Plane() {
    mesh = new Mesh();
    int vertex_index = 0;
    int face_index = 0;
    float stride = 0.1f;
    int N = static_cast<int>(1.0f / stride) + 1;
    int M = N;
    for (float z = -0.5; z < 0.51; z += stride) {
        for (float x = -0.5; x < 0.51; x += stride) {
            Vector3f point(x, 0.1f, z);
            mesh->addVertex(vertex_index++, point);
        }
    }
    // cout<<"vertex idx="<<vertex_index<<endl;
    for (int i = 0; i < M - 1; ++i) {
        for (int j = 0; j < N - 1; ++j) {
            vector<int> vert_idx(3, 0);
            vert_idx[0] = i * N + j;
            vert_idx[1] = (i + 1) * N + j;
            vert_idx[2] = i * N + j + 1;
            mesh->addFace(face_index++, vert_idx);
            vert_idx[0] = i * N + j + 1;
            vert_idx[1] = (i + 1) * N + j;
            vert_idx[2] = (i + 1) * N + j + 1;
            mesh->addFace(face_index++, vert_idx);
        }
    }
    // cout<<"face idx="<<face_index<<endl;
    mesh->ComputeVertexNormal();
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
