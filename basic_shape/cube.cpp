#include "cube.h"
#include <iostream>
using namespace std;

Cube::Cube() {
    mesh = new Mesh();
    trait = CUBE;
    for (int i = 0; i < 8; ++i)
        mesh->addVertex(i, cube_vertex[i]);
    // quadMesh();
    triangleMesh();
}

void Cube::quadMesh() {
    int face_idx = 0;
    vector<int> vert_idx(4, 0);
    // bottom
    vert_idx[0] = 3;
    vert_idx[1] = 2;
    vert_idx[2] = 1;
    vert_idx[3] = 0;
    mesh->addFace(face_idx++, vert_idx);
    // top
    vert_idx[0] = 4;
    vert_idx[1] = 5;
    vert_idx[2] = 6;
    vert_idx[3] = 7;
    mesh->addFace(face_idx++, vert_idx);
    // left
    vert_idx[0] = 4;
    vert_idx[1] = 0;
    vert_idx[2] = 1;
    vert_idx[3] = 5;
    mesh->addFace(face_idx++, vert_idx);
    // right
    vert_idx[0] = 3;
    vert_idx[1] = 7;
    vert_idx[2] = 6;
    vert_idx[3] = 2;
    mesh->addFace(face_idx++, vert_idx);
    // front
    vert_idx[0] = 6;
    vert_idx[1] = 5;
    vert_idx[2] = 1;
    vert_idx[3] = 2;
    mesh->addFace(face_idx++, vert_idx);
    // back
    vert_idx[0] = 0;
    vert_idx[1] = 4;
    vert_idx[2] = 7;
    vert_idx[3] = 3;
    mesh->addFace(face_idx++, vert_idx);
    mesh->meshFinalized();
}

void Cube::triangleMesh() {
    int face_idx = 0;
    vector<int> vert_idx(3, 0);
    vert_idx[0] = 2;
    vert_idx[1] = 1;
    vert_idx[2] = 0;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 0;
    vert_idx[2] = 3;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 4;
    vert_idx[1] = 5;
    vert_idx[2] = 6;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 7;
    vert_idx[1] = 4;
    vert_idx[2] = 6;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 5;
    vert_idx[1] = 1;
    vert_idx[2] = 2;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 6;
    vert_idx[1] = 5;
    vert_idx[2] = 2;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 3;
    vert_idx[1] = 0;
    vert_idx[2] = 4;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 3;
    vert_idx[1] = 4;
    vert_idx[2] = 7;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 4;
    vert_idx[1] = 0;
    vert_idx[2] = 1;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 5;
    vert_idx[1] = 4;
    vert_idx[2] = 1;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 3;
    vert_idx[2] = 7;
    mesh->addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 7;
    vert_idx[2] = 6;
    mesh->addFace(face_idx++, vert_idx);
    mesh->meshFinalized();
}

void Cube::render_vertex() { mesh->render_vertex(); }

void Cube::render_edge() { mesh->render_edge(); }

void Cube::render_face() { mesh->render_face(); }

void Cube::render(int renderMode) { mesh->render(renderMode); }

void Cube::get_uv() { mesh->getUVMap(CotangentWeight); }

void Cube::smooth(int level, bool is_global) { mesh->smooth(level, is_global); }

void Cube::genLOD(int level) { mesh->genLOD(level); }

void Cube::addScene(Scene *scene) { mesh->addScene(scene); }

Cube::~Cube() { delete mesh; }
