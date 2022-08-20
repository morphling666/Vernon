#include "cube.h"
#include <iostream>
using namespace std;

namespace Vernon {

Cube::Cube() {
    trait = TRIANGLE_MESH;
    for (int i = 0; i < 8; ++i)
        addVertex(i, cube_vertex[i]);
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
    addFace(face_idx++, vert_idx);
    // top
    vert_idx[0] = 4;
    vert_idx[1] = 5;
    vert_idx[2] = 6;
    vert_idx[3] = 7;
    addFace(face_idx++, vert_idx);
    // left
    vert_idx[0] = 4;
    vert_idx[1] = 0;
    vert_idx[2] = 1;
    vert_idx[3] = 5;
    addFace(face_idx++, vert_idx);
    // right
    vert_idx[0] = 3;
    vert_idx[1] = 7;
    vert_idx[2] = 6;
    vert_idx[3] = 2;
    addFace(face_idx++, vert_idx);
    // front
    vert_idx[0] = 6;
    vert_idx[1] = 5;
    vert_idx[2] = 1;
    vert_idx[3] = 2;
    addFace(face_idx++, vert_idx);
    // back
    vert_idx[0] = 0;
    vert_idx[1] = 4;
    vert_idx[2] = 7;
    vert_idx[3] = 3;
    addFace(face_idx++, vert_idx);
    meshFinalized();
}

void Cube::triangleMesh() {
    int face_idx = 0;
    vector<int> vert_idx(3, 0);
    vert_idx[0] = 2;
    vert_idx[1] = 1;
    vert_idx[2] = 0;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 0;
    vert_idx[2] = 3;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 4;
    vert_idx[1] = 5;
    vert_idx[2] = 6;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 7;
    vert_idx[1] = 4;
    vert_idx[2] = 6;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 5;
    vert_idx[1] = 1;
    vert_idx[2] = 2;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 6;
    vert_idx[1] = 5;
    vert_idx[2] = 2;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 3;
    vert_idx[1] = 0;
    vert_idx[2] = 4;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 3;
    vert_idx[1] = 4;
    vert_idx[2] = 7;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 4;
    vert_idx[1] = 0;
    vert_idx[2] = 1;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 5;
    vert_idx[1] = 4;
    vert_idx[2] = 1;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 3;
    vert_idx[2] = 7;
    addFace(face_idx++, vert_idx);
    vert_idx[0] = 2;
    vert_idx[1] = 7;
    vert_idx[2] = 6;
    addFace(face_idx++, vert_idx);
    meshFinalized();
}


Cube::~Cube() { reset(); }

}
