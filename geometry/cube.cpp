#include "Scene.h"
#include <iostream>
using namespace std;

namespace Vernon {

Cube::Cube(): width(1.0), height(1.0), depth(1.0) {
    trait = TRIANGLE_MESH;
    for (int i = 0; i < 8; ++i)
        addVertex(i, cube_vertex[i]);
    // quadMesh();
    triangleMesh();
}

Cube::Cube(float w, float h, float d): width(w), height(h), depth(d) {
    trait = TRIANGLE_MESH;
    cube_vertex[0] = Eigen::Vector3f(-width / 2.0, -height / 2.0, -depth / 2.0);
    cube_vertex[1] = Eigen::Vector3f(-width / 2.0, -height / 2.0, depth / 2.0);
    cube_vertex[2] = Eigen::Vector3f(width / 2.0, -height / 2.0, depth / 2.0);
    cube_vertex[3] = Eigen::Vector3f(width / 2.0, -height / 2.0, -depth / 2.0);

    cube_vertex[4] = Eigen::Vector3f(-width / 2.0, height / 2.0, -depth / 2.0);
    cube_vertex[5] = Eigen::Vector3f(-width / 2.0, height / 2.0, depth / 2.0);
    cube_vertex[6] = Eigen::Vector3f(width / 2.0, height / 2.0, depth / 2.0);
    cube_vertex[7] = Eigen::Vector3f(width / 2.0, height / 2.0, -depth / 2.0);
    for (int i = 0; i < 8; ++i)
        addVertex(i, cube_vertex[i]);
    quadMesh();
}

void Cube::translate(const Eigen::Vector3f &trans) {
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        it->second->position += trans;
    }
    meshUpdate();
}

void Cube::changeToCoordinatesShader() {
    faceShader.shaderDelete();
    faceShader.shaderInit("shaders/coordinate.vert", "shaders/coordinate.frag");
}

void Cube::renderAsCoordinates(const Eigen::Vector3f &rgb) {
    faceShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = viewers->getView();
    Eigen::Vector3f color = rgb;
    faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    faceShader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
    prepareForRender();
    unsigned int EBO;
    Texture tex;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    for(auto mg = mesh_group.begin(); mg != mesh_group.end(); ++mg) {
        glBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            triangle_index_buffer[mg->first][mg->second.material].size() * sizeof(int),
            triangle_index_buffer[mg->first][mg->second.material].data(),
            GL_STATIC_DRAW);
        glDrawElements(
            GL_TRIANGLES,
            triangle_index_buffer[mg->first][mg->second.material].size(),
            GL_UNSIGNED_INT, 0);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    faceShader.shaderRelease();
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
