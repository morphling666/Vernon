#include "scene.h"
#include <iostream>
using namespace std;

namespace Vernon {
namespace Geometry {

Cube::Cube() : PolygonMesh(), width(1.0), height(1.0), depth(1.0) {
    trait = POLYGON_MESH;
    for (int i = 0; i < 8; ++i)
        addVertex(i, cube_vertex[i]);
    quadMesh();
    // triangleMesh();
}

Cube::Cube(float w, float h, float d) : PolygonMesh(), width(w), height(h), depth(d) {
    trait = POLYGON_MESH;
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

Cube::Cube(const Eigen::Vector3f &size, const Eigen::Vector3f &origin)
    : PolygonMesh(), width(size.x()), height(size.y()), depth(size.z()) {
    trait = POLYGON_MESH;
    cube_vertex[0] =
        Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() - size.y() / 2.0, origin.z() - size.z() / 2.0);
    cube_vertex[1] =
        Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() - size.y() / 2.0, origin.z() + size.z() / 2.0);
    cube_vertex[2] =
        Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() - size.y() / 2.0, origin.z() + size.z() / 2.0);
    cube_vertex[3] =
        Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() - size.y() / 2.0, origin.z() - size.z() / 2.0);

    cube_vertex[4] =
        Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() + size.y() / 2.0, origin.z() - size.z() / 2.0);
    cube_vertex[5] =
        Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() + size.y() / 2.0, origin.z() + size.z() / 2.0);
    cube_vertex[6] =
        Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() + size.y() / 2.0, origin.z() + size.z() / 2.0);
    cube_vertex[7] =
        Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() + size.y() / 2.0, origin.z() - size.z() / 2.0);
    for (int i = 0; i < 8; ++i)
        addVertex(i, cube_vertex[i]);
    quadMesh();
}

void Cube::changeToCoordinatesShader() {
    coord_shader.shaderInit(vernon_base_dir + "shaders/coordinate.vert", vernon_base_dir + "shaders/coordinate.frag");
}

void Cube::renderAsCoordinates(const Eigen::Vector3f &rgb) {
    coord_shader.shaderBind();
    Camera *camera = viewers->getCamera();
    Eigen::Vector3f color = rgb;
    Eigen::Matrix4f projection = camera->projection;
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    coord_shader.SetUniformLocation(projection.data(), Render::MATRIX4x4, 1, "projection");
    coord_shader.SetUniformLocation(model_mat.data(), Render::MATRIX4x4, 1, "model");
    coord_shader.SetUniformLocation(camera->view.data(), Render::MATRIX4x4, 1, "view");

    coord_shader.SetUniformLocation(color.data(), Render::VECTOR3, 1, "color");
    prepareForRender();
    for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
        unsigned int EBO;
        glGenBuffers(1, &EBO);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
                     triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
        glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);
        glDeleteBuffers(1, &EBO);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    coord_shader.shaderRelease();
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

Cube::~Cube() {}

} // namespace Geometry
} // namespace Vernon
