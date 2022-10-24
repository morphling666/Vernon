#include "coordinate.h"
#include "Scene.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Coordinator::Coordinator(): PolygonMesh() {
    faceShader.shaderDelete();
    faceShader.shaderInit("shaders/coordinate.vert", "shaders/coordinate.frag");
    vector<Vector3f> obj_vertex;
    // bottom square
    obj_vertex.emplace_back(Vector3f(-0.01, 0.02, -0.01));
    obj_vertex.emplace_back(Vector3f(-0.01, 0.02, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.02, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.02, -0.01));
    // top square
    obj_vertex.emplace_back(Vector3f(-0.01, 0.3, -0.01));
    obj_vertex.emplace_back(Vector3f(-0.01, 0.3, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.3, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.3, -0.01));
    // cone square
    obj_vertex.emplace_back(Vector3f(-0.02, 0.3, -0.02));
    obj_vertex.emplace_back(Vector3f(-0.02, 0.3, 0.02));
    obj_vertex.emplace_back(Vector3f(0.02, 0.3, 0.02));
    obj_vertex.emplace_back(Vector3f(0.02, 0.3, -0.02));
    obj_vertex.emplace_back(Vector3f(0.0, 0.4, 0.0));
    int total_size = obj_vertex.size();
    for(int i = 0; i < total_size; ++i) {
        addVertex(i, obj_vertex[i]);
    }
    vector<int> face_bottom{3, 2, 1, 0};
    addFace(0, face_bottom);
    vector<int> face_left{0, 1, 5, 4};
    addFace(1, face_left);
    vector<int> face_front{1, 2, 6, 5};
    addFace(2, face_front);
    vector<int> face_right{2, 3, 7, 6};
    addFace(3, face_right);
    vector<int> face_behind{3, 0, 4, 7};
    addFace(4, face_behind);
    vector<int> face_top_left{4, 5, 9, 8};
    addFace(5, face_top_left);
    vector<int> face_top_front{5, 6, 10, 9};
    addFace(6, face_top_front);
    vector<int> face_top_right{6, 7, 11, 10};
    addFace(7, face_top_right);
    vector<int> face_top_behind{7, 4, 8, 11};
    addFace(8, face_top_behind);

    vector<int> cone_left{12, 8, 9};
    addFace(9, cone_left);
    vector<int> cone_front{12, 9, 10};
    addFace(10, cone_front);
    vector<int> cone_right{12, 10, 11};
    addFace(11, cone_right);
    vector<int> cone_behind{12, 11, 8};
    addFace(12, cone_behind);
    meshFinalized();

    color = Eigen::Vector3f(1.0, 0.0, 0.0);

}

void Coordinator::setColor(const Eigen::Vector3f &rgb) {
    color = rgb;
}

void Coordinator::renderFace() {
    faceShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = viewers->getView();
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

void Coordinator::rotate(float angle, const Eigen::Vector3f &axis) {
    glm::mat4 rot = glm::rotate(glm::mat4(1.0), angle, glm::vec3(axis.x(), axis.y(), axis.z()));
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        glm::vec4 tmp_v(it->second->position.x(), it->second->position.y(), it->second->position.z(), 1.0);
        tmp_v = rot * tmp_v;
        it->second->position = Eigen::Vector3f(tmp_v.x, tmp_v.y, tmp_v.z);
    }
    meshUpdate();
}

Rotator::Rotator(): PolygonMesh() {
    faceShader.shaderDelete();
    faceShader.shaderInit("shaders/coordinate.vert", "shaders/coordinate.frag");
    vector<Vector3f> obj_vertex;
    float inner_radius = 0.2;
    float outer_radius = 0.3;

    float theta_stride = PI / 12;
    int arc_points = 7;
    for(int i = 0; i < arc_points; ++i) {
        float theta = i * theta_stride;
        obj_vertex.emplace_back(Vector3f(inner_radius * cos(theta), inner_radius * sin(theta), 0.0));
        obj_vertex.emplace_back(Vector3f(outer_radius * cos(theta), outer_radius * sin(theta), 0.0));
    }
    int total_size = obj_vertex.size();
    for(int i = 0; i < total_size; ++i) {
        addVertex(i, obj_vertex[i]);
    }
    vector<int> tmp_face{0, 1, 3, 2};
    addFace(0, tmp_face);
    tmp_face = {2, 3, 5, 4};
    addFace(1, tmp_face);
    tmp_face = {4, 5, 7, 6};
    addFace(2, tmp_face);
    tmp_face = {6, 7, 9, 8};
    addFace(3, tmp_face);
    tmp_face = {8, 9, 11, 10};
    addFace(4, tmp_face);
    tmp_face = {10, 11, 13, 12};
    addFace(5, tmp_face);
    meshFinalized();

    color = Eigen::Vector3f(1.0, 0.0, 0.0);
}

void Rotator::setColor(const Eigen::Vector3f &rgb) {
    color = rgb;
}

void Rotator::renderFace() {
    faceShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = viewers->getView();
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

void Rotator::rotate(float angle, const Eigen::Vector3f &axis) {
    glm::mat4 rot = glm::rotate(glm::mat4(1.0), angle, glm::vec3(axis.x(), axis.y(), axis.z()));
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        glm::vec4 tmp_v(it->second->position.x(), it->second->position.y(), it->second->position.z(), 1.0);
        tmp_v = rot * tmp_v;
        it->second->position = Eigen::Vector3f(tmp_v.x, tmp_v.y, tmp_v.z);
    }
    meshUpdate();
}

CoordinateComponentor::CoordinateComponentor()
    : cube_center(0.03, 0.03, 0.03), cube_x(0.28, 0.02, 0.02), cube_y(0.02, 0.28, 0.02), cube_z(0.02, 0.02, 0.28),
      scale_x(0.03, 0.03, 0.03), scale_y(0.03, 0.03, 0.03), scale_z(0.03, 0.03, 0.03)
{
    mode = SCALE_MODE;
    origin.setZero();
    move_x.rotate(-PI / 2.0, Eigen::Vector3f(0.0, 0.0, 1.0));
    move_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    move_z.rotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    move_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));
    rotate_x.rotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.rotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    rotate_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));

    cube_x.changeToCoordinatesShader();
    cube_y.changeToCoordinatesShader();
    cube_z.changeToCoordinatesShader();
    cube_x.translate(Eigen::Vector3f(0.15, 0.0, 0.0));
    cube_y.translate(Eigen::Vector3f(0.0, 0.15, 0.0));
    cube_z.translate(Eigen::Vector3f(0.0, 0.0, 0.15));

    scale_x.translate(Eigen::Vector3f(0.3, 0.0, 0.0));
    scale_y.translate(Eigen::Vector3f(0.0, 0.3, 0.0));
    scale_z.translate(Eigen::Vector3f(0.0, 0.0, 0.3));
}

void CoordinateComponentor::rotate(float angle, const Eigen::Vector3f &axis) {

}

void CoordinateComponentor::translate(const Eigen::Vector3f &trans) {

}

void CoordinateComponentor::setOrigin(const Eigen::Vector3f &o) {

}

void CoordinateComponentor::hitWhichObject(const Ray &ray) {

}

void CoordinateComponentor::addToScene(Scene *sc) {
    cube_center.addToScene(sc);
    cube_x.addToScene(sc);
    cube_y.addToScene(sc);
    cube_z.addToScene(sc);
    scale_x.addToScene(sc);
    scale_y.addToScene(sc);
    scale_z.addToScene(sc);
    // move_coord object
    move_x.addToScene(sc);
    move_y.addToScene(sc);
    move_z.addToScene(sc);
    // rotate_coord object
    rotate_x.addToScene(sc);
    rotate_y.addToScene(sc);
    rotate_z.addToScene(sc);
}

void CoordinateComponentor::render() {
    switch (mode) {
    case MOVE_MODE:
        cube_center.renderFace();
        move_x.renderFace();
        move_y.renderFace();
        move_z.renderFace();
        break;
    case SCALE_MODE:
        cube_center.renderFace();
        cube_x.renderAsCoordinates(Eigen::Vector3f(1.0, 0.0, 0.0));
        cube_y.renderAsCoordinates(Eigen::Vector3f(0.0, 1.0, 0.0));
        cube_z.renderAsCoordinates(Eigen::Vector3f(0.0, 0.0, 1.0));
        scale_x.renderFace();
        scale_y.renderFace();
        scale_z.renderFace();
        break;
    case ROTATE_MODE:
        rotate_x.renderFace();
        rotate_y.renderFace();
        rotate_z.renderFace();
        break;
    }
}

}
