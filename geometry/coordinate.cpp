#include "coordinate.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Coordinator::Coordinator(): PolygonMesh() {
    // faceShader.shaderInit("shader/coordinate.vert", "shader/coordinate.frag");
    vector<Vector3f> obj_vertex;
    // bottom square
    obj_vertex.emplace_back(Vector3f(-0.05, 0.0, -0.05));
    obj_vertex.emplace_back(Vector3f(-0.05, 0.0, 0.05));
    obj_vertex.emplace_back(Vector3f(0.05, 0.0, 0.05));
    obj_vertex.emplace_back(Vector3f(0.05, 0.0, -0.05));
    // top square
    obj_vertex.emplace_back(Vector3f(-0.05, 0.3, -0.05));
    obj_vertex.emplace_back(Vector3f(-0.05, 0.3, 0.05));
    obj_vertex.emplace_back(Vector3f(0.05, 0.3, 0.05));
    obj_vertex.emplace_back(Vector3f(0.05, 0.3, -0.05));
    // cone square
    obj_vertex.emplace_back(Vector3f(-0.1, 0.3, -0.1));
    obj_vertex.emplace_back(Vector3f(-0.1, 0.3, 0.1));
    obj_vertex.emplace_back(Vector3f(0.1, 0.3, 0.1));
    obj_vertex.emplace_back(Vector3f(0.1, 0.3, -0.1));
    obj_vertex.emplace_back(Vector3f(0.0, 0.5, 0.0));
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
}

void Coordinator::renderFace() {
    PolygonMesh::renderFace();

}

Rotator::Rotator(): PolygonMesh() {
    // faceShader.shaderInit("shader/coordinate.vert", "shader/coordinate.frag");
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
}

void Rotator::renderFace() {
    PolygonMesh::renderFace();
}

}
