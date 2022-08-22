#include "Scene.h"
using namespace Eigen;
using namespace std;

namespace Vernon {


Stroke::Stroke(Scene *sc) {
    scene = sc;
    radius = 0.1;
    QString vert = "./shaders/stroke.vert";
    QString frag = "./shaders/stroke.frag";
    faceShader.shaderInit(vert, frag);
    vert = "./shaders/default_vertex.vert";
    frag = "./shaders/default_vertex.frag";
    vertexShader.shaderInit(vert, frag);
}

void Stroke::strokeSampling(Eigen::Vector2f &pos) {
    if(!scene->getSelectedObject().size()) {
        return;
    }
    sample_points.emplace_back(pos);

    downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    boundry_vertex.clear();
    if (sample_points.size() > 1) {
        curve.reset(new Curve(sample_points));
        vector<Vector3f> inter_points = curve->cubicSpineFit();
        for(auto &p: inter_points) {
            glm::vec4 screen_pos(p.x(), p.y(), 1.0f, 1.0f);
            //cout<<"p="<<p.x()<<", "<<p.y()<<endl;
            glm::vec4 world_pos = glm::inverse(scene->getProjection() * scene->getView()) * screen_pos;

            Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                              world_pos.z / world_pos.w);
            Vector3f dir = (position - scene->getCamera().position).normalized();

            Ray ray(scene->getCamera().position, dir);
            mesh = dynamic_pointer_cast<PolygonMesh>(scene->getSelectedObject()[0]);
            MeshIntersection intersect = mesh->rayIntersectWithMesh(ray);
            if (intersect.is_hit) {
                mesh_points.emplace_back(intersect.hit_pos);
                //mesh->getNeighbourFaceRegion(mesh_faces, boundry_vertex, intersect.face_index, intersect.hit_pos, radius);
                mesh->getNeighbourFaceRegion(mesh_faces, intersect.face_index, intersect.hit_pos, radius);
                //cout<<"region index="<<intersect.face_index<<endl;
            }
        }
    }
}

void Stroke::strokePointDisplay() {
    vertexShader.shaderBind();
    glm::mat4x4 projection = scene->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = scene->getView();
    vertexShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    vertexShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    vertexShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    glm::vec3 red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(glm::value_ptr(red), VECTOR3, 1, "color");
    //prepare mesh points buffer
    int point_size = mesh_points.size();
    mesh_points_buffer.resize(3 * point_size);
    vector<int> vertex_index;
    for (int i = 0; i < point_size; ++i) {
        mesh_points_buffer[i * 3] = mesh_points[i].x();
        mesh_points_buffer[i * 3 + 1] = mesh_points[i].y();
        mesh_points_buffer[i * 3 + 2] = mesh_points[i].z();
        vertex_index.emplace_back(i);
    }
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, mesh_points_buffer.size() * sizeof(GLfloat),
                 mesh_points_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);

    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int),
                 vertex_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_LINE_STRIP, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void Stroke::strokeFaceDisplay() {
    vector<int> vert_index;
    std::vector<float> vertex_buffer;
    int seq_id = 0;
    for(auto it = mesh_faces.begin(); it != mesh_faces.end(); ++it) {
        int index = *it;
        unordered_map<int, HalfEdgeVertex *> vertex = mesh->getVertices();
        vector<int> vertex_index = mesh->getFaceVertices(index);
        int size = vertex_index.size();
        //cout<<"index="<<index<<", vert size="<<size<<endl;
        for(int i = 0; i < size; ++i) {
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.x());
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.y());
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.z());
        }
        vert_index.emplace_back(seq_id);
        vert_index.emplace_back(seq_id + 1);
        vert_index.emplace_back(seq_id + 2);
        seq_id += 3;
    }
    faceShader.shaderBind();
    glm::mat4x4 projection = scene->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = scene->getView();
    faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    glm::vec3 green(1.0f, 0.5f, 0.0f);
    faceShader.SetUniformLocation(glm::value_ptr(green), VECTOR3, 1, "color");


    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat),
                 vertex_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vert_index.size() * sizeof(int),
                 vert_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_TRIANGLES, vert_index.size(), GL_UNSIGNED_INT, 0);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    faceShader.shaderRelease();
}

void Stroke::strokeDisplay() {
    if (sample_points.size() > 1) {
        strokePointDisplay();
        //strokeFaceDisplay();
    }
}

void Stroke::strokeTerminate() {
    sample_points.clear();
    mesh_points.clear();
    mesh_faces.clear();
    boundry_vertex.clear();
}

SubdivisionStroke::SubdivisionStroke(Scene *sc)
   : Stroke(sc) {

}

void SubdivisionStroke::strokeDisplay() {
    Stroke::strokeDisplay();
}

void SubdivisionStroke::strokeSampling(Eigen::Vector2f &pos) {
    Stroke::strokeSampling(pos);
    if (sample_points.size() > 1) {
        mesh->localSubdivision(mesh_faces, boundry_vertex);
    }
}

RelaxationStroke::RelaxationStroke(Scene *sc)
    : Stroke(sc) {

}

void RelaxationStroke::strokeDisplay() {}
void RelaxationStroke::apply() {}


MoveStroke::MoveStroke(Scene *sc)
    : Stroke(sc) {

}

void MoveStroke::strokeDisplay() {

}

void MoveStroke::apply() {

}

ExtrusionStroke::ExtrusionStroke(Scene *sc)
    : Stroke(sc) {

}

void ExtrusionStroke::strokeDisplay() {
    curve->renderCurve();
}

void ExtrusionStroke::apply() {}

ReliefStroke::ReliefStroke(Scene *sc)
    : Stroke(sc) {

}

void ReliefStroke::strokeDisplay() {}

void ReliefStroke::apply() {}

EngraveStroke::EngraveStroke(Scene *sc)
    : Stroke(sc) {

}

void EngraveStroke::strokeDisplay() {}

void EngraveStroke::apply() {}

CreaseStroke::CreaseStroke(Scene *sc)
    : Stroke(sc) {

}

void CreaseStroke::strokeDisplay() {}

void CreaseStroke::apply() {}

SmoothStroke::SmoothStroke(Scene *sc)
    : Stroke(sc) {

}

void SmoothStroke::strokeDisplay() {}

void SmoothStroke::apply() {}

FlattenStroke::FlattenStroke(Scene *sc)
    : Stroke(sc) {

}

void FlattenStroke::strokeDisplay() {}

void FlattenStroke::apply() {}


}

